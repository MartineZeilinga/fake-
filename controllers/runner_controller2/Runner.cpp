#include "Runner.hpp"
#include <cmath>
#include <string>
#include <iostream>
#include <cstring>
#include <limits>
#include <cstdlib>
#include <algorithm>
#include <ctime>
#include <stdexcept>

// --- Constants ---
static constexpr double MAX_SPEED = 6.28;
static constexpr double ARENA_RADIUS = 0.7;
static constexpr double INF = std::numeric_limits<double>::infinity();
static constexpr float WALL_SAFE_DIST = 0.15f;
static constexpr float RESCUE_DISTANCE = 0.1f;
static constexpr float CHASER_DANGER_DIST = 0.4f;
static constexpr float CHASER_CRITICAL_DIST = 0.25f;
static constexpr float FREEER_COMMIT_DIST = 0.7f; // Kept at 0.7f as per request (max range)
static constexpr float EVADER_LURE_DIST = 0.5f;
static const double PI = std::acos(-1.0);

// --- CORRECTED: Standardized names to match e-puck default ps0-ps7 ---
const std::string psNames[numDistanceSensors] = {
    "ps0",
    "ps1",
    "ps2",
    "ps3",
    "ps4",
    "ps5",
    "ps6",
    "ps7"
};

// --- Constructor ---
Runner::Runner() {
    leftMotor = getMotor("left wheel motor");
    rightMotor = getMotor("right wheel motor");
    lidar = getLidar("lidar");
    emitter = getEmitter("emitter");
    receiver = getReceiver("receiver");
    led = getLED("led8");
    gps = getGPS("gps");
    compass = getCompass("compass");

    // Initialize and enable proximity sensors
    initProximitySensors();

    if (leftMotor) leftMotor->setPosition(INF);
    if (rightMotor) rightMotor->setPosition(INF);
    if (leftMotor) leftMotor->setVelocity(0);
    if (rightMotor) rightMotor->setVelocity(0);

    // Enable other devices
    if (gps) gps->enable(getBasicTimeStep());
    if (compass) compass->enable(getBasicTimeStep());
    if (receiver) receiver->enable(getBasicTimeStep());
    if (lidar) lidar->enable(getBasicTimeStep());

    m_isFrozen = false;
    chaserX = chaserZ = 0.0;
    lastWarningTime = 0.0;
    lastActionTime = 0.0;
    currentRole = RunnerRole::LOITERER;

    runnerName = "unknown";
    isDecoy = false;
    gameStartTime = getTime();
    initialStrategyExecuted = false;
    hasRescuedInitial = false;

    std::srand(static_cast<unsigned int>(std::time(nullptr)) + (int)(getTime()*1000));
    identifyRunner();

    // Initial LED state: unfrozen (on)
    if (led) led->set(1);
}

// return 1-based index parsed from runnerName, or 1 if unknown
int Runner::getRunnerIndex() const {
    // runnerName is typically "runner1", "runner2", "runner3"
    if (runnerName.size() == 0) return 1;
    // find trailing digits
    int len = (int)runnerName.size();
    int i = len - 1;
    // Need to include <cctype> for isdigit, or use standard C++
    while (i >= 0 && runnerName[i] >= '0' && runnerName[i] <= '9') --i;
    std::string num = runnerName.substr(i + 1);
    try {
        if (!num.empty()) {
            int idx = std::stoi(num);
            if (idx >= 1) return idx;
        }
    } catch(...) { }
    return 1;
}


// CORRECTED: Uses the member ps array and the correct psNames array.
void Runner::initProximitySensors() {
    double t = getBasicTimeStep();
    for (int i = 0; i < numDistanceSensors; ++i) {
        ps[i] = getDistanceSensor(psNames[i]);
        if (ps[i]) ps[i]->enable(t);
    }
}

// CORRECTED: Now a member function that uses the initialized member ps array.
std::array<double, numDistanceSensors> Runner::survey() {
    std::array<double, numDistanceSensors> distances;

    for (int i = 0; i < numDistanceSensors; i++) {
        if (!ps[i]) { 
            distances[i] = INF;
            continue;
        }
        
        double raw = ps[i]->getValue(); 
        
        if (raw <= 0) {
            distances[i] = INF;
            continue;
        }
        
        // Custom non-linear inverse mapping for distance
        double dist;
        if (raw >= 1000) {
            dist = 0.2 + (1000.0 - raw) * (0.1 / 2000.0);
        } else {
            dist = 0.2 + (1000.0 - raw) * (0.3 / 900.0);
        }
        distances[i] = dist;
    }
    return distances;
}

// --- Main Execution Loop ---

void Runner::run() {
    while (step(getBasicTimeStep()) != -1) {
        processMessages();
        updateFrozenTeammates();

        if (m_isFrozen) {
            
            currentRole = RunnerRole::FROZEN;
            broadcastHelpRequest();
            if (led) led->set(0); // LED off when frozen
            stop();
            continue; // Skip all movement logic
        } else {
            if (led) led->set(1); // LED on when unfrozen
        }

        if (!initialStrategyExecuted) {
            executeInitialStrategy();
            continue;
        }

        assignRolesAndAct();
    }
}

// --------------------- Movement Functions ---------------------

void Runner::setVelocities(double left, double right) {
    left = std::max(-MAX_SPEED, std::min(MAX_SPEED, left));
    right = std::max(-MAX_SPEED, std::min(MAX_SPEED, right));
    if (leftMotor) leftMotor->setVelocity(left);
    if (rightMotor) rightMotor->setVelocity(right);
}

void Runner::moveTowardPosition(double tx, double tz, double speed) {
    if (!gps || !compass) return;
    const double* p = gps->getValues();
    double x = p[0], z = p[2];

    double heading = getHeading();
    double targetAngle = std::atan2(tz - z, tx - x);
    double error = normalizeAngle(targetAngle - heading);

    double baseSpeed = speed;
    double turnGain = 2.5;
    double turn = error * turnGain;

    double slowFactor = std::max(0.6, 1.0 - std::abs(error) / PI);

    double leftVel = (baseSpeed * slowFactor) - turn;
    double rightVel = (baseSpeed * slowFactor) + turn;

    setVelocities(leftVel, rightVel);
}

void Runner::moveForward(double speed) {
    double actualSpeed = std::max(speed, 1.0);
    setVelocities(actualSpeed, actualSpeed);
}

void Runner::stop() {
    setVelocities(0.0, 0.0);
}

// --------------------- Wall Detection and Behaviors ---------------------

bool Runner::detectWalls(double& leftWallDist, double& rightWallDist, double& frontWallDist) {
    if (!lidar) return false;
    const float* scan = lidar->getRangeImage();
    int res = lidar->getHorizontalResolution();
    if (res <= 0 || !scan) return false;

    int frontSector = res / 6;

    frontWallDist = leftWallDist = rightWallDist = INF;

    for (int i = 0; i < res; ++i) {
        double dist = (double)scan[i];

        if (i < frontSector || i > res - frontSector) {
            frontWallDist = std::min(frontWallDist, dist);
        } else if (i >= res/4 - frontSector && i <= res/4 + frontSector) {
            leftWallDist = std::min(leftWallDist, dist);
        } else if (i >= 3*res/4 - frontSector && i <= 3*res/4 + frontSector) {
            rightWallDist = std::min(rightWallDist, dist);
        }
    }

    return (frontWallDist < WALL_SAFE_DIST || leftWallDist < WALL_SAFE_DIST || rightWallDist < WALL_SAFE_DIST);
}

double Runner::calculateDistanceToWalls() {
    double l = INF, r = INF, f = INF;
    detectWalls(l, r, f);
    return std::min(std::min(l, r), f);
}

bool Runner::isPositionSafe(double x, double z) const {
    return std::hypot(x, z) < (ARENA_RADIUS - 0.08);
}

void Runner::runAlongWall(double x, double z, int direction, double speed) {
    double angle = std::atan2(z, x);
    angle += direction * 0.35;

    double targetX = std::cos(angle) * (ARENA_RADIUS - 0.03);
    double targetZ = std::sin(angle) * (ARENA_RADIUS - 0.03);
    moveTowardPosition(targetX, targetZ, speed);
}

void Runner::moveToArenaEdge(double angle) {
    double targetX = std::cos(angle) * (ARENA_RADIUS - 0.08);
    double targetZ = std::sin(angle) * (ARENA_RADIUS - 0.08);

    if (!gps) return;
    const double* p = gps->getValues();
    double currentDist = getDistance(p[0], p[2], targetX, targetZ);

    moveTowardPosition(targetX, targetZ, MAX_SPEED * 0.9);

    if (currentDist < 0.05) {
        initialStrategyExecuted = true;
        std::cout << runnerName << " reached initial position" << std::endl;
    }
}

int Runner::bestOpenDirectionIndex() {
    int bestIdx = 0;
    double bestVal = -INF;
    for (int i = 0; i < numDistanceSensors; ++i) {
        if (!ps[i]) continue;
        double val = ps[i]->getValue();
        if (val <= 0) val = -INF;
        if (val > bestVal) {
            bestVal = val;
            bestIdx = i;
        }
    }
    return bestIdx;
}

void Runner::driveTowardSensorIndex(int idx) {
    double leftSpeed = MAX_SPEED;
    double rightSpeed = MAX_SPEED;

    if (idx == 1) {
        leftSpeed = rightSpeed = MAX_SPEED;
    } else if (idx == 0 || idx == 2) {
        if (idx == 0) { leftSpeed = MAX_SPEED * 0.9; rightSpeed = MAX_SPEED; }
        else          { leftSpeed = MAX_SPEED; rightSpeed = MAX_SPEED * 0.9; }
    } else if (idx == 3 || idx == 4) {
        leftSpeed = MAX_SPEED;
        rightSpeed = -MAX_SPEED * 0.4;
    } else if (idx == 7 || idx == 6) {
        leftSpeed = -MAX_SPEED * 0.4;
        rightSpeed = MAX_SPEED;
    } else if (idx == 5) {
        leftSpeed = MAX_SPEED;
        rightSpeed = -MAX_SPEED;
    }

    setVelocities(leftSpeed, rightSpeed);
}

void Runner::executeWallEvasion() {
    if (!gps) return;
    const double* p = gps->getValues();
    double myX = p[0], myZ = p[2];

    double currentSpeed = MAX_SPEED;

    double l = INF, r = INF, f = INF;
    detectWalls(l, r, f);

    if (f < 0.2 || std::hypot(myX, myZ) > (ARENA_RADIUS - 0.1)) {
        runAlongWall(myX, myZ, +1, currentSpeed);
    } else {
        double fleeDir = calculateFleeDirection();
        double targetX = std::cos(fleeDir) * (ARENA_RADIUS - 0.05);
        double targetZ = std::sin(fleeDir) * (ARENA_RADIUS - 0.05);
        moveTowardPosition(targetX, targetZ, currentSpeed);
    }
}

void Runner::executeFreeerBehavior(double rescueX, double rescueZ) {
    currentRole = RunnerRole::FREEER;

    if (!gps || !emitter) return;
    const double* p = gps->getValues();
    double myX = p[0], myZ = p[2];
    double distToRescue = getDistance(myX, myZ, rescueX, rescueZ);

    double rescueSpeed = MAX_SPEED * 0.9;

    moveTowardPosition(rescueX, rescueZ, rescueSpeed);

    if (distToRescue < RESCUE_DISTANCE) {
        std::string un = "unfreeze";
        emitter->send(un.c_str(), un.size());
    }
}
void Runner::executeEvaderBehavior() {
    currentRole = RunnerRole::EVADER;

    if (!gps)
        return;

    std::array<double, numDistanceSensors> distances = survey();

    int safestIndex = 0;
    double maxDistance = distances[0];
    for (int i = 1; i < numDistanceSensors; i++) {
        if (distances[i] > maxDistance) {
            maxDistance = distances[i];
            safestIndex = i;
        }
    }
    
    // If maximum distance is greater than the safe distance, use sensor guidance
    if (maxDistance > WALL_SAFE_DIST) {
        driveTowardSensorIndex(safestIndex);
    } else {
        // Otherwise, rely on Lidar/WallEvasion logic
        executeWallEvasion();
    }
}

void Runner::executeLoitererBehavior() {
    currentRole = RunnerRole::LOITERER;
    if (!gps || !compass) return;

    const double* p = gps->getValues();
    double myX = p[0], myZ = p[2];
    double distToChaser = getDistance(myX, myZ, chaserX, chaserZ);

    // If chaser is close, evade
    if (distToChaser < CHASER_DANGER_DIST) {
        executeWallEvasion();
        return;
    }

    const int totalLoiterers = 3;
    int idx = getRunnerIndex();

    double baseAngle = 2.0 * PI * ( (idx - 1) % totalLoiterers ) / totalLoiterers;
    double t = getTime();
    double jitter = 0.1 * std::sin(t * 1.5 + idx);

    double targetRadius = ARENA_RADIUS - 0.05; // stay near edge
    double targetAngle = baseAngle + jitter;

    double targetX = std::cos(targetAngle) * targetRadius;
    double targetZ = std::sin(targetAngle) * targetRadius;

    double d = getDistance(myX, myZ, targetX, targetZ);
    if (d < 0.06) {
        // Small circular patrol near assigned position on edge
        double patrolAngle = targetAngle + std::sin(t * 0.7 + idx) * 0.3;
        double patrolX = std::cos(patrolAngle) * targetRadius;
        double patrolZ = std::sin(patrolAngle) * targetRadius;
        moveTowardPosition(patrolX, patrolZ, MAX_SPEED * 0.25);
    } else {
        moveTowardPosition(targetX, targetZ, MAX_SPEED * 0.5);
    }
}


void Runner::executePatrolBehavior() {
    double tx = 0.0, tz = 0.0;
    calculateOptimalPosition(tx, tz);
    moveTowardPosition(tx, tz, MAX_SPEED * 0.6);
}

// --------------------- Role Assignment ---------------------
// CORRECTED: Implements the "rescue even if far" logic using CHASER_DANGER_DIST
void Runner::assignRolesAndAct() {
    if (!gps) return;

    const double* p = gps->getValues();
    double myX = p[0], myZ = p[2];
    double myDistToChaser = getDistance(myX, myZ, chaserX, chaserZ);

    // PRIORITY 1: No frozen teammates -> Standard Loitering/Evasion
    if (frozenTeammates.empty()) {
        if (myDistToChaser < EVADER_LURE_DIST)
            executeEvaderBehavior();
        else
            executeLoitererBehavior();
        return;
    }

    // PRIORITY 2: Rescue attempt
    double fx, fz;
    if (findSafestFrozenTeammate(fx, fz)) {
        double chaserDistToFrozen = getDistance(chaserX, chaserZ, fx, fz);

        // Define safety margin: If chaser is too close to the frozen puck, abort rescue.
        // We are using CHASER_DANGER_DIST (0.4m) as the safety threshold.
        bool tooDangerous = (chaserDistToFrozen < CHASER_DANGER_DIST);
        
        if (!tooDangerous) {
            // Safe enough, commit to rescue regardless of my current distance.
            executeFreeerBehavior(fx, fz);
            return;
        }
    }

    // PRIORITY 3: If rescue is impossible (too dangerous, or no teammate found)
    // and chaser is nearby, evade. Otherwise, loiter/wait.
    if (myDistToChaser < EVADER_LURE_DIST) {
        executeEvaderBehavior();
    } else {
        executeLoitererBehavior();
    }
}


// --------------------- Utilities ---------------------

double Runner::getDistance(double x1, double z1, double x2, double z2) const {
    return std::hypot(x2 - x1, z2 - z1);
}

double Runner::normalizeAngle(double angle) const {
    while (angle > PI) angle -= 2.0 * PI;
    while (angle < -PI) angle += 2.0 * PI;
    return angle;
}

double Runner::getHeading() const {
    if (!compass) return 0.0;
    const double* n = compass->getValues();
    return std::atan2(n[0], n[2]);
}

double Runner::getCurrentHeading() const {
    return getHeading();
}

void Runner::calculateOptimalPosition(double& targetX, double& targetZ) {
    double flee = std::atan2(-chaserZ, -chaserX);
    double targetDistance = ARENA_RADIUS - 0.05;
    targetX = std::cos(flee) * targetDistance;
    targetZ = std::sin(flee) * targetDistance;
}

double Runner::calculateFleeDirection() {
    if (!gps) return 0.0;
    const double* p = gps->getValues();
    return std::atan2(p[2] - chaserZ, p[0] - chaserX);
}

// --------------------- Initial Dispersal Strategy ---------------------
void Runner::executeInitialStrategy() {
    if (!gps) return;

    const double* p = gps->getValues();
    double myX = p[0];
    double myZ = p[2];

    // If starting on wall, drive inward until initialStrategyExecuted is true
    double distFromCenter = std::hypot(myX, myZ);

    if (distFromCenter > (ARENA_RADIUS - 0.1)) {
        // If the robot is near the edge, it should move towards the center (0, 0)
        moveTowardPosition(0.0, 0.0, MAX_SPEED); 
        // This takes precedence over the regular dispersal, ensuring it gets off the wall
        return;
    }
    
    // Otherwise, perform dispersal to initial positions
    double timeSinceStart = getTime() - gameStartTime;

    const int totalRunners = 3;
    int idx = getRunnerIndex(); // 1-based

    double baseAngle = 2.0 * PI * (idx - 1) / totalRunners;
    double jitter = 0.15 * std::sin(timeSinceStart * 2.0 + idx);
    double targetAngle = baseAngle + jitter;

    double targetRadius = ARENA_RADIUS - 0.01; 

    double targetX = std::cos(targetAngle) * targetRadius;
    double targetZ = std::sin(targetAngle) * targetRadius;

    double distanceToTarget = getDistance(myX, myZ, targetX, targetZ);

    if (distanceToTarget > 0.05) {
        moveTowardPosition(targetX, targetZ, MAX_SPEED * 0.8);
        return;
    }

    initialStrategyExecuted = true;
    std::cout << runnerName << " reached initial edge position" << std::endl;
}


// --------------------- Teammate Coordination ---------------------

void Runner::processMessages() {
    if (!receiver) return;
    while (receiver->getQueueLength() > 0) {
        const void* data = receiver->getData();
        size_t size = receiver->getDataSize();
        std::string msg;
        if (data && size > 0) msg.assign(reinterpret_cast<const char*>(data), size);

        std::string low = msg;
        std::transform(low.begin(), low.end(), low.begin(), ::tolower);

        if (low.find("freeze") != std::string::npos) {
            m_isFrozen = true;
            stop(); // Stop immediately upon receiving freeze command
        } else if (low.find("unfreeze") != std::string::npos) {
            m_isFrozen = false;
        } else if (low.find("needs_help:") != std::string::npos) {
            size_t p1 = msg.find(":");
            size_t p2 = msg.find(",", p1 + 1);
            if (p1 != std::string::npos && p2 != std::string::npos) {
                try {
                    FrozenTeammate t;
                    t.x = std::stod(msg.substr(p1 + 1, p2 - p1 - 1));
                    t.z = std::stod(msg.substr(p2 + 1));
                    t.timestamp = getTime();

                    bool exists = false;
                    for (auto &e : frozenTeammates) {
                        if (getDistance(e.x, e.z, t.x, t.z) < 0.06) { exists = true; break; }
                    }
                    if (!exists) frozenTeammates.push_back(t);
                } catch(...) { /* ignore parse errors */ }
            }
        } else if (low.find("warning:") != std::string::npos || low.find("chaser:") != std::string::npos) {
            size_t p1 = msg.find(":");
            size_t p2 = msg.find(",", p1 + 1);
            if (p1 != std::string::npos && p2 != std::string::npos) {
                try {
                    chaserX = std::stod(msg.substr(p1 + 1, p2 - p1 - 1));
                    size_t p3 = msg.find(",", p2 + 1);
                    if (p3 == std::string::npos) p3 = msg.size();
                    chaserZ = std::stod(msg.substr(p2 + 1, p3 - p2 - 1));
                    lastWarningTime = getTime();
                } catch(...) { /* ignore */ }
            }
        }

        receiver->nextPacket();
    }
}

void Runner::broadcastHelpRequest() {
    if (!gps || !emitter) return;
    const double* p = gps->getValues();
    char buf[64];
    std::snprintf(buf, sizeof(buf), "needs_help:%.5f,%.5f", p[0], p[2]);
    emitter->send(buf, std::strlen(buf) + 1);
}

void Runner::updateFrozenTeammates() {
    double now = getTime();
    std::vector<FrozenTeammate> keep;
    for (auto &f : frozenTeammates) {
        if (now - f.timestamp < 6.0) keep.push_back(f);
    }
    frozenTeammates.swap(keep);
}

// Helper: Finds the frozen teammate furthest from the chaser (safest)
bool Runner::findSafestFrozenTeammate(double &fx, double &fz) {
    if (frozenTeammates.empty()) return false;

    double bestDist = -INF;
    fx = fz = 0;

    for (auto &ft : frozenTeammates) {
        double tx = ft.x;
        double tz = ft.z;

        double distToChaser = getDistance(tx, tz, chaserX, chaserZ);

        // pick the frozen bot FURTHEST from chaser
        if (distToChaser > bestDist) {
            bestDist = distToChaser;
            fx = tx;
            fz = tz;
        }
    }
    return true;
}


bool Runner::findAnyFrozenTeammate(double& outX, double& outZ) {
    if (frozenTeammates.empty()) return false;
    outX = frozenTeammates[0].x;
    outZ = frozenTeammates[0].z;
    return true;
}

void Runner::identifyRunner() {
    runnerName = getName();
    if (runnerName.empty()) runnerName = "runner";
}