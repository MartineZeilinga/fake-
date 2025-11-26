
#define RUNNER_HPP

#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/Lidar.hpp>
#include <webots/Emitter.hpp>
#include <webots/Receiver.hpp>
#include <webots/LED.hpp>
#include <webots/GPS.hpp>
#include <webots/Compass.hpp>
#include <webots/DistanceSensor.hpp>
#include <vector>
#include <string>
#include <array>

// --- Global Constant Definition for array size ---
constexpr int numDistanceSensors = 8;

enum class RunnerRole {
    FROZEN,
    FREEER,
    EVADER,
    LOITERER
};

struct FrozenTeammate {
    double x, z;   // ground-plane coordinates: x and z (not y)
    double timestamp;
};

class Runner : public webots::Robot {
public:
    Runner();
    void run();

private:
    // Webots devices
    webots::Motor* leftMotor;
    webots::Motor* rightMotor;
    webots::Lidar* lidar;
    webots::Emitter* emitter;
    webots::Receiver* receiver;
    webots::LED* led;
    webots::GPS* gps;
    webots::Compass* compass;
    
    std::array<webots::DistanceSensor*, numDistanceSensors> ps; 
    
    // State variables
    bool m_isFrozen;
    double chaserX, chaserZ; // use X and Z (ground plane)
    double lastWarningTime;
    double lastActionTime;
    RunnerRole currentRole;

    std::string runnerName;
    bool isDecoy;
    double gameStartTime;
    bool initialStrategyExecuted;
    bool hasRescuedInitial;

    std::vector<FrozenTeammate> frozenTeammates;

    // Movement and utilities
    void setVelocities(double left, double right);
    void moveTowardPosition(double tx, double tz, double speed);
    void moveForward(double speed);
    void stop(); 

    // Wall detection
    bool detectWalls(double& leftWallDist, double& rightWallDist, double& frontWallDist);
    double calculateDistanceToWalls();
    bool isPositionSafe(double x, double z) const;

    // Navigation helpers
    // FIXED: Added 'double' type specifier for the z parameter
    void runAlongWall(double x, double z, int direction, double speed); 
    void moveToArenaEdge(double angle);
    double calculateFleeDirection();
    double getCurrentHeading() const;

    // Role behaviors
    void executeInitialStrategy();
    void executeFreeerBehavior(double rescueX, double rescueZ);
    void executeEvaderBehavior();
    void executeLoitererBehavior();
    void executeWallEvasion();
    void executePatrolBehavior();

    // Role assignment
    void assignRolesAndAct();
    void calculateOptimalPosition(double& targetX, double& targetZ);

    // Teammate coordination
    void processMessages();
    void broadcastHelpRequest();
    void updateFrozenTeammates();
    
    bool findSafestFrozenTeammate(double &fx, double &fz); 
    
    bool findAnyFrozenTeammate(double& outX, double& outZ);

    // Proximity-sensor helpers
    void initProximitySensors();
    std::array<double, numDistanceSensors> survey(); 
    int bestOpenDirectionIndex(); 
    void driveTowardSensorIndex(int idx); 

    // Utilities
    void identifyRunner();
    int getRunnerIndex() const; 
    double getDistance(double x1, double z1, double x2, double z2) const;
    double normalizeAngle(double angle) const;
    double getHeading() const;
};
