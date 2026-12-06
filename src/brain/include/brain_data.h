#pragma once

#include <string>
#include <mutex>
#include <tuple>

#include <sensor_msgs/msg/image.hpp>
#include <Eigen/Dense> 

#include "types.h"
#include "own_restart.h"
#include "RoboCupGameControlData.h"

using namespace std;

/**
 * `BrainData` stores runtime (dynamic) data used by `Brain` during decision-making.
 * This is separate from `BrainConfig` which holds static configuration.
 * Utility functions for data processing can also be placed here.
 */
class BrainData
{
public:
    BrainData();
    /* ------------------------------------ Match-related state variables ------------------------------------ */

    OwnRestart ownRestart;
    int restartReceiver = 0;
    int score = 0;
    int oppoScore = 0;
    int secsRemaining = 0;  // Remaining match time (seconds)
    int penalty[MAX_NUM_PLAYERS];
    int oppoPenalty[MAX_NUM_PLAYERS];
    bool isKickingOff = false; 
    rclcpp::Time kickoffStartTime; 
    bool isFreekickKickingOff = false; 
    rclcpp::Time freekickKickoffStartTime; 
    int liveCount = 0; 
    int oppoLiveCount = 0; 
    string realGameSubState; 

    /* ------------------------------------ Data recording ------------------------------------ */

   
    Pose2D robotPoseToOdom;  
    Pose2D odomToField;      
    Pose2D robotPoseToField; 

    double headPitch; 
    double headYaw;  
    Eigen::Matrix4d camToRobot = Eigen::Matrix4d::Identity();
    // true = 已收到有效的 /robot/head_to_base（eye->torso 原点、去 yaw、不含 base_height）；
    // 为 false 时深度点云无法从相机系转到 base 系，
    // processDepthImage 会跳过并限频告警（否则会把相机系坐标当成 base 系，产生假障碍）。
    bool camToRobotValid = false; 


    bool ballDetected = false;   
    GameObject ball;              
    GameObject tmBall;           
    double robotBallAngleToField; 
    bool lose_ball = false;

    inline vector<GameObject> getRobots() const {
        std::lock_guard<std::mutex> lock(_robotsMutex);
        return _robots;
    }
    inline void setRobots(const vector<GameObject>& newVec) {
        std::lock_guard<std::mutex> lock(_robotsMutex);
        _robots = newVec;
    }


    inline vector<GameObject> getGoalposts() const {
        std::lock_guard<std::mutex> lock(_goalpostsMutex);
        return _goalposts;
    }
    inline void setGoalposts(const vector<GameObject>& newVec) {
        std::lock_guard<std::mutex> lock(_goalpostsMutex);
        _goalposts = newVec;
    }


    inline vector<GameObject> getMarkings() const {
        std::lock_guard<std::mutex> lock(_markingsMutex);
        return _markings;
    }
    inline void setMarkings(const vector<GameObject>& newVec) {
        std::lock_guard<std::mutex> lock(_markingsMutex);
        _markings = newVec;
    }

    inline vector<FieldLine> getFieldLines() const {
        std::lock_guard<std::mutex> lock(_fieldLinesMutex);
        return _fieldLines;
    }
    inline void setFieldLines(const vector<FieldLine>& newVec) {
        std::lock_guard<std::mutex> lock(_fieldLinesMutex);
        _fieldLines = newVec;
    }


    inline vector<GameObject> getObstacles() const {
        std::lock_guard<std::mutex> lock(_obstaclesMutex);
        return _obstacles;
    }
    inline void setObstacles(const vector<GameObject>& newVec) {
        std::lock_guard<std::mutex> lock(_obstaclesMutex);
        _obstacles = newVec;
    }


    Point2D kickTarget{0.0, 0.0};
    double kickDir = 0.; 
    string kickType = "shoot"; 
    bool isDirectShoot = false; 


    TMStatus tmStatus[MAX_NUM_PLAYERS];
    int tmCmdId = 0; 
    rclcpp::Time tmLastCmdChangeTime; 
    int tmMyCmd = 0; 
    int tmMyCmdId = 0; 
    int tmReceivedCmd = 0; 
    bool tmImLead = true; 
    bool tmImAlive = true; 
    double tmMyCost = 0.;
    int tmMyCostRank = 0; // Rank of my cost to reach the ball, used for multi-robot coordination. Cost roughly equals seconds to reach/kick the ball.
    int myStrikerIDRank = 0; // My ID rank among strikers, used for multi-robot coordination.
    bool tmImInVisualKick = false; // Whether I am currently in VisualKick mode, used to coordinate with teammates and avoid conflicts.

    bool shouldExitRLVisionKick = false; // Whether to exit RL-based vision kick mode, used to coordinate with brain tree and ensure smooth transition back to normal behavior after visual kick.

    int discoveryMsgId = 0;
    rclcpp::Time discoveryMsgTime;
    int sendId = 0;
    rclcpp::Time sendTime;
    int receiveId[MAX_NUM_PLAYERS];
    rclcpp::Time receiveTime[MAX_NUM_PLAYERS];
    

    RobotRecoveryState recoveryState = RobotRecoveryState::IS_READY;
    bool isRecoveryAvailable = false; 
    int currentRobotModeIndex = -1;
    int recoveryPerformedRetryCount = 0; 
    bool recoveryPerformed = false;


    rclcpp::Time timeLastDet; 
    // 最近一帧深度图（含压缩图）到达时间，用于“深度链路中断”限频告警
    rclcpp::Time timeLastDepth;
    bool camConnected = false; 
    rclcpp::Time timeLastLineDet; 
    rclcpp::Time lastSuccessfulLocalizeTime;
    rclcpp::Time timeLastGamecontrolMsg; 
    rclcpp::Time timeLastLogSave; 
    VisionBox visionBox;  
    rclcpp::Time lastTick; 


    /**
     * @brief Get markings by type
     *
     * @param types set<string>, empty set means all types; otherwise specify types such as "LCross", "TCross", "XCross", "PenaltyPoint"
     *
     * @return vector<GameObject> markings that match the specified types
     */
    vector<GameObject> getMarkingsByType(set<string> types={});


    vector<FieldMarker> getMarkersForLocator();


    Pose2D robot2field(const Pose2D &poseToRobot);


    Pose2D field2robot(const Pose2D &poseToField);

private:
    vector<GameObject> _robots = {}; 
    mutable std::mutex _robotsMutex;

    vector<GameObject> _goalposts = {}; 
    mutable std::mutex _goalpostsMutex;

    vector<GameObject> _markings = {};                             
    mutable std::mutex _markingsMutex;

    vector<FieldLine> _fieldLines = {};
    mutable std::mutex _fieldLinesMutex;

    vector<GameObject> _obstacles = {};
    mutable std::mutex _obstaclesMutex;

};