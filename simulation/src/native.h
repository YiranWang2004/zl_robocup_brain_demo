#pragma once

#include "placement.h"
#include "match_motion_gate.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <robot_interfaces/msg/head_control.hpp>
#include <robot_interfaces/msg/robot_intent.hpp>
#include <robot_interfaces/msg/ball.hpp>
#include <memory>

namespace rcss {
#ifdef Z01_SIM_TRT
std::string trtTarget();
#endif
struct MotionResult;
struct Command {
    match_motion::Permission permission{};
    geometry_msgs::msg::Twist velocity{};
    std::optional<robot_interfaces::msg::HeadControl> head;
    std::vector<robot_interfaces::msg::RobotIntent> intents;
    std::optional<robot_interfaces::msg::Ball> ball;
    std::optional<geometry_msgs::msg::Point> destination;
    std::optional<geometry_msgs::msg::Vector3> normal;
};
struct VisionStats {
    unsigned detections{}, segments{}, ticks{}, objects{}, lines{};
};

// One ROS graph per player process. No world position or See input.
class Native {
public:
    Native(const Player& player, const std::string& role, Field field);
    ~Native();
    void feedback(const MotionResult& result);
    void sensors(const Body& body, const GameControl& game);
    bool camera(Image image);
    void placed(double t);
    Command decide();
    VisionStats stats() const;
private:
    struct Graph;
    std::unique_ptr<Graph> graph;
};
} // namespace rcss
