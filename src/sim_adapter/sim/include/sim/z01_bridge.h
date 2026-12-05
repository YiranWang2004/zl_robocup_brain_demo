#pragma once
#include "brain.h"
#include "sim/perceptions.h"
#include "sim/z01_policy.h"
#include <vision_interface/msg/ball.hpp>
#include <robot_interfaces/msg/ball.hpp>
#include <Eigen/Geometry>
namespace sim {
struct ClientConfig {
    std::string team = "Z01Blue", field = "middle", localization = "truth", models, assets;
    int player = 1, team_id = 29, players = 3;
};
class Z01Bridge : public rclcpp::Node {
  public:
    Z01Bridge(std::shared_ptr<Brain> brain, ClientConfig config);
    void receive(const Perceptions &p, bool accept_localization = true);
    std::string action();
    void test_command(std::array<double, 3> c) {
        command_ = c;
        state_ = 6;
    }
    void test_kick();
    const PolicySample &sample() const { return sample_; }
    std::string active_model() const { return motion_name(active_); }
    std::string odometry_status() const {
        return config_.localization == "truth" ? "TRUTH" : odometry_.status;
    }

  private:
    void intent(const robot_interfaces::msg::RobotIntent &m);
    void switch_policy(Motion motion);
    void publish_status();
    void publish_game(const Perceptions &p);
    void publish_vision(const Perceptions &p);
    Eigen::Vector3d project(const SeenObject &obj) const;
    std::shared_ptr<Brain> brain_;
    ClientConfig config_;
    Z01Motion motion_;
    Motion active_ = Motion::walk;
    OdometryResult odometry_;
    PolicySample sample_;
    Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity(),
                    cam_rotation_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d cam_origin_ = Eigen::Vector3d::Zero();
    std::array<double, 3> command_{};
    std::array<double, 2> head_{0, 0}, head_target_{0, 0};
    double first_time_ = -1, fallen_since_ = -1, recovered_since_ = -1, recovery_start_ = 0;
    double yaw_origin_ = 0, truth_x0_ = 0, truth_y0_ = 0;
    bool truth_origin_ = false, has_fallen_ = false, reset_policy_ = true;
    uint8_t state_ = 2;
    robot_interfaces::msg::RobotIntent active_intent_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::Subscription<robot_interfaces::msg::RobotIntent>::SharedPtr intent_sub_;
    rclcpp::Subscription<robot_interfaces::msg::HeadControl>::SharedPtr head_sub_;
    rclcpp::Publisher<robot_interfaces::msg::RobotState>::SharedPtr state_pub_;
    rclcpp::Publisher<robot_interfaces::msg::JointStates>::SharedPtr joints_pub_;
    rclcpp::Publisher<yesense_interface::msg::NavAll>::SharedPtr imu_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr recovery_pub_;
    rclcpp::Publisher<robot_interfaces::msg::RlManagerStatus>::SharedPtr rl_pub_;
    rclcpp::Publisher<robot_interfaces::msg::RobotIntent>::SharedPtr intent_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr truth_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr head_pose_pub_;
    rclcpp::Publisher<vision_interface::msg::Detections>::SharedPtr vision_pub_;
    rclcpp::Publisher<vision_interface::msg::Ball>::SharedPtr ball_pub_;
    rclcpp::Subscription<robot_interfaces::msg::Ball>::SharedPtr ball_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr goal_normal_sub_;
};
} // namespace sim
