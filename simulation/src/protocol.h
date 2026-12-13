#pragma once

#include <game_controller_interface/msg/game_control_data.hpp>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rcss {
using GameControl = game_controller_interface::msg::GameControlData;
using Bytes = std::vector<uint8_t>;

// RCSS Z01 robot.xml: every wire sensor is q_<name>, every effector is <name>.
// The ankle names refer to the two parallel motors.
inline constexpr std::array<std::string_view, 29> names = {
    "head_yaw","head_pitch",
    "left_shoulder_pitch","left_shoulder_roll","left_shoulder_yaw","left_elbow",
    "left_wrist_yaw","left_wrist_pitch","left_wrist_roll",
    "right_shoulder_pitch","right_shoulder_roll","right_shoulder_yaw","right_elbow",
    "right_wrist_yaw","right_wrist_pitch","right_wrist_roll","waist_yaw",
    "left_hip_pitch","left_hip_roll","left_hip_yaw","left_knee","left_ankle_pitch","left_ankle_roll",
    "right_hip_pitch","right_hip_roll","right_hip_yaw","right_knee","right_ankle_pitch","right_ankle_roll"
};
struct Joint { double q{}, dq{}; }; // radians and rad/s
struct Motor { double q{}, dq{}, kp{}, kd{}, tau{}; };
using Motors = std::array<Motor, names.size()>;
struct Body {
    double time{};
    Eigen::Quaterniond orientation;
    Eigen::Vector3d gyro, accel; // rad/s, m/s²
    std::array<Joint, names.size()> joints;
};
struct Player {
    std::string team;
    int id{}, number{}, count{};
};
struct Frame {
    std::optional<uint32_t> imageId;
    std::optional<Body> body;
    Eigen::Vector3d position; // placement checks and diagnostics only
    std::string phase, penalty;
    bool home{};
    GameControl game;
};
struct Image {
    uint32_t id;
    double capture;
    unsigned width, height;
    float fx, fy, cx, cy, depthScale;
    Bytes rgb, depth;
};
struct Beam { double x, y, yawDegrees; };

Frame decodeFrame(std::string_view text, const Player& player);
Image decodeImage(const Bytes& packet, uint32_t announcedId);
std::string response(const Motors* motors, bool subscribe, std::optional<Beam> beam = {});
Bytes receivePacket(int fd);
void sendPacket(int fd, std::string_view text);

class Connection {
public:
    Connection(const std::string& host, int port, const Player& player, int timeoutSeconds=0);
    ~Connection();
    Connection(const Connection&) = delete;
    Connection& operator=(const Connection&) = delete;
    Frame next(std::optional<Image>& image);
    void reply(const Motors* motors, std::optional<Beam> beam = {});
private:
    int fd = -1;
    Player player;
    bool subscribe = true;
    double lastTime = -1, lastCapture = -1, lastImageAt = -1;
};
} // namespace rcss
