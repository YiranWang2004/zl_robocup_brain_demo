#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <sys/types.h>
#include <utility>
#include <vector>

namespace sim {

extern const std::array<std::string, 29> z01_joints;

enum class Motion { walk, kick, recovery };
const char *motion_name(Motion motion);

struct PolicySample {
    std::array<double, 29> q{}, dq{};
    std::array<double, 3> gyro{}, euler{}, command{};
    std::array<double, 4> quat{1, 0, 0, 0};
    std::array<double, 2> ball{};
    std::optional<std::array<double, 3>> goal, normal;
    double time = 0, ball_confidence = 0;
    int64_t ball_stamp_ns = -1;
    bool ball_visible = false;
};

struct JointTarget {
    double q = 0, dq = 0, tau = 0, kp = 0, kd = 0;
};
using Targets = std::array<JointTarget, 29>;

struct MotorStep {
    double offset;
    std::vector<std::pair<std::size_t, JointTarget>> targets;
};

struct MotorCommands {
    Targets targets;
    std::vector<MotorStep> steps;
};

struct OdometryResult {
    std::array<double, 2> position{};
    std::array<double, 4> orientation{0, 0, 0, 1};
    std::string status = "INITIALIZING";
};

// Owns one local worker running the installed official motion and odometry code.
class Z01Motion {
public:
    Z01Motion(const std::string &assets, const std::string &models);
    ~Z01Motion();
    Z01Motion(const Z01Motion &) = delete;
    Z01Motion &operator=(const Z01Motion &) = delete;

    MotorCommands step(Motion motion, const PolicySample &sample, bool reset,
                       uint8_t state, bool run, bool damping,
                       const std::optional<std::array<double, 3>> &head);
    OdometryResult odometry(Motion motion, const PolicySample &sample, bool active);
    const Targets &reference() const { return reference_; }
    bool ended() const { return ended_; }

private:
    std::string exchange(const std::string &message);
    void stop() noexcept;
    int socket_ = -1;
    pid_t worker_ = -1;
    Targets reference_{};
    bool ended_ = false;
};

} // namespace sim
