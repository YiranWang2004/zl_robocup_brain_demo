#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include <unistd.h>

#include "robot_common/ankle_transform.hpp"
#include "robot_control/ankle_command_converter.hpp"
#include "robot_control/joint_command_filter.hpp"
#include "robot_router/command_router.hpp"

namespace {

using robot_interfaces::msg::JointCommands;
using robot_interfaces::msg::JointStates;

struct MotorTarget {
    float position, velocity, effort, kp, kd;
    bool enable;
};

struct MotorState {
    float position, velocity;
};

static_assert(sizeof(MotorTarget) == 24 && sizeof(MotorState) == 8);

class MotorTransport {
public:
    MotorTransport(const char *config, const char *const *names, size_t count,
                   int ankle_mode, double torque_limit, double feedforward_scale)
        : names_(names, names + count), router_({config}), filter_(config) {
        for (size_t i = 0; i < names_.size(); ++i) indices_.emplace(names_[i], i);
        robot_interfaces::msg::DriverStatus driver;
        driver.status = robot_interfaces::msg::DriverStatus::STATUS_ONLINE;
        router_.updateDriverStatus(driver);
        ankle_.SetMode(static_cast<robot_control::AnkleCommandConverter::Mode>(ankle_mode),
                       torque_limit, feedforward_scale);
    }

    void feedback(const MotorState *input, bool series, MotorState *output) {
        JointStates environment;
        for (size_t i = 0; i < names_.size(); ++i) {
            auto &joint = environment.states.emplace_back();
            joint.joint_name = names_[i];
            joint.position = input[i].position;
            joint.velocity = input[i].velocity;
            joint.enabled = true;
        }
        ankle_.CacheEnvStates(environment);
        if (series) robot_common::ankle_transform::convertToSeries(environment.states);
        ankle_.CacheModelStates(environment);
        for (const auto &joint : environment.states)
            output[indices_.at(joint.joint_name)] = {joint.position, joint.velocity};
    }

    void command(uint8_t state, uint8_t type, bool series, const MotorTarget *input,
                 const MotorTarget *head, MotorTarget *output) {
        robot_interfaces::msg::RobotState system;
        system.state = state;
        router_.updateSystemState(system);
        if (head) {
            JointCommands external;
            external.source = "external";
            external.type = JointCommands::TYPE_EXTERNAL;
            append(external, "head_yaw", head[0]);
            append(external, "head_pitch", head[1]);
            router_.cacheExternalCommands(external);
        }
        JointCommands policy;
        policy.source = "rl_manager";
        policy.type = type;
        policy.ankle_in_series = series;
        for (size_t i = 0; i < names_.size(); ++i) append(policy, names_[i], input[i]);
        auto filtered = filter_.filter(router_.merge(policy));
        if (!filtered.accepted) throw std::runtime_error(filtered.reason);
        if (series) ankle_.Convert(filtered.commands.commands);
        for (const auto &joint : filtered.commands.commands)
            output[indices_.at(joint.joint_name)] = {
                joint.position, joint.velocity, joint.effort, joint.kp, joint.kd, joint.enable};
    }

private:
    static void append(JointCommands &frame, const std::string &name, const MotorTarget &target) {
        auto &joint = frame.commands.emplace_back();
        joint.joint_name = name;
        joint.position = target.position;
        joint.velocity = target.velocity;
        joint.effort = target.effort;
        joint.kp = target.kp;
        joint.kd = target.kd;
        joint.enable = target.enable;
    }

    std::vector<std::string> names_;
    std::unordered_map<std::string, size_t> indices_;
    robot_router::CommandRouter router_;
    robot_control::JointCommandFilter filter_;
    robot_control::AnkleCommandConverter ankle_;
};

} // namespace

int main(int argc, char **argv) {
    if (argc < 6) return 1;
    FILE *pipe = fdopen(dup(STDOUT_FILENO), "wb");
    if (!pipe || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;
    try {
        const size_t count = argc - 5;
        MotorTransport motor(argv[1], argv + 5, count, std::stoi(argv[2]),
                             std::stod(argv[3]), std::stod(argv[4]));
        std::vector<MotorState> states(count), feedback(count);
        std::vector<MotorTarget> targets(count), commands(count);
        MotorTarget head[2];
        // Requests contain a five-byte header followed by fixed-width motor
        // records in the order agreed by argv. Replies contain only records.
        uint8_t request[5]{};
        while (std::fread(request, 1, sizeof(request), stdin) == sizeof(request)) {
            if (request[0] == 'F') {
                if (std::fread(states.data(), sizeof(MotorState), count, stdin) != count) return 1;
                motor.feedback(states.data(), request[3], feedback.data());
                if (std::fwrite(feedback.data(), sizeof(MotorState), count, pipe) != count) return 1;
            } else if (request[0] == 'C') {
                if (std::fread(targets.data(), sizeof(MotorTarget), count, stdin) != count ||
                    (request[4] && std::fread(head, sizeof(MotorTarget), 2, stdin) != 2)) return 1;
                motor.command(request[1], request[2], request[3], targets.data(),
                              request[4] ? head : nullptr, commands.data());
                if (std::fwrite(commands.data(), sizeof(MotorTarget), count, pipe) != count) return 1;
            } else {
                return 1;
            }
            if (std::fflush(pipe)) return 1;
        }
    } catch (const std::exception &error) {
        std::fprintf(stderr, "Z01 motor command: %s\n", error.what());
        return 1;
    }
    return std::fclose(pipe) ? 1 : 0;
}
