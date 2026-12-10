#include "sim/z01_policy.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

extern char **environ;

namespace sim {
const std::array<std::string, 29> z01_joints = {
    "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw", "left_elbow",
    "left_wrist_yaw",      "left_wrist_pitch",   "left_wrist_roll",   "right_shoulder_pitch",
    "right_shoulder_roll", "right_shoulder_yaw", "right_elbow",       "right_wrist_yaw",
    "right_wrist_pitch",   "right_wrist_roll",   "waist_yaw",         "left_hip_pitch",
    "left_hip_roll",       "left_hip_yaw",       "left_knee",         "left_ankle_pitch",
    "left_ankle_roll",     "right_hip_pitch",    "right_hip_roll",    "right_hip_yaw",
    "right_knee",          "right_ankle_pitch",  "right_ankle_roll",  "head_yaw",
    "head_pitch"};
const char *motion_name(Motion motion) {
    switch (motion) {
    case Motion::walk: return "z01_pa_walk";
    case Motion::kick: return "t4_kicking";
    case Motion::recovery: return "z01_amp_recovery";
    }
    throw std::invalid_argument("unknown Z01 motion");
}

namespace {
template <std::size_t N>
void writeArray(std::ostream &out, const std::array<double, N> &array) {
    out << '[';
    for (std::size_t i = 0; i < N; ++i) {
        if (!std::isfinite(array[i])) throw std::runtime_error("nonfinite motion input");
        if (i) out << ',';
        out << array[i];
    }
    out << ']';
}

template <std::size_t N>
std::array<double, N> readArray(const YAML::Node &node) {
    if (!node.IsSequence() || node.size() != N)
        throw std::runtime_error("invalid official motion response shape");
    std::array<double, N> array{};
    for (std::size_t i = 0; i < N; ++i) {
        array[i] = node[i].as<double>();
        if (!std::isfinite(array[i])) throw std::runtime_error("nonfinite motion response");
    }
    return array;
}

Targets readTargets(const YAML::Node &node) {
    Targets targets{};
    if (!node.IsSequence() || node.size() != targets.size())
        throw std::runtime_error("official motion response is missing joint targets");
    for (std::size_t i = 0; i < targets.size(); ++i) {
        const auto values = readArray<5>(node[i]);
        targets[i] = {values[0], values[1], values[2], values[3], values[4]};
    }
    return targets;
}

std::ostringstream motionRequest(const char *mode, Motion motion, const PolicySample &sample) {
    std::ostringstream message;
    message << std::setprecision(17) << std::boolalpha << "{\"mode\":\"" << mode
            << "\",\"policy\":\"" << motion_name(motion) << "\",\"time\":" << sample.time
            << ",\"q\":";
    writeArray(message, sample.q);
    message << ",\"dq\":";
    writeArray(message, sample.dq);
    message << ",\"gyro\":";
    writeArray(message, sample.gyro);
    message << ",\"quat\":";
    writeArray(message, sample.quat);
    return message;
}
} // namespace

Z01Motion::Z01Motion(const std::string &assets, const std::string &models) {
    const auto motor = std::filesystem::read_symlink("/proc/self/exe").parent_path() / "z01_motor_transport";
    int pair[2]{};
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair))
        throw std::runtime_error("cannot create official motion socketpair");

    posix_spawn_file_actions_t actions;
    int result = posix_spawn_file_actions_init(&actions);
    if (!result) {
        result = posix_spawn_file_actions_adddup2(&actions, pair[1], STDIN_FILENO);
        if (!result) result = posix_spawn_file_actions_adddup2(&actions, pair[1], STDOUT_FILENO);
        std::string python = assets + "/simulation/.local/venv/bin/python";
        std::string script = assets + "/simulation/adapter/official_motion.py";
        char *argv[] = {python.data(), script.data(), const_cast<char *>(models.c_str()),
                        const_cast<char *>(motor.c_str()), nullptr};
        if (!result) result = posix_spawn(&worker_, python.c_str(), &actions, nullptr, argv, environ);
        posix_spawn_file_actions_destroy(&actions);
    }
    close(pair[1]);
    if (result) {
        close(pair[0]);
        throw std::runtime_error("cannot launch official motion worker: " + std::to_string(result));
    }
    socket_ = pair[0];
    try {
        std::ostringstream joints;
        joints << '[';
        for (std::size_t i = 0; i < z01_joints.size(); ++i) {
            if (i) joints << ',';
            joints << '"' << z01_joints[i] << '"';
        }
        joints << ']';
        reference_ = readTargets(YAML::Load(exchange(joints.str()))["reference"]);
    } catch (...) {
        stop();
        throw;
    }
}

Z01Motion::~Z01Motion() { stop(); }

void Z01Motion::stop() noexcept {
    if (socket_ >= 0) {
        shutdown(socket_, SHUT_RDWR);
        close(socket_);
        socket_ = -1;
    }
    if (worker_ <= 0) return;
    for (int i = 0; i < 20; ++i) {
        const auto status = waitpid(worker_, nullptr, WNOHANG);
        if (status == worker_ || (status < 0 && errno == ECHILD)) {
            worker_ = -1;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    kill(worker_, SIGKILL);
    while (waitpid(worker_, nullptr, 0) < 0 && errno == EINTR) {}
    worker_ = -1;
}

std::string Z01Motion::exchange(const std::string &message) {
    const std::string line = message + '\n';
    std::size_t sent = 0;
    while (sent < line.size()) {
        const auto received = send(socket_, line.data() + sent, line.size() - sent, MSG_NOSIGNAL);
        if (received < 0 && errno == EINTR) continue;
        if (received <= 0) throw std::runtime_error("official motion worker disconnected");
        sent += static_cast<std::size_t>(received);
    }

    std::string response;
    while (response.size() < 8192) {
        pollfd fd{socket_, POLLIN, 0};
        const int ready = poll(&fd, 1, 10000);
        if (ready < 0 && errno == EINTR) throw std::runtime_error("official motion wait interrupted");
        if (ready <= 0) throw std::runtime_error("official motion worker timed out");
        char buffer[2048];
        const auto size = recv(socket_, buffer, sizeof(buffer), 0);
        if (size <= 0) throw std::runtime_error("official motion worker exited; see worker stderr");
        response.append(buffer, static_cast<std::size_t>(size));
        if (response.back() == '\n') return response;
    }
    throw std::runtime_error("official motion response exceeds size limit");
}

MotorCommands Z01Motion::step(Motion motion, const PolicySample &sample, bool reset,
                             uint8_t state, bool run, bool damping,
                             const std::optional<std::array<double, 3>> &head) {
    auto message = motionRequest("policy", motion, sample);
    message << ",\"euler\":";
    writeArray(message, sample.euler);
    message << ",\"command\":";
    writeArray(message, sample.command);
    message << ",\"ball\":";
    writeArray(message, sample.ball);
    message << ",\"ball_stamp_ns\":" << sample.ball_stamp_ns
            << ",\"ball_confidence\":" << sample.ball_confidence << ",\"goal\":";
    if (sample.goal) writeArray(message, *sample.goal);
    else message << "null";
    message << ",\"normal\":";
    if (sample.normal) writeArray(message, *sample.normal);
    else message << "null";
    message << ",\"reset\":" << reset << ",\"state\":" << int(state)
            << ",\"run\":" << run << ",\"damping\":" << damping << ",\"head\":";
    if (head) writeArray(message, *head);
    else message << "null";
    message << '}';
    const auto response = YAML::Load(exchange(message.str()));
    ended_ = response["ended"].as<bool>();
    MotorCommands commands{readTargets(response["targets"]), {}};
    for (const auto &step : response["steps"]) {
        MotorStep timed{step[0].as<double>(), {}};
        if (!std::isfinite(timed.offset) || timed.offset <= 0 || timed.offset >= .02)
            throw std::runtime_error("invalid motor command offset");
        for (const auto &target : step[1]) {
            const auto values = readArray<6>(target);
            if (values[0] < 0 || values[0] >= z01_joints.size() || std::floor(values[0]) != values[0])
                throw std::runtime_error("invalid motor command joint index");
            timed.targets.emplace_back(static_cast<std::size_t>(values[0]),
                                       JointTarget{values[1], values[2], values[3], values[4], values[5]});
        }
        commands.steps.push_back(std::move(timed));
    }
    return commands;
}

OdometryResult Z01Motion::odometry(Motion motion, const PolicySample &sample, bool active) {
    auto message = motionRequest("odometry", motion, sample);
    message << ",\"active\":" << active << '}';
    const auto response = YAML::Load(exchange(message.str()));
    return {readArray<2>(response["position"]), readArray<4>(response["orientation"]),
            response["status"].as<std::string>()};
}

} // namespace sim
