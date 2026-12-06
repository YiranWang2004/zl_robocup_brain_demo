#include "brain.h"
#include "brain_communication.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <system_error>

namespace {
constexpr int kTeamPortBase = 10000;
constexpr int64_t kTeamIntervalNs = 100'000'000;

void requireNetwork(bool ok, const char *operation) {
    if (!ok)
        throw std::system_error(errno, std::generic_category(), operation);
}

void closeSocket(int &fd) {
    if (fd >= 0) {
        close(fd);
        fd = -1;
    }
}
}  // namespace

BrainCommunication::BrainCommunication(Brain *brain) : brain_(brain) {}

BrainCommunication::~BrainCommunication() {
    gc_running_ = false;
    if (gc_thread_.joinable()) gc_thread_.join();
    closeSocket(_gc_send_socket);
    closeSocket(team_socket_);
}

void BrainCommunication::startGameControllerStatus() {
    const auto address = brain_->config->get_game_control_ip();
    _gcsaddr.sin_family = AF_INET;
    _gcsaddr.sin_port = htons(gc20::return_port);
    if (inet_pton(AF_INET, address.c_str(), &_gcsaddr.sin_addr) != 1)
        throw std::invalid_argument("game_control_ip must be an IPv4 address");
    _gc_send_socket = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    requireNetwork(_gc_send_socket >= 0, "GameController socket");
    gc_running_ = true;
    gc_thread_ = std::thread([this] { unicastToGameController(); });
}

void BrainCommunication::initTeamCommunication() {
    const int team = brain_->config->get_team_id();
    const auto address = brain_->get_parameter("team_communication.broadcast_ip").as_string();
    sockaddr_in target{};
    target.sin_family = AF_INET;
    if (team < 0 || team >= gc20::no_team)
        throw std::invalid_argument("invalid team number for team communication");
    target.sin_port = htons(kTeamPortBase + team);
    if (inet_pton(AF_INET, address.c_str(), &target.sin_addr) != 1)
        throw std::invalid_argument("team_communication.broadcast_ip must be an IPv4 address");

    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    try {
        requireNetwork(fd >= 0, "team UDP socket");
        const int enabled = 1;
        requireNetwork(setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &enabled, sizeof(enabled)) == 0,
                       "team SO_BROADCAST");
        requireNetwork(setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled)) == 0,
                       "team SO_REUSEADDR");
        sockaddr_in local = target;
        if ((ntohl(target.sin_addr.s_addr) >> 24) != 127)
            local.sin_addr.s_addr = htonl(INADDR_ANY);
        requireNetwork(bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) == 0,
                       "team UDP bind");
    } catch (...) {
        closeSocket(fd);
        throw;
    }

    closeSocket(team_socket_);
    team_socket_ = fd;
    team_target_ = target;
    team_id_ = team;
    next_send_ns_ = -1;
    RCLCPP_INFO(brain_->get_logger(), "Team communication UDP %s:%d",
                address.c_str(), kTeamPortBase + team);
}

void BrainCommunication::updateTeamCommunication() {
    if (!brain_->config->get_enable_com()) return;
    if (team_id_ != brain_->config->get_team_id()) {
        try {
            initTeamCommunication();
        } catch (const std::exception &e) {
            RCLCPP_ERROR_THROTTLE(brain_->get_logger(), *brain_->get_clock(), 1000, "%s", e.what());
            return;
        }
        for (auto &teammate : brain_->data->tmStatus) teammate.isAlive = false;
    }

    const auto now = brain_->now();
    TeamCommunicationMsg msg{};
    for (;;) {
        const auto size = recv(team_socket_, &msg, sizeof(msg), MSG_TRUNC);
        if (size < 0) {
            if (errno == EINTR) continue;
            if (errno != EAGAIN && errno != EWOULDBLOCK)
                RCLCPP_WARN_THROTTLE(brain_->get_logger(), *brain_->get_clock(), 1000,
                                     "Team UDP receive failed: %s", strerror(errno));
            break;
        }
        if (size == sizeof(msg) && msg.validation == VALIDATION_COMMUNICATION &&
            msg.teamId == team_id_ && msg.playerId != brain_->config->get_player_id())
            applyTeamMessage(msg, now);
    }

    if (now.nanoseconds() >= next_send_ns_) {
        sendTeamMessage(now);
        next_send_ns_ = now.nanoseconds() + kTeamIntervalNs;
    }
}

void BrainCommunication::sendTeamMessage(const rclcpp::Time &now) {
    TeamCommunicationMsg msg{};
    const auto &data = *brain_->data;
    const auto role = brain_->tree->getEntry<std::string>("player_role");
    const bool calibrated = brain_->tree->getEntry<bool>("odom_calibrated");
    msg.communicationId = message_id_++;
    msg.teamId = team_id_;
    msg.playerId = brain_->config->get_player_id();
    msg.playerRole = role == "striker" ? 1 : role == "goal_keeper" ? 2 : 3;
    msg.isAlive = data.tmImAlive && calibrated;
    const bool yielding = data.ownRestart.waitsForAnotherPlayer(msg.playerId, data.liveCount);
    msg.isLead = data.tmImLead && !yielding;
    msg.ballDetected = data.ballDetected && calibrated && !yielding;
    msg.ballLocationKnown = brain_->tree->getEntry<bool>("ball_location_known") && calibrated;
    msg.ballConfidence = calibrated ? data.ball.confidence : 0.0;
    msg.ballRange = data.ball.range;
    msg.cost = yielding ? 1e6 : data.tmMyCost;
    msg.ballPosToField = data.ball.posToField;
    msg.robotPoseToField = data.robotPoseToField;
    msg.kickDir = data.kickDir;
    msg.thetaRb = data.robotBallAngleToField;
    msg.cmdId = data.tmMyCmdId;
    msg.cmd = data.tmMyCmd;
    if (sendto(team_socket_, &msg, sizeof(msg), 0, reinterpret_cast<const sockaddr *>(&team_target_),
               sizeof(team_target_)) != sizeof(msg)) {
        RCLCPP_WARN_THROTTLE(brain_->get_logger(), *brain_->get_clock(), 1000,
                             "Team UDP send failed: %s", strerror(errno));
        return;
    }
    brain_->data->sendId = msg.communicationId;
    brain_->data->sendTime = now;
}

void BrainCommunication::applyTeamMessage(const TeamCommunicationMsg &msg, const rclcpp::Time &now) {
    const int index = msg.playerId - 1;
    auto &data = *brain_->data;
    if (index < 0 || index >= MAX_NUM_PLAYERS || data.penalty[index] == gc20::substitute) return;

    auto &status = data.tmStatus[index];
    status.role = msg.playerRole == 1 ? "striker" : msg.playerRole == 2 ? "goal_keeper" : "unknown";
    status.isAlive = msg.isAlive;
    status.isLead = msg.isLead;
    status.ballDetected = msg.ballDetected;
    status.ballLocationKnown = msg.ballLocationKnown;
    status.ballConfidence = msg.ballConfidence;
    status.ballRange = msg.ballRange;
    status.cost = msg.cost;
    status.ballPosToField = msg.ballPosToField;
    status.robotPoseToField = msg.robotPoseToField;
    status.kickDir = msg.kickDir;
    status.thetaRb = msg.thetaRb;
    status.timeLastCom = now;
    status.cmd = msg.cmd;
    status.cmdId = msg.cmdId;
    if (msg.cmdId > data.tmCmdId) {
        data.tmCmdId = msg.cmdId;
        data.tmReceivedCmd = msg.cmd;
        data.tmLastCmdChangeTime = now;
    }
}

void BrainCommunication::updateGameControllerStatus() {
    const int team = brain_->config->get_team_id();
    const int player = brain_->config->get_player_id();
    if (team < 0 || team >= gc20::no_team || player < 1 || player > gc20::squad_size)
        return;
    const auto &pose = brain_->data->robotPoseToField;
    const auto &ball = brain_->data->ball;
    const auto recovery = brain_->data->recoveryState;
    const bool fallen = recovery == RobotRecoveryState::HAS_FALLEN ||
                        recovery == RobotRecoveryState::IS_GETTING_UP;
    const double ballAge = brain_->data->ballDetected
        ? brain_->msecsSince(ball.timePoint) / 1000.0 : -1.0;
    auto packet = gc20::encode_status(team, player, fallen, {pose.x, pose.y, pose.theta},
                                     ballAge, {ball.posToRobot.x, ball.posToRobot.y});
    std::lock_guard<std::mutex> lock(gc_status_mutex_);
    gc_status_ = packet;
}

void BrainCommunication::unicastToGameController() {
    while (gc_running_.load(std::memory_order_relaxed)) {
        std::optional<gc20::StatusPacket> packet;
        {
            std::lock_guard<std::mutex> lock(gc_status_mutex_);
            packet = gc_status_;
        }
        if (packet && sendto(_gc_send_socket, packet->data(), packet->size(), 0,
                             reinterpret_cast<const sockaddr *>(&_gcsaddr),
                             sizeof(_gcsaddr)) < 0) {
            std::cerr << "GameController status send failed: " << strerror(errno) << '\n';
        }
        this_thread::sleep_for(chrono::milliseconds(kGcIntervalMs));
    }
}
