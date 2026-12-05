#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <netinet/in.h>
#include <optional>
#include <thread>

#include "game_controller_v20.h"
#include "team_communication_msg.h"

class Brain;
namespace rclcpp { class Time; }

class BrainCommunication {
public:
    explicit BrainCommunication(Brain *brain);
    ~BrainCommunication();

    void initTeamCommunication();
    void updateTeamCommunication();
    void startGameControllerStatus();
    void updateGameControllerStatus();

private:
    void sendTeamMessage(const rclcpp::Time &now);
    void applyTeamMessage(const TeamCommunicationMsg &msg, const rclcpp::Time &now);
    void unicastToGameController();

    Brain *brain_;
    int team_socket_ = -1;
    int team_id_ = -1;
    int message_id_ = 0;
    int64_t next_send_ns_ = -1;
    sockaddr_in team_target_{};

    int _gc_send_socket = -1;
    sockaddr_in _gcsaddr{};
    std::atomic<bool> gc_running_{false};
    std::thread gc_thread_;
    std::mutex gc_status_mutex_;
    std::optional<gc20::StatusPacket> gc_status_;
    static constexpr int kGcIntervalMs = 1000;
};
