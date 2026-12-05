#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include "game_controller_interface/msg/robot_info.hpp"

namespace game_controller_interface::msg {
struct TeamInfo {
    uint8_t team_number = 0, field_player_colour = 0, goalkeeper_colour = 0;
    uint8_t goalkeeper = 0, score = 0, penalty_shot = 0;
    uint16_t single_shots = 0, message_budget = 0;
    std::array<RobotInfo, 20> players{};
    using SharedPtr = std::shared_ptr<TeamInfo>;
    using ConstSharedPtr = std::shared_ptr<const TeamInfo>;
};
}
