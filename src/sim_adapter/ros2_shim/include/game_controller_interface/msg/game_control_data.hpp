#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include "game_controller_interface/msg/team_info.hpp"

namespace game_controller_interface::msg {
struct GameControlData {
    std::array<uint8_t, 4> header{};
    uint8_t version = 0, packet_number = 0, players_per_team = 0, competition_type = 0;
    bool stopped = false;
    uint8_t game_phase = 0, state = 0, set_play = 0;
    bool first_half = false;
    uint8_t kicking_team = 255;
    int16_t secs_remaining = 0, secondary_time = 0;
    std::array<TeamInfo, 2> teams{};
    using SharedPtr = std::shared_ptr<GameControlData>;
    using ConstSharedPtr = std::shared_ptr<const GameControlData>;
};
}
