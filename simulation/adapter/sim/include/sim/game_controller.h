#pragma once

#include "sim/perceptions.h"
#include <game_controller_interface/msg/game_control_data.hpp>
#include <optional>

namespace sim {
std::optional<game_controller_interface::msg::GameControlData>
game_control_message(const Perceptions &perceptions, const std::string &team,
                     int team_id, int players, bool large_field);
}
