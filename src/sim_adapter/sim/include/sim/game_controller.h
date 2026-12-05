#pragma once

#include "game_controller_v20.h"
#include "sim/perceptions.h"

namespace sim {
// GS carries team names, so use the configured ID for our team and local ID 0
// for the opponent. 255 still means no team was awarded the restart.
std::optional<gc20::Message> game_control_message(const Perceptions &p, const std::string &team,
                                                int team_id, int players, bool large_field);
}
