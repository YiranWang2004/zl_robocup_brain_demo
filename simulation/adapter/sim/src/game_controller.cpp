#include "sim/game_controller.h"
#include "RoboCupGameControlData.h"

#include <algorithm>
#include <string_view>

namespace sim {
namespace {
template <std::size_t N>
std::optional<uint8_t> code(std::string_view label,
                            const std::array<std::string_view, N> &labels) {
    const auto it = std::find(labels.begin(), labels.end(), label);
    if (it == labels.end()) return std::nullopt;
    return static_cast<uint8_t>(it - labels.begin());
}

constexpr std::array<std::string_view, 5> states{
    "initial", "ready", "set", "playing", "finished"};
constexpr std::array<std::string_view, 7> restarts{
    "none", "direct_free_kick", "indirect_free_kick", "penalty_kick", "throw_in",
    "goal_kick", "corner_kick"};
constexpr std::array<std::string_view, 14> penalties{
    "none", "illegal_positioning", "motion_in_set", "motion_in_stop", "local_game_stuck",
    "incapable_robot", "pick_up", "ball_holding", "leaving_the_field",
    "playing_with_arms_hands", "pushing", "cautioned", "sent_off", "substitute"};
}

std::optional<game_controller_interface::msg::GameControlData>
game_control_message(const Perceptions &p, const std::string &team,
                     int team_id, int players, bool large_field) {
    if (!p.has_gs || team_id < 1 || team_id >= DROPBALL ||
        players < 1 || players > HL_MAX_NUM_PLAYERS)
        return std::nullopt;
    const auto state = code(p.game_state, states);
    const auto restart = code(p.set_play.empty() || p.set_play == "kick_off" ? "none" : p.set_play,
                              restarts);
    if (!state || !restart) return std::nullopt;
    if (std::count_if(p.teams.begin(), p.teams.end(), [&](const auto &t) { return t.name == team; }) != 1)
        return std::nullopt;

    game_controller_interface::msg::GameControlData msg;
    msg.header = {'R', 'G', 'm', 'e'};
    msg.version = 20;
    msg.players_per_team = players;
    msg.game_type = large_field ? 2 : 1;
    msg.state = *state;
    msg.set_play = *restart;
    msg.stopped = p.stopped;
    msg.first_half = p.game_phase == "first_half" || p.game_phase == "first_extra_half";
    if (p.game_phase == "penalty_shootout")
        msg.game_phase = 1;
    else if (p.game_phase == "first_extra_half" || p.game_phase == "second_extra_half")
        msg.game_phase = 2;
    else if (p.game_phase == "timeout")
        msg.game_phase = 3;
    else if (p.game_phase != "first_half" && p.game_phase != "second_half")
        return std::nullopt;
    msg.kick_off_team = DROPBALL;
    msg.signed_secs_remaining = std::clamp(p.remaining_time, -32768, 32767);
    msg.signed_secondary_time = std::clamp(p.secondary_time, -32768, 32767);
    msg.secs_remaining = std::max<int>(0, msg.signed_secs_remaining);
    msg.secondary_time = std::max<int>(0, msg.signed_secondary_time);
    for (std::size_t i = 0; i < p.teams.size(); ++i) {
        const auto &source = p.teams[i];
        auto &dest = msg.teams[i];
        dest.team_number = source.name == team ? team_id : 0;
        if (!p.kicking_team.empty() && p.kicking_team == source.name)
            msg.kick_off_team = dest.team_number;
        dest.score = std::clamp(source.score, 0, 255);
        dest.penalty_shot = std::clamp(source.penalty_shot, 0, 255);
        dest.single_shots = std::clamp(source.single_shots, 0, 65535);
        dest.message_budget = std::clamp(source.message_budget, 0, 65535);
        dest.players.resize(HL_MAX_NUM_PLAYERS);
        for (int j = 0; j < HL_MAX_NUM_PLAYERS; ++j) {
            dest.players[j].penalty = PENALTY_SUBSTITUTE;
            dest.players[j].goal_keeper = j + 1 == source.goalkeeper;
        }
        for (const auto &player : source.players) {
            if (player.id < 1 || player.id > players) continue;
            auto &target = dest.players[player.id - 1];
            const auto penalty = code(player.penalty.empty() ? "none" : player.penalty, penalties);
            target.penalty = penalty && *penalty < 12 ? *penalty : PENALTY_SUBSTITUTE;
            target.red_card_count = player.penalty == "sent_off";
            target.secs_till_unpenalised = std::clamp(player.secs_till_unpenalised, 0, 255);
            target.yellow_card_count = std::clamp(player.cautions, 0, 255);
        }
    }
    return msg;
}
}
