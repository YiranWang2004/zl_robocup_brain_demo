#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "game_controller_interface/msg/game_control_data.hpp"

namespace gc20 {
using Message = game_controller_interface::msg::GameControlData;
constexpr uint8_t version = 20;
constexpr uint8_t no_team = 255;
constexpr uint8_t squad_size = 20;
constexpr int data_port = 3838;
constexpr int return_port = 3939;
constexpr std::size_t packet_size = 158;
constexpr std::size_t status_size = 32;

enum Phase : uint8_t { normal, shootout, extra_time, timeout };
enum State : uint8_t { initial, ready, set, playing, finished };
enum SetPlay : uint8_t { none, direct, indirect, penalty_kick, throw_in, goal_kick, corner };
enum Penalty : uint8_t {
    unpenalized, illegal_positioning, motion_in_set, motion_in_stop, local_game_stuck,
    incapable, pick_up, ball_holding, leaving_field, arms_hands, pushing, cautioned, sent_off,
    substitute
};

std::optional<Message> decode(const uint8_t *bytes, std::size_t length);
bool valid(const Message &msg);

struct Decision {
    const char *state;
    const char *restart;
    const char *substate_type;
    const char *substate;
    bool our_restart;
    bool stopped;
    bool direct_shot;
    bool wait_for_ball_free;
    bool penalty_in_play;
};
Decision interpret(const Message &msg, int team_id);
bool is_penalized(const Message &msg, const game_controller_interface::msg::TeamInfo &team,
                  int player_number);

using StatusPacket = std::array<uint8_t, status_size>;
// Pose and ball coordinates are in meters here. The wire format uses millimeters.
StatusPacket encode_status(uint8_t team, uint8_t player, bool fallen,
                           const std::array<double, 3> &pose, double ball_age,
                           const std::array<double, 2> &ball);

// Dedicated socket used by the physical Brain. The caller polls on its tick thread.
class Receiver {
public:
    explicit Receiver(int port);
    ~Receiver();
    Receiver(const Receiver &) = delete;
    Receiver &operator=(const Receiver &) = delete;
    std::optional<Message> receive_latest(int team_id);
private:
    int socket_ = -1;
};
}
