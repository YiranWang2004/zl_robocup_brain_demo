#include "game_controller_v20.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <netinet/in.h>
#include <stdexcept>
#include <system_error>
#include <sys/socket.h>
#include <unistd.h>

namespace gc20 {
namespace {
constexpr std::array<uint8_t, 4> header{'R', 'G', 'm', 'e'};

uint16_t read_u16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

int16_t read_i16(const uint8_t *p) {
    const int value = read_u16(p);
    return static_cast<int16_t>(value < 0x8000 ? value : value - 0x10000);
}

void write_float(uint8_t *p, double value) {
    const float converted = static_cast<float>(value);
    const float finite = std::isfinite(converted) ? converted : 0.f;
    uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(finite));
    std::memcpy(&bits, &finite, sizeof(bits));
    for (unsigned i = 0; i < 4; ++i)
        p[i] = static_cast<uint8_t>(bits >> (8 * i));
}
}

bool valid(const Message &msg) {
    return msg.header == header && msg.version == version &&
           msg.players_per_team >= 1 && msg.players_per_team <= squad_size &&
           msg.competition_type <= 2 && msg.game_phase <= timeout && msg.state <= finished &&
           msg.set_play <= corner && msg.teams[0].team_number != msg.teams[1].team_number &&
           (msg.kicking_team == no_team || msg.kicking_team == msg.teams[0].team_number ||
            msg.kicking_team == msg.teams[1].team_number);
}

std::optional<Message> decode(const uint8_t *bytes, std::size_t length) {
    // See GameController/game_controller_msgs/src/control_message.rs. Integers on
    // the wire are little-endian, irrespective of the host ABI or struct padding.
    if (length != packet_size || !std::equal(header.begin(), header.end(), bytes) ||
        bytes[4] != version || bytes[8] > 1 || bytes[12] > 1)
        return std::nullopt;

    Message msg;
    msg.header = header;
    msg.version = bytes[4];
    msg.packet_number = bytes[5];
    msg.players_per_team = bytes[6];
    msg.competition_type = bytes[7];
    msg.stopped = bytes[8];
    msg.game_phase = bytes[9];
    msg.state = bytes[10];
    msg.set_play = bytes[11];
    msg.first_half = bytes[12];
    msg.kicking_team = bytes[13];
    msg.secs_remaining = read_i16(bytes + 14);
    msg.secondary_time = read_i16(bytes + 16);

    const uint8_t *p = bytes + 18;
    for (auto &team : msg.teams) {
        team.team_number = *p++;
        team.field_player_colour = *p++;
        team.goalkeeper_colour = *p++;
        team.goalkeeper = *p++;
        team.score = *p++;
        team.penalty_shot = *p++;
        team.single_shots = read_u16(p);
        team.message_budget = read_u16(p + 2);
        p += 4;
        for (auto &player : team.players) {
            player.penalty = *p++;
            player.secs_till_unpenalised = *p++;
            player.cautions = *p++;
        }
    }
    return valid(msg) ? std::optional<Message>{msg} : std::nullopt;
}

Decision interpret(const Message &msg, int team_id) {
    static constexpr const char *states[] = {"INITIAL", "READY", "SET", "PLAY", "END"};
    static constexpr const char *restarts[] = {
        "NONE", "DIRECT_FREEKICK", "INDIRECT_FREEKICK", "PENALTY_KICK",
        "THROW_IN", "GOAL_KICK", "CORNER_KICK"};
    const bool our_restart = msg.kicking_team != no_team && msg.kicking_team == team_id;
    const bool stopped = msg.stopped || msg.game_phase == timeout;
    const bool active_restart = msg.state == playing &&
        (msg.set_play != none || (msg.game_phase == shootout && msg.kicking_team != no_team));
    const char *restart = restarts[msg.set_play];
    if (msg.game_phase == timeout) restart = "TIMEOUT";
    else if (msg.game_phase == shootout && msg.set_play == none) restart = "PENALTYSHOOT";
    else if (msg.game_phase == extra_time && msg.set_play == none) restart = "OVERTIME";

    // An awarded restart in READY/SET still uses the primary state's tree.
    // After release, our team attacks and the other team keeps its defensive tree
    // until the GameController clears the set play.
    const bool defend_restart = active_restart && !our_restart;
    const bool opponent_kickoff = msg.kicking_team != no_team && !our_restart &&
        msg.set_play == none && msg.game_phase != shootout &&
        (msg.state == ready || msg.state == set ||
         (msg.state == playing && msg.secondary_time > 0));
    const bool penalty_in_play = active_restart &&
        (msg.set_play == penalty_kick || msg.game_phase == shootout);
    return {
        states[msg.state], restart,
        msg.game_phase == timeout ? "TIMEOUT" :
            active_restart && (stopped || defend_restart) ? "FREE_KICK" : "NONE",
        stopped ? "STOP" : defend_restart ? "GET_READY" : "PLAY",
        our_restart, stopped,
        active_restart && (msg.set_play == direct || msg.set_play == penalty_kick ||
                           msg.set_play == goal_kick || msg.set_play == corner ||
                           msg.game_phase == shootout),
        defend_restart || opponent_kickoff, penalty_in_play
    };
}

bool is_penalized(const Message &msg, const game_controller_interface::msg::TeamInfo &team,
                  int player_number) {
    return player_number < 1 || player_number > msg.players_per_team ||
           team.players[player_number - 1].penalty != unpenalized;
}

StatusPacket encode_status(uint8_t team, uint8_t player, bool fallen,
                           const std::array<double, 3> &pose, double ball_age,
                           const std::array<double, 2> &ball) {
    StatusPacket bytes{'R', 'G', 'r', 't', 4, player, team, static_cast<uint8_t>(fallen)};
    write_float(bytes.data() + 8, pose[0] * 1000);
    write_float(bytes.data() + 12, pose[1] * 1000);
    write_float(bytes.data() + 16, pose[2]);
    write_float(bytes.data() + 20, std::isfinite(ball_age) && ball_age >= 0 ? ball_age : -1);
    write_float(bytes.data() + 24, ball[0] * 1000);
    write_float(bytes.data() + 28, ball[1] * 1000);
    return bytes;
}

Receiver::Receiver(int port) {
    if (port < 1 || port > 65535)
        throw std::invalid_argument("game_control_port must be in 1..65535");
    socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (socket_ < 0)
        throw std::system_error(errno, std::generic_category(), "open GameController socket");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(port));
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(socket_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
        const int error = errno;
        close(socket_);
        throw std::system_error(error, std::generic_category(), "bind GameController UDP port");
    }
}

Receiver::~Receiver() { close(socket_); }

std::optional<Message> Receiver::receive_latest(int team_id) {
    std::array<uint8_t, packet_size> bytes{};
    std::optional<Message> latest;
    for (int i = 0; i < 32; ++i) {
        const auto length = recv(socket_, bytes.data(), bytes.size(), MSG_TRUNC);
        if (length < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            throw std::system_error(errno, std::generic_category(), "receive GameController packet");
        }
        auto msg = decode(bytes.data(), static_cast<std::size_t>(length));
        if (msg && (msg->teams[0].team_number == team_id || msg->teams[1].team_number == team_id))
            latest = std::move(msg);
    }
    return latest;
}
}
