#include "game_controller_v20.h"
#include "own_restart.h"
#include "sim/game_controller.h"
#include "sim/sexpr.h"

#include <array>
#include <cassert>
#include <string_view>

namespace {
void checkOwnRestarts()
{
    OwnRestart restart;
    restart.award(gc20::throw_in, true, 2);
    restart.award(gc20::throw_in, false, 2);
    assert(restart.controls(3, 3, true));
    restart.beginAttempt({1., 2.}, {1., 0.}, 0, 0);
    restart.observeAttempt({1.03, 2.}, 40'000'000, 40'000'000);
    assert(!restart.attemptTimedOut(40'000'000));
    restart.release(60'000'000); // GS clears the set play on first contact.
    assert(restart.waitsForAnotherPlayer(2, 3));
    assert(restart.settling(200'000'000));
    assert(!restart.settling(500'000'000));
    assert(!restart.controls(3, 3, true));
    assert(!restart.waitsForAnotherPlayer(2, 2));
    assert(restart.controls(2, 2, true)); // The taker may play again, but without a direct shot.
    assert(!restart.controls(2, 1, false));

    restart.observeOtherTouch(100'000'000, {1., 0.}, false, 1.4);
    restart.observeOtherTouch(150'000'000, {.3, 0.}, true, 1.4);
    assert(restart.waitsForAnotherPlayer(2, 3)); // Merely rolling past another robot.
    restart.observeOtherTouch(200'000'000, {.3, .1}, true, .25);
    restart.observeOtherTouch(250'000'000, {-.9, .1}, true, 1.4);
    assert(restart.waitsForAnotherPlayer(2, 3)); // Our feet were still near the ball.
    restart.observeOtherTouch(950'000'000, {.2, .2}, true, 1.4);
    assert(restart.waitsForAnotherPlayer(2, 3)); // A gap in observations is insufficient.
    restart.observeOtherTouch(1'000'000'000, {1., .4}, true, 1.4);
    assert(!restart.controls(2, 3, true));

    restart.award(gc20::goal_kick, false, 1);
    restart.notePlayerRange(1, .35);
    restart.release(60'000'000); // Contact during approach, before the kick pulse.
    assert(restart.waitsForAnotherPlayer(1, 3));
    assert(!restart.controls(1, 2, false));
    restart.award(gc20::goal_kick, false, 1);
    restart.notePlayerRange(3, .30);
    restart.release(60'000'000);
    assert(restart.waitsForAnotherPlayer(3, 3));
    assert(!restart.waitsForAnotherPlayer(1, 3));
    restart.award(gc20::direct, true, 2);
    assert(!restart.touched() && restart.taker() == 2);
    restart.award(gc20::direct, false, 2);
    restart.beginAttempt({0., 0.}, {1., 0.}, 0, 0);
    restart.observeAttempt({0., .16}, 40'000'000, 40'000'000);
    restart.observeAttempt({.16, 0.}, 80'000'000, 80'000'000);
    restart.observeAttempt({.16, 0.}, 80'000'000, 90'000'000);
    assert(!restart.touched()); // A sideways jump or repeated frame is insufficient.
    assert(!restart.attemptTimedOut(1'060'000'000));
    assert(restart.attemptTimedOut(3'800'000'000));
    restart.observeAttempt({.03, 0.}, 4'210'000'000, 4'210'000'000);
    assert(!restart.hasAttempt() && !restart.touched());
    restart.beginAttempt({0., 0.}, {1., 0.}, 4'300'000'000, 4'300'000'000);
    restart.observeAttempt({.15, 0.}, 4'340'000'000, 4'340'000'000);
    restart.observeAttempt({.18, .01}, 4'380'000'000, 4'380'000'000);
    assert(restart.touched() && !restart.hasAttempt());

    // An indirect restart near goal should go across the field, not into
    // the goal mouth. A kick-in at either touch line stays inside.
    const auto indirect = restartPassTarget({5.0, 1.0}, 7., 4.5, 1.3, true);
    assert(indirect.x() == 5.0 && indirect.y() != 1.0);
    for (double y : {-4.48, 4.48})
        assert(std::abs(restartPassTarget({0., y}, 7., 4.5, 1.3, true).y()) < std::abs(y));
}
}

int main() {
    checkOwnRestarts();
    // Fixture follows the GameController Rust serializer's byte order.
    std::array<uint8_t, 158> packet{
        'R', 'G', 'm', 'e', 20, 173, 3, 2, 1, 2, 3, 4, 0, 39,
        0xff, 0xff, 0xfe, 0xff,
        29, 0, 3, 1, 2, 1, 0x23, 0x01, 0x34, 0x12,
        0, 0, 0, 12, 13, 2, 0, 0, 0
    };
    packet[88] = 39;
    packet[91] = 1;
    packet[92] = 3;
    const auto udp = gc20::decode(packet.data(), packet.size());
    assert(udp && udp->version == 20 && udp->packet_number == 173);
    assert(udp->game_phase == gc20::extra_time && !udp->first_half);
    assert(udp->stopped && udp->set_play == gc20::throw_in && udp->kicking_team == 39);
    assert(udp->secs_remaining == -1 && udp->secondary_time == -2);
    assert(udp->teams[0].single_shots == 0x123 && udp->teams[0].message_budget == 0x1234);
    assert(udp->teams[0].players[1].cautions == 2 && udp->teams[0].players[1].penalty == gc20::sent_off);
    assert(udp->teams[1].score == 3 && udp->teams[1].team_number == 39);

    auto game = sim::parse_perceptions(sim::parse_sexpr(
        "(GS (gp second_extra_half)(s playing)(stop)(sp throw_in)(kt Red)(rt -1)(st -2)"
        "(TI (n Blue)(gk 1)(s 2)(ps 1 291)(mb 4660)(RI (id 1))(RI (id 2)(p sent_off 13)(c 2))(RI (id 3)))"
        "(TI (n Red)(gk 1)(s 3)(mb 50)(RI (id 1))(RI (id 2))(RI (id 3))))"
    ));
    auto gs = sim::game_control_message(game, "Blue", 29, 3, true);
    assert(gs && gc20::valid(*gs) && gs->kicking_team == 0);
    assert(gs->competition_type == udp->competition_type && gs->game_phase == udp->game_phase);
    assert(gs->state == udp->state && gs->set_play == udp->set_play && gs->stopped == udp->stopped);
    assert(gs->secs_remaining == udp->secs_remaining && gs->secondary_time == udp->secondary_time);
    assert(gs->teams[0].message_budget == udp->teams[0].message_budget);
    assert(gs->teams[0].players[1].penalty == udp->teams[0].players[1].penalty);
    assert(gs->teams[0].players[1].cautions == 2 && gs->teams[0].players[3].penalty == gc20::substitute);
    assert(gc20::is_penalized(*gs, gs->teams[0], 2));
    assert(gc20::is_penalized(*gs, gs->teams[0], 4));

    using namespace std::string_view_literals;
    auto stop = gc20::interpret(*gs, 29);
    assert(stop.stopped && !stop.our_restart && stop.substate == "STOP"sv);
    gs->stopped = false;
    auto defend = gc20::interpret(*gs, 29);
    assert(defend.wait_for_ball_free);
    assert(!defend.stopped && defend.substate_type == "FREE_KICK"sv && defend.substate == "GET_READY"sv);
    auto attack = gc20::interpret(*gs, 0);
    assert(attack.our_restart && attack.substate_type == "NONE"sv && attack.substate == "PLAY"sv);
    game.kicking_team.clear();
    const auto drop_ball = sim::game_control_message(game, "Blue", 29, 3, true);
    assert(drop_ball && drop_ball->kicking_team == gc20::no_team);
    assert(!sim::game_control_message(game, "Unknown", 29, 3, true));

    gs->game_phase = gc20::timeout;
    assert(gc20::interpret(*gs, 29).stopped);
    gs->game_phase = gc20::normal;
    gs->state = gc20::ready;
    gs->set_play = gc20::penalty_kick;
    assert(gc20::interpret(*gs, 29).substate_type == "NONE"sv);
    gs->state = gc20::playing;
    gs->kicking_team = 29;
    assert(gc20::interpret(*gs, 29).direct_shot && gc20::interpret(*gs, 29).penalty_in_play);
    gs->set_play = gc20::indirect;
    assert(!gc20::interpret(*gs, 29).direct_shot);

    gs->set_play = gc20::none;
    gs->kicking_team = 0;
    gs->secondary_time = 6;
    assert(gc20::interpret(*gs, 29).wait_for_ball_free);
    gs->secondary_time = 0;
    assert(!gc20::interpret(*gs, 29).wait_for_ball_free);
    gs->secondary_time = 6;
    gs->kicking_team = gc20::no_team;
    assert(!gc20::interpret(*gs, 29).wait_for_ball_free);
    gs->game_phase = gc20::shootout;
    gs->kicking_team = 0;
    assert(gc20::interpret(*gs, 29).penalty_in_play);
    assert(gc20::interpret(*gs, 29).wait_for_ball_free);

    assert(!gc20::decode(packet.data(), packet.size() - 1));
    packet[4] = 12;
    assert(!gc20::decode(packet.data(), packet.size()));
    packet[4] = 20;
    packet[10] = 255;
    assert(!gc20::decode(packet.data(), packet.size()));
    packet[10] = 3;
    packet[2] = 'T';
    assert(!gc20::decode(packet.data(), packet.size()));

    // A 32-byte RGrt v4 packet. Metres become mm only for x/y, angles remain radians.
    const auto status = gc20::encode_status(29, 2, true, {1, -0.5, 0.25}, -1, {0.25, 0});
    const gc20::StatusPacket expected{
        'R', 'G', 'r', 't', 4, 2, 29, 1, 0, 0, 0x7a, 0x44, 0, 0, 0xfa, 0xc3,
        0, 0, 0x80, 0x3e, 0, 0, 0x80, 0xbf, 0, 0, 0x7a, 0x43, 0, 0, 0, 0
    };
    assert(status == expected);
}
