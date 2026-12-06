#include <cassert>
#include <cmath>
#include <cstdio>

#include "sim/perceptions.h"
#include "sim/sexpr.h"

using namespace sim;

int main() {
    const std::string msg =
        "(time (now 12.34))"
        "(GS (stop)(gp first_half)(s playing)(sp throw_in)(kt Red)(rt 532)(st 45)"
        "(TI (n Red)(gk 1)(s 2)(RI (id 1))(RI (id 2)(p motion_in_stop 17)(c 1)))"
        "(TI (n Blue)(gk 3)(s 1)(ps 2 1)(RI (id 3))))"
        "(GYR (n torso)(rt 0.1 0.2 0.3))"
        "(ACC (n torso)(a 0 0 9.81))"
        "(HJ (n Head_yaw)(ax 5.0)(vx 0.5))"
        "(pos (n torso_pos)(p 1.5 -2.0 0.35))"
        "(quat (n torso_quat)(q 1 0 0 0))"
        "(See (B (pol 2.5 10 -5))(P (team Blue)(id 3)(head (pol 3 4 5)))))";
    Perceptions p = parse_perceptions(parse_sexpr(msg));
    assert(p.has_time && std::fabs(p.time - 12.34) < 1e-6);
    assert(p.has_gs && p.game_phase == "first_half" && p.game_state == "playing");
    assert(p.set_play == "throw_in" && p.kicking_team == "Red" && p.stopped);
    assert(p.remaining_time == 532 && p.secondary_time == 45);
    assert(p.teams[0].name == "Red" && p.teams[0].score == 2);
    assert(p.teams[0].players[1].penalty == "motion_in_stop");
    assert(p.teams[0].players[1].secs_till_unpenalised == 17);
    assert(p.teams[1].goalkeeper == 3 && p.teams[1].penalty_shot == 2);
    assert(p.has_gyro && p.has_acc && p.joint_names.size() == 1);
    assert(p.has_pos && p.has_quat && p.objects.size() == 1 && p.players.size() == 1);

    TeamSide red("Red");
    red.apply(p);
    assert(red.known() && red.isLeft());
    assert(std::fabs(p.torso_pos[0] - 1.5) < 1e-6);

    Perceptions second = parse_perceptions(parse_sexpr(msg));
    second.game_phase = "second_half";
    TeamSide red_second("Red");
    red_second.apply(second);
    assert(!red_second.isLeft());
    assert(std::fabs(second.torso_pos[0] + 1.5) < 1e-6);
    assert(std::fabs(second.torso_pos[1] - 2.0) < 1e-6);

    Perceptions shootout = parse_perceptions(parse_sexpr(msg));
    shootout.game_phase = "penalty_shootout";
    TeamSide red_shootout("Red");
    red_shootout.apply(shootout);
    assert(!red_shootout.isLeft());

    std::printf("OFFICIAL SEXPR/PERCEPTION TEST PASSED\n");
    return 0;
}
