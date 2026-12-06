#include "sim/game_controller.h"
#include "sim/sexpr.h"
#include "gc_protocol.h"

#include <cassert>

int main() {
    auto game = sim::parse_perceptions(sim::parse_sexpr(
        "(GS (gp second_extra_half)(s playing)(stop)(sp throw_in)(kt Red)(rt -1)(st -2)"
        "(TI (n Blue)(gk 1)(s 2)(ps 1 291)(mb 4660)(RI (id 1))(RI (id 2)(p sent_off 13)(c 2))(RI (id 3)))"
        "(TI (n Red)(gk 1)(s 3)(mb 50)(RI (id 1))(RI (id 2))(RI (id 3))))"));
    auto gs = sim::game_control_message(game, "Blue", 29, 3, true);
    assert(gs && gs->version == 20 && gs->game_phase == 2);
    assert(gs->stopped && gs->set_play == 4 && gs->kick_off_team == gs->teams[1].team_number);
    assert(gs->signed_secs_remaining == -1 && gs->signed_secondary_time == -2);
    assert(gs->secs_remaining == 0 && gs->secondary_time == 0);
    assert(gs->teams[0].single_shots == 291 && gs->teams[0].message_budget == 4660);
    assert(gs->teams[0].players.size() == HL_MAX_NUM_PLAYERS);
    assert(gs->teams[0].players[0].goal_keeper);
    assert(gs->teams[0].players[1].red_card_count == 1);
    assert(gs->teams[0].players[1].yellow_card_count == 2);
    assert(gs->teams[0].players[1].penalty == PENALTY_SUBSTITUTE);
    assert(gs->teams[0].players[3].penalty == PENALTY_SUBSTITUTE);
    assert(gs->source_ip.empty());
    assert(!sim::game_control_message(game, "Unknown", 29, 3, true));
}
