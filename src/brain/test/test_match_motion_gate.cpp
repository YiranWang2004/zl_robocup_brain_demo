#include "match_motion_gate.h"
#include <cassert>
#include <string_view>
using namespace match_motion;
int main() {
    assert(managed("/repo/behavior_trees/game.xml", false));
    assert(managed("game.xml", false));
    assert(!managed("/repo/test_game.xml", false));
    assert(!managed("/repo/test_walk.xml", false));
    assert(!managed("game.xml", true));
    for (auto state : {"", "INITIAL", "READY", "SET", "PLAY", "END", "UNKNOWN"}) {
        const auto exempt = evaluate(false, state, "NONE", "", true);
        assert(exempt.move && exempt.kick && exempt.recover);
        const auto penalized = evaluate(true, state, "NONE", "", true);
        assert(!penalized.move && !penalized.kick && !penalized.recover);
        const auto timeout = evaluate(true, state, "TIMEOUT", "", false);
        assert(!timeout.move && !timeout.kick && !timeout.recover);
    }
    const auto ready = evaluate(true, "READY", "NONE", "", false);
    assert(ready.move && !ready.kick && ready.recover);
    const auto set = evaluate(true, "SET", "NONE", "", false);
    assert(!set.move && !set.kick && set.recover);
    const auto play = evaluate(true, "PLAY", "NONE", "", false);
    assert(play.move && play.kick && play.recover);
    for (auto state : {"", "INITIAL", "END", "UNKNOWN"}) {
        const auto p = evaluate(true, state, "NONE", "", false);
        assert(!p.move && !p.kick && !p.recover);
    }
    const auto reposition = evaluate(true, "PLAY", "FREE_KICK", "GET_READY", false);
    assert(reposition.move && !reposition.kick && reposition.recover);
    const auto stop = evaluate(true, "PLAY", "FREE_KICK", "STOP", false);
    assert(!stop.move && !stop.kick && !stop.recover);
    const auto freeSet = evaluate(true, "PLAY", "FREE_KICK", "SET", false);
    assert(!freeSet.move && !freeSet.kick && freeSet.recover);
    for (auto sub : {"", "STOP", "GET_READY", "SET", "UNKNOWN"}) {
        assert(!evaluate(true, "PLAY", "FREE_KICK", sub, false).kick);
        assert(!evaluate(true, "END", "FREE_KICK", sub, false).move);
    }
    assert(!evaluate(true, "PLAY", "UNKNOWN", "GET_READY", false).move);
}
