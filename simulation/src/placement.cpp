#include "placement.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rcss {
Beam Placement::target() const {
    // Uniform interior points of the team's half of each physical sideline.
    const bool odd = player.number % 2;
    const int slots = (player.count + int(odd)) / 2;
    const int rank = (player.number + 1) / 2;
    const double x = -(field == Field::Large ? 11. : 7.) * (slots+1-rank) / (slots+1);
    const double y = (field == Field::Large ? 7.5 : 5.) * (odd ? 1 : -1);
    // beam_agent mirrors x itself and adds pi to the yaw of the right team.
    return {x, left ? y : -y, odd ? -90. : 90.};
}

PlacementUpdate Placement::update(const Frame& f) {
    PlacementUpdate result;
    if (!f.body) return result;
    const auto& body = *f.body;
    const bool initial = f.game.state == 0;
    if (pending && (phase != f.phase || !initial || body.time-sentAt > 2.))
        throw std::runtime_error("placement not confirmed in Initial (check --home-side)");

    bool penalized = !f.penalty.empty() && f.penalty != "none" && f.penalty != "motion_in_set"
                     && f.penalty != "sent_off" && f.penalty != "substitute";
    if (phase != f.phase) {
        const bool first = phase.empty();
        if (!first && f.phase != "penalty_shootout") homeLeft = !homeLeft;
        phase = f.phase;
        left = f.home == homeLeft;
        if (initial && phase != "penalty_shootout") {
            result.beam = target();
            sentAt = body.time;
            pending = true;
        } else result.reset = !first;
    } else if (pending && body.time > sentAt) {
        const auto goal = target();
        const auto forward = body.orientation * Eigen::Vector3d::UnitX();
        const double dyaw = std::atan2(forward.y(),forward.x()) -
                             goal.yawDegrees*M_PI/180. - (left ? 0. : M_PI);
        const double dx = f.position.x() - (left ? goal.x : -goal.x);
        if (std::hypot(dx, f.position.y()-goal.y) < .1 && std::abs(std::remainder(dyaw,2*M_PI)) < .1) {
            pending = false;
            result.reset = true;
        }
    } else if (!pending && (penalized || wasPenalized) && body.time > lastTime && body.time-lastTime < .1) {
        // Repeated physical returns are distinct events. A penalty by itself
        // does not imply a relocation. See integration guide section 8.4.
        const Eigen::Vector3d delta = f.position - previous;
        result.reset = (delta.z() > .15 || delta.head<2>().norm() > .3) &&
            body.orientation.toRotationMatrix()(2,2) > std::cos(.2) &&
            std::all_of(body.joints.begin(),body.joints.end(),[](Joint j){return std::abs(j.q)<.35;});
    }
    wasPenalized = penalized;
    previous = f.position;
    lastTime = body.time;
    result.waiting = pending;
    return result;
}
} // namespace rcss
