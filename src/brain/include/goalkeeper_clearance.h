#pragma once
#include <cmath>

// 守门员清球入口：先保护球门，再接近、绕到出球线上，最后交给视觉踢球。
// 这里只决定动作，不改变本体模型，也不将超时当成可以忽略朝向的理由。
namespace goalkeeper_clearance {
enum class Action { Find, Hold, Retreat, Intercept, Chase, Adjust, Prepare, VisualKick };
struct Input {
    bool known=false, fresh=false, threat=false, retreat=false, in_zone=false;
    bool teammate_priority=false, enabled=false, ready=false, source_guard=false;
    bool blocked=false, cooling=false, field_valid=false, target_valid=false;
    bool fresh_window=false, slow_ball=false, preparing=false;
    double range=0.0, ball_yaw=0.0, direction_error=0.0, body_error=0.0;
    double min_range=0.28, max_range=0.50, approach_range=1.0;
    double direction_limit=0.40, body_limit=0.60, ball_limit=0.65;
};
inline bool aligned(const Input& i) {
    return std::isfinite(i.range) && std::isfinite(i.ball_yaw) &&
        std::isfinite(i.direction_error) && std::isfinite(i.body_error) &&
        i.range>i.min_range && i.range<i.max_range &&
        std::fabs(i.ball_yaw)<i.ball_limit && std::fabs(i.direction_error)<i.direction_limit &&
        std::fabs(i.body_error)<i.body_limit;
}
inline bool candidate(const Input& i) {
    return i.known && i.fresh && !i.threat && !i.retreat && i.in_zone &&
        !i.teammate_priority && i.enabled && i.ready && !i.source_guard && !i.blocked &&
        !i.cooling && i.field_valid && i.target_valid && aligned(i);
}
inline Action decide(const Input& i) {
    if (!i.known) return Action::Find;
    if (!i.fresh || !std::isfinite(i.range)) return Action::Hold;
    if (i.threat) return Action::Intercept;
    if (i.retreat) return Action::Retreat;
    if (!i.in_zone || i.teammate_priority || !i.enabled || !i.ready || !i.field_valid)
        return Action::Hold;
    if (i.source_guard || i.blocked || i.cooling || !i.target_valid) return Action::Prepare;
    if (candidate(i) && i.fresh_window && i.slow_ball) return Action::VisualKick;
    if (i.preparing) return Action::Prepare;
    return i.range>i.approach_range ? Action::Chase : Action::Adjust;
}
inline const char* name(Action a) {
    switch(a) {
        case Action::Find:return "find";
        case Action::Hold:return "hold";
        case Action::Retreat:return "retreat";
        case Action::Intercept:return "intercept";
        case Action::Chase:return "clear_chase";
        case Action::Adjust:return "clear_adjust";
        case Action::Prepare:return "kick_prepare";
        case Action::VisualKick:return "auto_visual_kick";
    }
    return "hold";
}
}
