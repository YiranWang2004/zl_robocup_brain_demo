#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

// 速度出口的二维几何约束；不依赖 ROS，便于离线验证。约束的是指令而非实际机身运动。
namespace motion_safety
{
struct Vec2 { double x = 0.0, y = 0.0; };
struct Limit { Vec2 toward; double closing_speed = 0.0; };

inline bool finite(const Vec2 &v) { return std::isfinite(v.x) && std::isfinite(v.y); }
inline double dot(const Vec2 &a, const Vec2 &b) { return a.x * b.x + a.y * b.y; }

// 向量只旋转、不减位置：不可用包含平移的 field2robot(Pose2D)。
inline Vec2 fieldVectorToBody(Vec2 v, double yaw)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {c * v.x + s * v.y, -s * v.x + c * v.y};
}

inline bool recent(double age_ms, double max_age_ms)
{
    return std::isfinite(age_ms) && std::isfinite(max_age_ms) &&
           age_ms >= 0.0 && age_ms <= max_age_ms;
}

// d = v·反应时间 + v²/(2a)。无净距或参数无效时不允许继续接近。
inline double approachSpeed(double clearance, double deceleration, double reaction_s)
{
    if (!std::isfinite(clearance) || clearance <= 0.0 ||
        !std::isfinite(deceleration) || deceleration <= 0.0 ||
        !std::isfinite(reaction_s) || reaction_s < 0.0) return 0.0;
    const double at = deceleration * reaction_s;
    return std::sqrt(at * at + 2.0 * deceleration * clearance) - at;
}

inline void addObstacle(std::vector<Limit> &limits, Vec2 relative,
                        double separation, double deceleration, double reaction_s,
                        double clearance_share = 1.0)
{
    if (!finite(relative) || !std::isfinite(separation) || separation < 0.0) return;
    const double d = std::hypot(relative.x, relative.y);
    if (d < 1e-6) {
        // 重合时方向不可信，停止平移，等待上层明确解除重合；禁止凭任意方向逃逸。
        limits.push_back({{1.0, 0.0}, 0.0});
        limits.push_back({{-1.0, 0.0}, 0.0});
        limits.push_back({{0.0, 1.0}, 0.0});
        limits.push_back({{0.0, -1.0}, 0.0});
        return;
    }
    // 队友双方都在运动时各分一半净距，不能让两台各自占用完整制动距离。
    const double share = std::isfinite(clearance_share)
        ? std::clamp(clearance_share, 0.0, 1.0) : 0.0;
    limits.push_back({{relative.x / d, relative.y / d},
                     approachSpeed((d - separation) * share, deceleration, reaction_s)});
}

// 将接近速度压到制动上界，保留远离和切向分量；零指令不会被变成主动逃逸。
// 多障碍迭代投影后再统一缩放复核，避免后一个投影破坏前一个约束。
inline Vec2 constrain(Vec2 velocity, const std::vector<Limit> &limits)
{
    if (!finite(velocity)) return {};
    for (int pass = 0; pass < 4; ++pass) {
        for (const auto &limit : limits) {
            const double excess = dot(velocity, limit.toward) - limit.closing_speed;
            if (excess > 0.0) {
                velocity.x -= excess * limit.toward.x;
                velocity.y -= excess * limit.toward.y;
            }
        }
    }
    double scale = 1.0;
    for (const auto &limit : limits) {
        const double approach = dot(velocity, limit.toward);
        if (approach > limit.closing_speed && approach > 1e-12)
            scale = std::min(scale, limit.closing_speed / approach);
    }
    return {velocity.x * scale, velocity.y * scale};
}

// 统一缩放保留上述半空间约束，逐轴截断反而可能再次生成朝向障碍的分量。
inline Vec2 respectAxisCaps(Vec2 v, double forward, double backward, double lateral)
{
    double scale = 1.0;
    if (v.x > 0.0) scale = std::min(scale, std::max(0.0, forward) / v.x);
    if (v.x < 0.0) scale = std::min(scale, std::max(0.0, backward) / -v.x);
    if (std::fabs(v.y) > 0.0) scale = std::min(scale, std::max(0.0, lateral) / std::fabs(v.y));
    return {v.x * scale, v.y * scale};
}
}  // namespace motion_safety
