// 以输入/输出几何不变量验收，独立于 ROS 与实机，不发运动命令。
#include "motion_safety.h"
#include <cassert>
#include <limits>
#include <random>

using namespace motion_safety;
static bool close(double a, double b) { return std::fabs(a - b) < 1e-9; }
int main()
{
    const auto turned = fieldVectorToBody({1, 0}, std::acos(-1.0) / 2);
    assert(close(turned.x, 0) && close(turned.y, -1));
    // 相同相对向量、任意整体场地平移都应得到相同退让方向。
    const auto shifted = fieldVectorToBody({(13.0 - 12.0), (-7.0 + 7.0)}, 0.4);
    const auto original = fieldVectorToBody({1.0, 0.0}, 0.4);
    assert(close(shifted.x, original.x) && close(shifted.y, original.y));
    assert(recent(0, 800) && recent(800, 800));
    assert(!recent(-1, 800) && !recent(801, 800));
    assert(!recent(std::numeric_limits<double>::quiet_NaN(), 800));
    const double allowed = approachSpeed(0.8, 2.5, 0.25);
    assert(close(allowed * 0.25 + allowed * allowed / 5.0, 0.8));
    std::vector<Limit> limits;
    addObstacle(limits, {2.0, 0}, 0.85, 2.5, 0.25, 0.5);
    const double peerSpeed = constrain({2.2, 0}, limits).x;
    assert(2 * (peerSpeed * 0.25 + peerSpeed * peerSpeed / 5.0) <= 2.0 - 0.85 + 1e-9);
    limits.clear();
    addObstacle(limits, {0.5, 0}, 0.85, 2.5, 0.25);
    auto v = constrain({2.2, 0.4}, limits);
    assert(close(v.x, 0) && close(v.y, 0.4));
    v = constrain({-0.2, 0.1}, limits);
    assert(close(v.x, -0.2) && close(v.y, 0.1));
    v = constrain({}, limits);
    assert(close(v.x, 0) && close(v.y, 0));
    limits.clear();
    addObstacle(limits, {0, 0}, 0.85, 2.5, 0.25);
    v = constrain({2, 1}, limits);
    assert(close(v.x, 0) && close(v.y, 0));
    // 多障碍、原速度、角度随机覆盖：最终每一条接近速度限制都必须满足，速度模不可增加。
    std::mt19937 generator(20261123);
    std::uniform_real_distribution<double> value(-3.0, 3.0);
    for (int sample = 0; sample < 4000; ++sample) {
        limits.clear();
        for (int i = 0; i < 8; ++i)
            addObstacle(limits, {value(generator), value(generator)}, 0.85, 2.5, 0.25);
        const Vec2 requested{value(generator), value(generator)};
        v = respectAxisCaps(constrain(requested, limits), 2.2, 0.2, 0.6);
        assert(std::hypot(v.x, v.y) <= std::hypot(requested.x, requested.y) + 1e-9);
        assert(v.x <= 2.2 + 1e-9 && v.x >= -0.2 - 1e-9 && std::fabs(v.y) <= 0.6 + 1e-9);
        for (const auto &limit : limits)
            assert(dot(v, limit.toward) <= limit.closing_speed + 1e-9);
    }
}
