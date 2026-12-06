#pragma once
#include <cmath>

// 清球责任与出球通道使用同一判断；这里不替代裁判、感知和碰撞保护。
namespace ball_ownership {
inline bool validRange(double range) { return std::isfinite(range) && range >= 0.; }
inline bool strikerPriority(double strikerRange, double keeperRange) {
    return validRange(strikerRange) && strikerRange < 1.2 &&
        (!validRange(keeperRange) || !(keeperRange < strikerRange - .3));
}
template<class Field> bool keeperReachable(const Field& field, double ballX, double range,
                                          double innerRange=3., double outerRange=2.6) {
    if (!std::isfinite(ballX) || !validRange(range)) return false;
    return (ballX < -field.length / 2. + field.penaltyAreaLength && range <= innerRange) ||
        (ballX < -field.length / 2. + field.penaltyAreaLength + 1. && range <= outerRange);
}
// 只有收到新鲜、可达的门将信息时才让出后场球；无人接管时主攻继续追球或调整。
inline bool yieldToKeeper(bool reachableKeeper, double strikerRange, double keeperRange) {
    return reachableKeeper && !strikerPriority(strikerRange, keeperRange);
}
} // namespace ball_ownership
