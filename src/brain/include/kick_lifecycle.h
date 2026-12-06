#pragma once
#include <cmath>

namespace kick_lifecycle {
// 使用实际结束时间，不依赖决策节点在 RUNNING 子节点期间是否被 tick。
inline double cooldownRemaining(double now, double finished, double duration = 5.0) {
    if (!std::isfinite(now) || !std::isfinite(finished)) return duration;
    if (finished <= 0.0) return 0.0;
    if (now < finished) return duration; // 校时回退时不能立刻再次交棒
    return std::fmax(0.0, duration - (now - finished));
}
// 减速结束再核对当前球。进入模型后不重复应用这个门，避免短暂丢球中断模型。
inline bool handoffFresh(bool detected, double ageMs, double range, double yaw,
                         double minRange, double maxRange, double maxYaw) {
    return detected && std::isfinite(ageMs) && ageMs >= 0.0 && ageMs <= 250.0 &&
        std::isfinite(range) && range > minRange && range < maxRange &&
        std::isfinite(yaw) && std::fabs(yaw) < maxYaw;
}

// 回合确认必须来自请求之后的新状态。旧队列消息、未来时间和时钟异常不能解除零速。
inline bool freshStatusAfter(double stamp, double received, double requested,
                             double maxAge = 0.5, double futureTolerance = 0.02) {
    return std::isfinite(stamp) && std::isfinite(received) && std::isfinite(requested) &&
        stamp > 0.0 && stamp > requested && received-stamp >= -futureTolerance &&
        received-stamp <= maxAge;
}
inline bool healthyInference(bool modelReady, bool inferenceActive, bool inferenceError,
                             bool recoveryReady, bool rlActive) {
    return modelReady && inferenceActive && !inferenceError && recoveryReady && rlActive;
}
// 给新鲜度/球速估计一个短准备窗，不能让行走踢先把机会球推走。
// 连续候选只等待一次；超时后恢复常规决策，不会反复重启等待。
inline bool prepareWait(bool candidate, bool ready, double now, double& since) {
    if (!candidate || ready || !std::isfinite(now)) { since=-1.0; return false; }
    if (since<0.0 || now<since) since=now;
    return now-since<1.2;
}
struct ReturnGuard {
    bool waiting = false;
    int attempts = 0;
    double last = 0.0;
    double requested_ros_sec = 0.0;
    void begin(double monoNow, double rosNow) {
        waiting = true; attempts = 1; last = monoNow; requested_ros_sec = rosNow;
    }
    void confirm() { waiting = false; }
    bool retry(double now) {
        if (!waiting || attempts >= 3 || now-last < 0.4) return false;
        ++attempts; last = now; return true;
    }
};
enum class Decision { Wait, Returned, ActivationTimeout, HardTimeout };
// 最大时长从真正发送请求起算，不含减速。模型回切只证明控制权归还，不证明击球。
inline Decision decide(bool active, bool seen, bool returned, double elapsed,
                       double activationTimeout, double hardTimeout) {
    if (!active && returned) return Decision::Returned;
    if (!seen && elapsed >= activationTimeout) return Decision::ActivationTimeout;
    if ((!active && !returned) || elapsed >= hardTimeout) return Decision::HardTimeout;
    return Decision::Wait;
}
}
