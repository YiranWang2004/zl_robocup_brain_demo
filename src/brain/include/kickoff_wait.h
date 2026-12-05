#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// 防守开球等待：只用连续里程计中的新鲜球位判断移动，不让本机转身/定位校正冒充球移动。
// 未实现哨声识别时，PLAY 后仍保守等待至多10秒；两帧明显移动可提前释放。
struct KickoffWait {
    bool waiting = false;
    bool anchored = false;
    double x = 0., y = 0., start = 0., threshold = .3;
    int movedFrames = 0;
    int64_t lastStamp = 0;

    void prepare(double now, bool valid, double px, double py, double range, int64_t stamp) {
        waiting = true;
        start = now;
        movedFrames = 0;
        if (valid && std::isfinite(px) && std::isfinite(py) && std::isfinite(range)) {
            anchored = true;
            x = px; y = py;
            threshold = std::max(.3, range * .15);
            lastStamp = stamp;
        } else {
            // 准备期没有有效观测，不能继承上次死球的球位作为新回合证据。
            anchored = false;
            lastStamp = 0;
            threshold = .3;
        }
    }
    bool update(double now, bool valid, double px, double py, int64_t stamp) {
        if (!waiting) return false;
        if (now < start) { start = now; anchored = false; movedFrames = 0; lastStamp = 0; }
        if (now - start >= 10.) { clear(); return false; }
        if (!valid || !std::isfinite(px) || !std::isfinite(py)) { movedFrames = 0; return true; }
        if (stamp <= lastStamp) return true;
        lastStamp = stamp;
        if (!anchored) { anchored = true; x = px; y = py; movedFrames = 0; return true; }
        movedFrames = std::hypot(px-x, py-y) > threshold ? movedFrames+1 : 0;
        if (movedFrames >= 2) { clear(); return false; }
        return true;
    }
    void clear() { waiting = false; anchored = false; movedFrames = 0; lastStamp = 0; threshold = .3; }
};
