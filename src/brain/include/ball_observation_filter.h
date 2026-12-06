#pragma once
#include <algorithm>
#include <cmath>

// 只过滤连续里程计系中的视觉球观测。场地重定位不能伪装成球的运动。
// 小幅噪声轻度平滑；真实快速运动直接跟随；孤立大跳点须下一帧证实。
class BallObservationFilter {
public:
    void reset() { initialized_ = pending_ = false; }
    bool observe(double t, double x, double y, double alpha = 0.65) {
        if (!std::isfinite(t) || !std::isfinite(x) || !std::isfinite(y)) return false;
        if (!initialized_ || t - stamp_ > 0.5 || t < stamp_ - 1.0) {
            x_ = x; y_ = y; stamp_ = t; initialized_ = true; pending_ = false;
            return true;
        }
        const double dt = t - stamp_;
        if (dt <= 0.0) return false;
        const double jump = std::hypot(x-x_, y-y_);
        if (jump > 0.5 + 6.0*dt) {
            const bool confirmed = pending_ && t > pending_stamp_ && t-pending_stamp_ < 0.15 &&
                std::hypot(x-pending_x_, y-pending_y_) < 0.30;
            pending_x_ = x; pending_y_ = y; pending_stamp_ = t; pending_ = true;
            if (!confirmed) return false;
            x_ = x; y_ = y;
        } else {
            const double gain = jump > 0.12 ? 1.0 : std::clamp(alpha, 0.5, 1.0);
            x_ += gain*(x-x_); y_ += gain*(y-y_);
        }
        stamp_ = t; pending_ = false;
        return true;
    }
    double x() const { return x_; }
    double y() const { return y_; }
private:
    bool initialized_ = false, pending_ = false;
    double stamp_ = 0, x_ = 0, y_ = 0;
    double pending_stamp_ = 0, pending_x_ = 0, pending_y_ = 0;
};
