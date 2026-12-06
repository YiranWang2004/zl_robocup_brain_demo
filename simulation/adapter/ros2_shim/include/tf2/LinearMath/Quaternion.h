#pragma once
// Minimal tf2::Quaternion stub (no ROS2). Only setRPY + component access,
// which is all brain/visualization uses.
#include <cmath>

namespace tf2 {

class Quaternion {
public:
    Quaternion() = default;
    Quaternion(double x, double y, double z, double w) : x_(x), y_(y), z_(z), w_(w) {}

    void setRPY(double roll, double pitch, double yaw) {
        const double cy = std::cos(yaw * 0.5);
        const double sy = std::sin(yaw * 0.5);
        const double cp = std::cos(pitch * 0.5);
        const double sp = std::sin(pitch * 0.5);
        const double cr = std::cos(roll * 0.5);
        const double sr = std::sin(roll * 0.5);
        w_ = cr * cp * cy + sr * sp * sy;
        x_ = sr * cp * cy - cr * sp * sy;
        y_ = cr * sp * cy + sr * cp * sy;
        z_ = cr * cp * sy - sr * sp * cy;
    }

    double x() const { return x_; }
    double y() const { return y_; }
    double z() const { return z_; }
    double w() const { return w_; }
    double getX() const { return x_; }
    double getY() const { return y_; }
    double getZ() const { return z_; }
    double getW() const { return w_; }

private:
    double x_ = 0.0, y_ = 0.0, z_ = 0.0, w_ = 1.0;
};

}  // namespace tf2
