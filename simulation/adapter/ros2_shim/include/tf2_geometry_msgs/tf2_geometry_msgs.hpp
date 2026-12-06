#pragma once
// Minimal tf2_geometry_msgs stub: only the tf2::Quaternion -> geometry_msgs
// conversion brain uses.
#include "tf2/LinearMath/Quaternion.h"
#include "geometry_msgs/msg/quaternion.hpp"

namespace tf2 {

inline geometry_msgs::msg::Quaternion toMsg(const tf2::Quaternion& q) {
    geometry_msgs::msg::Quaternion m;
    m.x = q.x();
    m.y = q.y();
    m.z = q.z();
    m.w = q.w();
    return m;
}

}  // namespace tf2
