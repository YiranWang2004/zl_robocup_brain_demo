#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

namespace geometry_msgs {
namespace msg {

struct Pose {
    geometry_msgs::msg::Point position;
    geometry_msgs::msg::Quaternion orientation;
    using SharedPtr = std::shared_ptr<Pose>;
    using ConstSharedPtr = std::shared_ptr<const Pose>;
};

}  // namespace msg
}  // namespace geometry_msgs
