#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

namespace geometry_msgs {
namespace msg {

struct Transform {
    geometry_msgs::msg::Vector3 translation;
    geometry_msgs::msg::Quaternion rotation;
    using SharedPtr = std::shared_ptr<Transform>;
    using ConstSharedPtr = std::shared_ptr<const Transform>;
};

}  // namespace msg
}  // namespace geometry_msgs
