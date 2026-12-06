#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/transform.hpp"

namespace geometry_msgs {
namespace msg {

struct TransformStamped {
    std_msgs::msg::Header header;
    std::string child_frame_id;
    geometry_msgs::msg::Transform transform;
    using SharedPtr = std::shared_ptr<TransformStamped>;
    using ConstSharedPtr = std::shared_ptr<const TransformStamped>;
};

}  // namespace msg
}  // namespace geometry_msgs
