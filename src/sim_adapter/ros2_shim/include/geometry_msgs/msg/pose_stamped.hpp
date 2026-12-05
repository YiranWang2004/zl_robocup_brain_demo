#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace geometry_msgs {
namespace msg {

struct PoseStamped {
    std_msgs::msg::Header header;
    geometry_msgs::msg::Pose pose;
    using SharedPtr = std::shared_ptr<PoseStamped>;
    using ConstSharedPtr = std::shared_ptr<const PoseStamped>;
};

}  // namespace msg
}  // namespace geometry_msgs
