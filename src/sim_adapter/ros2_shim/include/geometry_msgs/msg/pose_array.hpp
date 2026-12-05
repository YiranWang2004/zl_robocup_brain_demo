#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace geometry_msgs {
namespace msg {

struct PoseArray {
    std_msgs::msg::Header header;
    std::vector<geometry_msgs::msg::Pose> poses;
    using SharedPtr = std::shared_ptr<PoseArray>;
    using ConstSharedPtr = std::shared_ptr<const PoseArray>;
};

}  // namespace msg
}  // namespace geometry_msgs
