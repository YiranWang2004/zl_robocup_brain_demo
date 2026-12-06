#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "geometry_msgs/msg/pose.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace vision_interface {
namespace msg {

struct ImageHeadPosition {
    std_msgs::msg::Header header;
    geometry_msgs::msg::Pose position;
    sensor_msgs::msg::Image image;
    using SharedPtr = std::shared_ptr<ImageHeadPosition>;
    using ConstSharedPtr = std::shared_ptr<const ImageHeadPosition>;
};

}  // namespace msg
}  // namespace vision_interface
