#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "vision_interface/msg/detected_object.hpp"

namespace vision_interface {
namespace msg {

struct Detections {
    std_msgs::msg::Header header;
    std::vector<vision_interface::msg::DetectedObject> detected_objects;
    std::vector<float> radar_x;
    std::vector<float> radar_y;
    std::vector<float> corner_pos;
    using SharedPtr = std::shared_ptr<Detections>;
    using ConstSharedPtr = std::shared_ptr<const Detections>;
};

}  // namespace msg
}  // namespace vision_interface
