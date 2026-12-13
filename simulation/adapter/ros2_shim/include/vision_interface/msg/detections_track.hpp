#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "vision_interface/msg/detected_object.hpp"

namespace vision_interface {
namespace msg {

struct DetectionsTrack {
    std_msgs::msg::Header header;
    std::string ball_type;
    std::vector<vision_interface::msg::DetectedObject> detected_objects;
    std::vector<float> radar_x;
    std::vector<float> radar_y;
    std::vector<float> corner_pos;
    using SharedPtr = std::shared_ptr<DetectionsTrack>;
    using ConstSharedPtr = std::shared_ptr<const DetectionsTrack>;
};

}  // namespace msg
}  // namespace vision_interface
