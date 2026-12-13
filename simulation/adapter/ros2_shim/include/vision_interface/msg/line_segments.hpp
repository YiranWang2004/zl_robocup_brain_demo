#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"

namespace vision_interface {
namespace msg {

struct LineSegments {
    std_msgs::msg::Header header;
    std::vector<float> coordinates;
    std::vector<float> coordinates_uv;
    using SharedPtr = std::shared_ptr<LineSegments>;
    using ConstSharedPtr = std::shared_ptr<const LineSegments>;
};

}  // namespace msg
}  // namespace vision_interface
