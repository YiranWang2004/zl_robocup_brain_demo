#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "vision_interface/msg/segmentation_line.hpp"
#include "vision_interface/msg/segmentation_point.hpp"

namespace vision_interface {
namespace msg {

struct SegmentationResult {
    std_msgs::msg::Header header;
    std::vector<vision_interface::msg::SegmentationLine> lines;
    std::vector<vision_interface::msg::SegmentationPoint> points;
    using SharedPtr = std::shared_ptr<SegmentationResult>;
    using ConstSharedPtr = std::shared_ptr<const SegmentationResult>;
};

}  // namespace msg
}  // namespace vision_interface
