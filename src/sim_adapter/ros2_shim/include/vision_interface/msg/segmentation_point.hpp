#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vision_interface {
namespace msg {

struct SegmentationPoint {
    std::string label;
    double x = 0;
    double y = 0;
    double u = 0;
    double v = 0;
    using SharedPtr = std::shared_ptr<SegmentationPoint>;
    using ConstSharedPtr = std::shared_ptr<const SegmentationPoint>;
};

}  // namespace msg
}  // namespace vision_interface
