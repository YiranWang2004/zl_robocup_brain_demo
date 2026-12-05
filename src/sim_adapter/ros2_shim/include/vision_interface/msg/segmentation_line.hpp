#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vision_interface {
namespace msg {

struct SegmentationLine {
    std::string label;
    double x1 = 0;
    double y1 = 0;
    double x2 = 0;
    double y2 = 0;
    double u1 = 0;
    double v1 = 0;
    double u2 = 0;
    double v2 = 0;
    using SharedPtr = std::shared_ptr<SegmentationLine>;
    using ConstSharedPtr = std::shared_ptr<const SegmentationLine>;
};

}  // namespace msg
}  // namespace vision_interface
