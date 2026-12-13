#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vision_interface {
namespace msg {

struct DetectedObject {
    std::string label;
    std::string color;
    double confidence = 0;
    int64_t xmin = 0;
    int64_t ymin = 0;
    int64_t xmax = 0;
    int64_t ymax = 0;
    std::vector<float> target_uv;
    std::vector<float> received_pos;
    std::vector<float> position;
    std::vector<float> position_projection;
    std::vector<float> position_cam;
    int32_t position_confidence = 0;
    using SharedPtr = std::shared_ptr<DetectedObject>;
    using ConstSharedPtr = std::shared_ptr<const DetectedObject>;
};

}  // namespace msg
}  // namespace vision_interface
