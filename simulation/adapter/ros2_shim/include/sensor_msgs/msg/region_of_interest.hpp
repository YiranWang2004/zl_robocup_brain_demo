#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace sensor_msgs {
namespace msg {

struct RegionOfInterest {
    uint32_t x_offset = 0;
    uint32_t y_offset = 0;
    uint32_t height = 0;
    uint32_t width = 0;
    bool do_rectify = false;
    using SharedPtr = std::shared_ptr<RegionOfInterest>;
    using ConstSharedPtr = std::shared_ptr<const RegionOfInterest>;
};

}  // namespace msg
}  // namespace sensor_msgs
