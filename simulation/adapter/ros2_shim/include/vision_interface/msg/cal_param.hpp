#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vision_interface {
namespace msg {

struct CalParam {
    float pitch_compensation = 0;
    float yaw_compensation = 0;
    float z_compensation = 0;
    using SharedPtr = std::shared_ptr<CalParam>;
    using ConstSharedPtr = std::shared_ptr<const CalParam>;
};

}  // namespace msg
}  // namespace vision_interface
