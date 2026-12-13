#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace geometry_msgs {
namespace msg {

struct Point32 {
    float x = 0;
    float y = 0;
    float z = 0;
    using SharedPtr = std::shared_ptr<Point32>;
    using ConstSharedPtr = std::shared_ptr<const Point32>;
};

}  // namespace msg
}  // namespace geometry_msgs
