#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace geometry_msgs {
namespace msg {

struct Point {
    double x = 0;
    double y = 0;
    double z = 0;
    using SharedPtr = std::shared_ptr<Point>;
    using ConstSharedPtr = std::shared_ptr<const Point>;
};

}  // namespace msg
}  // namespace geometry_msgs
