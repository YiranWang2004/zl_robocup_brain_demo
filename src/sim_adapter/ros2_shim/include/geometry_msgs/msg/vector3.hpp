#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace geometry_msgs {
namespace msg {

struct Vector3 {
    double x = 0;
    double y = 0;
    double z = 0;
    using SharedPtr = std::shared_ptr<Vector3>;
    using ConstSharedPtr = std::shared_ptr<const Vector3>;
};

}  // namespace msg
}  // namespace geometry_msgs
