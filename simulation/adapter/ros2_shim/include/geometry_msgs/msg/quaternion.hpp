#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace geometry_msgs {
namespace msg {

struct Quaternion {
    double x = 0;
    double y = 0;
    double z = 0;
    double w = 1;
    using SharedPtr = std::shared_ptr<Quaternion>;
    using ConstSharedPtr = std::shared_ptr<const Quaternion>;
};

}  // namespace msg
}  // namespace geometry_msgs
