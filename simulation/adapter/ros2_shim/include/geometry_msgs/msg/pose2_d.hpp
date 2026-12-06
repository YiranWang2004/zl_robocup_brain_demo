#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace geometry_msgs {
namespace msg {

struct Pose2D {
    double x = 0;
    double y = 0;
    double theta = 0;
    using SharedPtr = std::shared_ptr<Pose2D>;
    using ConstSharedPtr = std::shared_ptr<const Pose2D>;
};

}  // namespace msg
}  // namespace geometry_msgs
