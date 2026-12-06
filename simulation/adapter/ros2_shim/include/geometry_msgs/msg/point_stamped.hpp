#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace geometry_msgs {
namespace msg {

struct PointStamped {
    std_msgs::msg::Header header;
    geometry_msgs::msg::Point point;
    using SharedPtr = std::shared_ptr<PointStamped>;
    using ConstSharedPtr = std::shared_ptr<const PointStamped>;
};

}  // namespace msg
}  // namespace geometry_msgs
