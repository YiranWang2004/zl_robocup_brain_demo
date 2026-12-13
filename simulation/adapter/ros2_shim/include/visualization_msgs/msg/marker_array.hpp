#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

namespace visualization_msgs {
namespace msg {

struct MarkerArray {
    std::vector<visualization_msgs::msg::Marker> markers;
    using SharedPtr = std::shared_ptr<MarkerArray>;
    using ConstSharedPtr = std::shared_ptr<const MarkerArray>;
};

}  // namespace msg
}  // namespace visualization_msgs
