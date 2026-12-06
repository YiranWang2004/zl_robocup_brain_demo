#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace nav_msgs {
namespace msg {

struct MapMetaData {
    builtin_interfaces::msg::Time map_load_time;
    float resolution = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    geometry_msgs::msg::Pose origin;
    using SharedPtr = std::shared_ptr<MapMetaData>;
    using ConstSharedPtr = std::shared_ptr<const MapMetaData>;
};

}  // namespace msg
}  // namespace nav_msgs
