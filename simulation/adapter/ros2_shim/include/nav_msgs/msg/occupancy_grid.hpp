#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "nav_msgs/msg/map_meta_data.hpp"

namespace nav_msgs {
namespace msg {

struct OccupancyGrid {
    std_msgs::msg::Header header;
    nav_msgs::msg::MapMetaData info;
    std::vector<int8_t> data;
    using SharedPtr = std::shared_ptr<OccupancyGrid>;
    using ConstSharedPtr = std::shared_ptr<const OccupancyGrid>;
};

}  // namespace msg
}  // namespace nav_msgs
