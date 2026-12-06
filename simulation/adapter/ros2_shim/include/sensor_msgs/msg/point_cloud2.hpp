#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace sensor_msgs {
namespace msg {

struct PointCloud2 {
    std_msgs::msg::Header header;
    uint32_t height = 0;
    uint32_t width = 0;
    std::vector<sensor_msgs::msg::PointField> fields;
    bool is_bigendian = false;
    uint32_t point_step = 0;
    uint32_t row_step = 0;
    std::vector<uint8_t> data;
    bool is_dense = false;
    using SharedPtr = std::shared_ptr<PointCloud2>;
    using ConstSharedPtr = std::shared_ptr<const PointCloud2>;
};

}  // namespace msg
}  // namespace sensor_msgs
