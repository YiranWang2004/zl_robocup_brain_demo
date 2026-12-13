#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/region_of_interest.hpp"
#include <array>

namespace sensor_msgs {
namespace msg {

struct CameraInfo {
    std_msgs::msg::Header header;
    uint32_t height = 0;
    uint32_t width = 0;
    std::string distortion_model;
    std::vector<double> d;
    std::array<double, 9> k{};
    std::array<double, 9> r{};
    std::array<double, 12> p{};
    uint32_t binning_x = 0;
    uint32_t binning_y = 0;
    sensor_msgs::msg::RegionOfInterest roi;
    using SharedPtr = std::shared_ptr<CameraInfo>;
    using ConstSharedPtr = std::shared_ptr<const CameraInfo>;
};

}  // namespace msg
}  // namespace sensor_msgs
