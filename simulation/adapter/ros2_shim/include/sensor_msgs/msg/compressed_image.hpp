#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"

namespace sensor_msgs {
namespace msg {

struct CompressedImage {
    std_msgs::msg::Header header;
    std::string format;
    std::vector<uint8_t> data;
    using SharedPtr = std::shared_ptr<CompressedImage>;
    using ConstSharedPtr = std::shared_ptr<const CompressedImage>;
};

}  // namespace msg
}  // namespace sensor_msgs
