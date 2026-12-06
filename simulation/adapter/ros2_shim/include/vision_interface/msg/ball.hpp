#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"

namespace vision_interface {
namespace msg {

struct Ball {
    std_msgs::msg::Header header;
    double x = 0;
    double y = 0;
    double confidence = 0;
    using SharedPtr = std::shared_ptr<Ball>;
    using ConstSharedPtr = std::shared_ptr<const Ball>;
};

}  // namespace msg
}  // namespace vision_interface
