#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/multi_array_layout.hpp"

namespace std_msgs {
namespace msg {

struct Float64MultiArray {
    std_msgs::msg::MultiArrayLayout layout;
    std::vector<double> data;
    using SharedPtr = std::shared_ptr<Float64MultiArray>;
    using ConstSharedPtr = std::shared_ptr<const Float64MultiArray>;
};

}  // namespace msg
}  // namespace std_msgs
