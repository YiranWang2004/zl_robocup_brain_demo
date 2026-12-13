#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace std_msgs {
namespace msg {

struct MultiArrayDimension {
    std::string label;
    uint32_t size = 0;
    uint32_t stride = 0;
    using SharedPtr = std::shared_ptr<MultiArrayDimension>;
    using ConstSharedPtr = std::shared_ptr<const MultiArrayDimension>;
};

}  // namespace msg
}  // namespace std_msgs
