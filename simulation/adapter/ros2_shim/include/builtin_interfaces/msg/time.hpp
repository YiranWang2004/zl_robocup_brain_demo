#pragma once
#include <cstdint>
#include <memory>

namespace builtin_interfaces {
namespace msg {

struct Time {
    int32_t sec = 0;
    uint32_t nanosec = 0;
    using SharedPtr = std::shared_ptr<Time>;
    using ConstSharedPtr = std::shared_ptr<const Time>;
};

}  // namespace msg
}  // namespace builtin_interfaces
