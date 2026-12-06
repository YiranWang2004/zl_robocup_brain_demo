#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace builtin_interfaces {
namespace msg {

struct Duration {
    int32_t sec = 0;
    uint32_t nanosec = 0;
    using SharedPtr = std::shared_ptr<Duration>;
    using ConstSharedPtr = std::shared_ptr<const Duration>;
};

}  // namespace msg
}  // namespace builtin_interfaces
