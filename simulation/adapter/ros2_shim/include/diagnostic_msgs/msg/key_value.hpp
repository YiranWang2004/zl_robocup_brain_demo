#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace diagnostic_msgs {
namespace msg {

struct KeyValue {
    std::string key;
    std::string value;
    using SharedPtr = std::shared_ptr<KeyValue>;
    using ConstSharedPtr = std::shared_ptr<const KeyValue>;
};

}  // namespace msg
}  // namespace diagnostic_msgs
