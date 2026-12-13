#pragma once
#include <memory>
#include <string>

#include "builtin_interfaces/msg/time.hpp"

namespace std_msgs {
namespace msg {

struct Header {
    builtin_interfaces::msg::Time stamp;
    std::string frame_id;
    using SharedPtr = std::shared_ptr<Header>;
    using ConstSharedPtr = std::shared_ptr<const Header>;
};

}  // namespace msg
}  // namespace std_msgs
