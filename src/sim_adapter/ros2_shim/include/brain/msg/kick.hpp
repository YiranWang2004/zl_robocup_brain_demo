#pragma once

#include <memory>

#include "std_msgs/msg/header.hpp"

namespace brain {
namespace msg {

struct Kick {
    std_msgs::msg::Header header;
    double x = 0.0;
    double y = 0.0;
    double dir = 0.0;
    double goal_x = 0.0;
    double goal_y = 0.0;
    double robot_theta_to_field = 0.0;
    double power = 0.0;

    using SharedPtr = std::shared_ptr<Kick>;
    using ConstSharedPtr = std::shared_ptr<const Kick>;
};

}  // namespace msg
}  // namespace brain
