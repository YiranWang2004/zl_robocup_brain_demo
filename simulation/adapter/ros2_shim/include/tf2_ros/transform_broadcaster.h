#pragma once
// Minimal tf2_ros::TransformBroadcaster stub (no ROS2). TF broadcasting is a
// visualization/debug aid with no consumer in the sim client, so this is a
// no-op that accepts any node-like argument and swallows transforms.
#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace tf2_ros {

class TransformBroadcaster {
public:
    template <typename... Args>
    explicit TransformBroadcaster(Args&&... /*node, qos, ...*/) {}

    void sendTransform(const geometry_msgs::msg::TransformStamped& /*t*/) {}
    void sendTransform(const std::vector<geometry_msgs::msg::TransformStamped>& /*t*/) {}
};

}  // namespace tf2_ros
