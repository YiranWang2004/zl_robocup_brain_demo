#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace image_transport {
using Subscriber = rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr;

class TransportHints {
  public:
    TransportHints(rclcpp::Node *, const std::string &) {}
};

class ImageTransport {
  public:
    explicit ImageTransport(const std::shared_ptr<rclcpp::Node> &node) : node_(node) {}

    template <class Object>
    Subscriber subscribe(const std::string &topic, size_t depth,
                         void (Object::*callback)(const sensor_msgs::msg::Image::ConstSharedPtr &),
                         Object *object, const TransportHints *,
                         const rclcpp::SubscriptionOptions &options) {
        return node_.lock()->create_subscription<sensor_msgs::msg::Image>(
            topic, rclcpp::QoS(depth), [object, callback](const sensor_msgs::msg::Image::ConstSharedPtr &message) {
                (object->*callback)(message);
            }, options);
    }

  private:
    std::weak_ptr<rclcpp::Node> node_;
};
} // namespace image_transport
