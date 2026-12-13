#pragma once
#include "protocol.h"
#include <geometry_msgs/msg/pose.hpp>
#include <deque>

namespace rcss {
geometry_msgs::msg::Pose opticalPose(const Body& body);

class ExposureHistory {
    std::deque<Body> samples;
public:
    void clear() { samples.clear(); }
    void push(const Body& body);
    const Body* at(double capture) const;
};
}
