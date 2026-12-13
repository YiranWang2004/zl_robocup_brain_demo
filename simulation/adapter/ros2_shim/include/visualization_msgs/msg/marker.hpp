#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "std_msgs/msg/header.hpp"
#include "builtin_interfaces/msg/duration.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

namespace visualization_msgs {
namespace msg {

struct Marker {
    static constexpr int32_t ARROW = 0;
    static constexpr int32_t CUBE = 1;
    static constexpr int32_t SPHERE = 2;
    static constexpr int32_t CYLINDER = 3;
    static constexpr int32_t LINE_STRIP = 4;
    static constexpr int32_t LINE_LIST = 5;
    static constexpr int32_t CUBE_LIST = 6;
    static constexpr int32_t SPHERE_LIST = 7;
    static constexpr int32_t POINTS = 8;
    static constexpr int32_t TEXT_VIEW_FACING = 9;
    static constexpr int32_t MESH_RESOURCE = 10;
    static constexpr int32_t TRIANGLE_LIST = 11;
    static constexpr int32_t ADD = 0;
    static constexpr int32_t MODIFY = 0;
    static constexpr int32_t DELETE = 2;
    static constexpr int32_t DELETEALL = 3;

    std_msgs::msg::Header header;
    std::string ns;
    int32_t id = 0;
    int32_t type = 0;
    int32_t action = 0;
    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::Vector3 scale;
    std_msgs::msg::ColorRGBA color;
    builtin_interfaces::msg::Duration lifetime;
    bool frame_locked = false;
    std::vector<geometry_msgs::msg::Point> points;
    std::vector<std_msgs::msg::ColorRGBA> colors;
    std::string text;
    std::string mesh_resource;
    bool mesh_use_embedded_materials = false;
    using SharedPtr = std::shared_ptr<Marker>;
    using ConstSharedPtr = std::shared_ptr<const Marker>;
};

}  // namespace msg
}  // namespace visualization_msgs
