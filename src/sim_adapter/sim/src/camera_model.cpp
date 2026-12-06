#include "sim/camera_model.h"

#include <libxml/parser.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace sim {
namespace {
using XmlDoc = std::unique_ptr<xmlDoc, decltype(&xmlFreeDoc)>;

std::string property(xmlNode *node, const char *key)
{
    const std::unique_ptr<xmlChar, decltype(xmlFree)> value(
        xmlGetProp(node, reinterpret_cast<const xmlChar *>(key)), xmlFree);
    return value ? reinterpret_cast<const char *>(value.get()) : "";
}

xmlNode *child(xmlNode *parent, const char *tag, const char *name = nullptr)
{
    for (auto *node = parent->children; node; node = node->next)
        if (xmlStrEqual(node->name, reinterpret_cast<const xmlChar *>(tag)) &&
            (!name || property(node, "name") == name)) return node;
    throw std::runtime_error(std::string("Z01 camera XML is missing ") + (name ? name : tag));
}

template <size_t N> std::array<double, N> numbers(xmlNode *node, const char *key)
{
    std::array<double, N> values{};
    std::istringstream input(property(node, key));
    for (auto &v : values)
        if (!(input >> v) || !std::isfinite(v))
            throw std::runtime_error(std::string("Invalid camera XML attribute: ") + key);
    std::string extra;
    if (input >> extra) throw std::runtime_error(std::string("Extra values for camera XML attribute: ") + key);
    return values;
}

Eigen::Vector3d vector(xmlNode *node, const char *key)
{
    const auto value = numbers<3>(node, key);
    return Eigen::Vector3d(value[0], value[1], value[2]);
}

Eigen::Vector3d axis(xmlNode *node)
{
    const auto value = vector(node, "axis");
    if (value.norm() < 1e-9) throw std::runtime_error("Zero camera head joint axis");
    return value.normalized();
}

std::pair<double, double> limits(xmlNode *node)
{
    const auto range = numbers<2>(node, "range");
    if (range[0] >= range[1]) throw std::runtime_error("Invalid camera head joint range");
    return {range[0], range[1]};
}
}

Eigen::Vector2d CameraIntrinsics::project(const Eigen::Vector3d &optical) const
{
    return {cx + fx * optical.x() / optical.z(), cy + fy * optical.y() / optical.z()};
}

CameraModel::CameraModel(const std::string &path)
{
    XmlDoc document(xmlReadFile(path.c_str(), nullptr, XML_PARSE_NONET), xmlFreeDoc);
    if (!document) throw std::runtime_error("Cannot open Z01 camera model: " + path);
    auto *mujoco = xmlDocGetRootElement(document.get());
    if (!mujoco || property(child(mujoco, "compiler"), "angle") != "radian")
        throw std::runtime_error("Z01 camera model requires joint angles in radians");
    auto *torso = child(child(mujoco, "worldbody"), "body", "torso");
    auto *head_yaw = child(torso, "body", "head_yaw_link");
    auto *head_pitch = child(head_yaw, "body", "head_pitch_link");
    auto *yaw = child(head_yaw, "joint", "head_yaw");
    auto *pitch = child(head_pitch, "joint", "head_pitch");
    auto *mount = child(head_pitch, "frame", "camera_mount");
    auto *camera = child(mount, "camera", "rgbd");
    yaw_offset_ = vector(head_yaw, "pos");
    pitch_offset_ = vector(head_pitch, "pos");
    camera_offset_ = vector(mount, "pos");
    yaw_axis_ = axis(yaw);
    pitch_axis_ = axis(pitch);
    yaw_limits_ = limits(yaw);
    pitch_limits_ = limits(pitch);

    const auto euler = vector(mount, "euler");
    const auto xy = numbers<6>(camera, "xyaxes");
    const Eigen::Vector3d right(xy[0], xy[1], xy[2]), up(xy[3], xy[4], xy[5]);
    if (right.norm() < 1e-9 || right.cross(up).norm() < 1e-9)
        throw std::runtime_error("Invalid camera xyaxes");
    const auto x = right.normalized();
    const auto z = x.cross(up).normalized();
    Eigen::Matrix3d optical_to_mount;
    optical_to_mount.col(0) = x;
    optical_to_mount.col(1) = -z.cross(x);
    optical_to_mount.col(2) = -z;
    const Eigen::Quaterniond mount_rotation =
        Eigen::AngleAxisd(euler.x(), Eigen::Vector3d::UnitX()) *
        Eigen::AngleAxisd(euler.y(), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(euler.z(), Eigen::Vector3d::UnitZ());
    optical_to_pitch_ = mount_rotation.toRotationMatrix() * optical_to_mount;

    const auto res = numbers<2>(camera, "resolution");
    const auto focal = numbers<2>(camera, "focalpixel");
    const auto principal = numbers<2>(camera, "principalpixel");
    if (std::floor(res[0]) != res[0] || std::floor(res[1]) != res[1] ||
        std::min(res[0], res[1]) < 2 || std::max(res[0], res[1]) > 65535 ||
        std::min(focal[0], focal[1]) <= 0)
        throw std::runtime_error("Invalid Z01 camera calibration");
    intrinsics = {static_cast<int>(res[0]), static_cast<int>(res[1]), focal[0], focal[1],
                  (res[0] - 1) / 2 - principal[0], (res[1] - 1) / 2 - principal[1]};
}

Eigen::Isometry3d CameraModel::optical_to_base(double yaw, double pitch,
                                               const Eigen::Matrix3d &base_tilt) const
{
    const Eigen::Matrix3d yaw_rotation = Eigen::AngleAxisd(
        std::clamp(yaw, yaw_limits_.first, yaw_limits_.second), yaw_axis_).toRotationMatrix();
    const Eigen::Matrix3d head_rotation = yaw_rotation * Eigen::AngleAxisd(
        std::clamp(pitch, pitch_limits_.first, pitch_limits_.second), pitch_axis_).toRotationMatrix();
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = base_tilt * (yaw_offset_ + yaw_rotation * pitch_offset_ + head_rotation * camera_offset_);
    transform.linear() = base_tilt * head_rotation * optical_to_pitch_;
    return transform;
}

double CameraModel::optical_pitch(double joint_pitch) const
{
    const auto direction = optical_to_base(0, joint_pitch, Eigen::Matrix3d::Identity()).linear().col(2).eval();
    return std::atan2(-direction.z(), std::hypot(direction.x(), direction.y()));
}

} // namespace sim
