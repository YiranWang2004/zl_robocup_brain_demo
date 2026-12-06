#pragma once

#include <Eigen/Geometry>
#include <string>

namespace sim {

struct CameraIntrinsics {
    int width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    Eigen::Vector2d project(const Eigen::Vector3d &optical) const;
};

class CameraModel {
  public:
    explicit CameraModel(const std::string &xml);
    CameraIntrinsics intrinsics;
    Eigen::Isometry3d optical_to_base(double yaw, double pitch,
                                       const Eigen::Matrix3d &base_tilt) const;
    double optical_pitch(double joint_pitch) const;
    std::pair<double, double> yaw_limits() const { return yaw_limits_; }
    std::pair<double, double> pitch_limits() const { return pitch_limits_; }

  private:
    Eigen::Vector3d yaw_offset_, pitch_offset_, yaw_axis_, pitch_axis_, camera_offset_;
    Eigen::Matrix3d optical_to_pitch_;
    std::pair<double, double> yaw_limits_, pitch_limits_;
};

} // namespace sim
