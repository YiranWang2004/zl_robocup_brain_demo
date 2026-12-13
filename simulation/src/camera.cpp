#include "camera.h"

namespace rcss {
geometry_msgs::msg::Pose opticalPose(const Body& b) {
    using namespace Eigen;
    const auto torso = b.orientation.toRotationMatrix();
    const double yaw = std::atan2(torso(1,0),torso(0,0));
    const Matrix3d tilt = AngleAxisd(-yaw, Vector3d::UnitZ()) * torso;
    // Z01/robot.xml head_yaw_link, head_pitch_link and camera_mount in metres.
    static_assert(names[0]=="head_yaw" && names[1]=="head_pitch");
    const Matrix3d neck = tilt * AngleAxisd(b.joints[0].q, Vector3d::UnitZ());
    const Matrix3d head = neck * AngleAxisd(b.joints[1].q, Vector3d::UnitY());
    const Vector3d offset = tilt * Vector3d(.0005,0,.325) + neck * Vector3d(0,0,.054)
                          + head * Vector3d(.065162,0,.0934945);
    // Optical x right, y down, z forward. Native pose estimators add the
    // configured base height themselves, so no world-frame translation here.
    Matrix3d optical;
    optical << 0, 0, 1,
              -1, 0, 0,
               0,-1, 0;
    const Quaterniond q(head * AngleAxisd(.628319, Vector3d::UnitY()) * optical);
    geometry_msgs::msg::Pose pose;
    pose.position.x=offset.x(); pose.position.y=offset.y(); pose.position.z=offset.z();
    pose.orientation.w=q.w(); pose.orientation.x=q.x(); pose.orientation.y=q.y(); pose.orientation.z=q.z();
    return pose;
}
void ExposureHistory::push(const Body& b) {
    // No valid camera connection can be silent for two simulation seconds.
    while (!samples.empty() && b.time-samples.front().time > 2.01) samples.pop_front();
    samples.push_back(b);
}

const Body* ExposureHistory::at(double capture) const {
    // Simulation.generate_perceptions truncates now to 0.01 s, while the
    // binary camera header carries the original double, even for delayed RGB-D.
    for (auto it=samples.rbegin(); it!=samples.rend(); ++it) {
        if (it->time>capture+1e-6) continue;
        return capture-it->time<=.010001 ? &*it : nullptr;
    }
    return nullptr;
}
} // namespace rcss
