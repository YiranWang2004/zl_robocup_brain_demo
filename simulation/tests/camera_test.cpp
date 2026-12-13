#include "camera.h"
#include <cassert>
using namespace rcss;
using namespace Eigen;

int main() {
    Body b{};
    b.orientation.setIdentity();
    b.gyro.setZero();
    b.accel.setZero();
    b.time=1.99;
    ExposureHistory samples;
    samples.push(b);
    b.joints[0].q=1.2;
    b.time=2.02;
    samples.push(b);
    assert(samples.at(2.) && samples.at(2.)->joints[0].q==0);
    assert(!samples.at(1.98) && !samples.at(2.04));
    const auto p=opticalPose(*samples.at(2.));
    assert(std::abs(p.position.x-.065662)<1e-9 && std::abs(p.position.z-.4724945)<1e-9);
    auto rot=[](const auto& p) {
        auto q=p.orientation;
        return Quaterniond(q.w,q.x,q.y,q.z).toRotationMatrix();
    };
    assert((rot(p).col(0)+Vector3d::UnitY()).norm()<1e-9);
    assert(std::abs(rot(p)(2,2)+std::sin(.628319))<1e-9);
    b.joints[1].q=-.33;
    b.orientation=AngleAxisd(.18,Vector3d::UnitY())*AngleAxisd(-.08,Vector3d::UnitX());
    const auto tilted=opticalPose(b);
    b.orientation=AngleAxisd(2.4,Vector3d::UnitZ())*b.orientation;
    const auto turned=opticalPose(b);
    assert(rot(turned).isApprox(rot(tilted)));
    assert(std::abs(turned.position.y-tilted.position.y)<1e-9);
    samples.clear();
    assert(!samples.at(2.02));
}
