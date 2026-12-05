#include "ball_estimator.h"
#include <cassert>

int main() {
    BallEstimator estimator;
    GameObject ball{};
    auto sample = [&](double t, double x, bool detected = true, double age = 0.0) {
        ball.timePoint = rclcpp::Time(static_cast<int64_t>(t*1e9), RCL_ROS_TIME);
        ball.posToField.x = x;
        ball.posToField.y = 0;
        estimator.update(ball, detected, age, .35, 6., 3, 500.);
    };
    for (int i=0; i<12; ++i) sample(1.+i/30., 4.-i/30.*2.);
    assert(estimator.state().valid);
    assert(std::abs(estimator.state().vx+2.)<1e-6);
    estimator.update(ball, false, 50., .35, 6., 3, 500.);
    assert(estimator.state().valid); // 短掉帧不能使可信射门速度逐拍失效
    estimator.update(ball, false, 501., .35, 6., 3, 500.);
    assert(!estimator.state().valid);
    for (int i=0; i<8; ++i) sample(3.+i/30., 2.);
    assert(estimator.state().valid && estimator.state().speed<1e-6);
    sample(2., 2.); // 时钟回退清空，不可复活旧速度
    assert(!estimator.state().valid);
    for (int i=0; i<8; ++i) sample(4.+i/30., 2.);
    estimator.update(ball, true, -10., .35, 6., 3, 500.);
    assert(!estimator.state().valid);
    for (int i=0; i<8; ++i) sample(5.+i/30., i/30.*12.);
    assert(!estimator.state().valid); // 不合理速度不能被同一帧重复读取重新标成有效
    estimator.update(ball, true, 1., .35, 6., 3, 500.);
    assert(!estimator.state().valid);
}
