#include "kick_lifecycle.h"
#include <cassert>
#include <limits>
using namespace kick_lifecycle;
int main() {
    assert(cooldownRemaining(100.,0.)==0.0);
    assert(cooldownRemaining(100.5,100.)==4.5); // 无需看到活动状态，也能阻止0.5秒重触发
    assert(cooldownRemaining(105.,100.)==0.0);
    assert(cooldownRemaining(99.,100.)==5.0);
    assert(handoffFresh(true,100.,.45,.3,0.,.55,.8));
    assert(!handoffFresh(true,501.,.45,.3,0.,.55,.8)); // 减速期间丢帧
    assert(!handoffFresh(true,100.,.7,.3,0.,.55,.8)); // 球已滚远
    assert(!handoffFresh(true,100.,.45,1.1,0.,.55,.8)); // 球已在身体侧面
    assert(!handoffFresh(false,0.,.45,.3,0.,.55,.8));
    ReturnGuard guard;
    guard.begin(1., 100.); assert(guard.waiting && !guard.retry(1.2));
    assert(guard.requested_ros_sec == 100.);
    assert(guard.retry(1.5)); assert(guard.retry(2.));
    assert(guard.requested_ros_sec == 100.); // 重试不能推迟请求时间而拒绝真正的回复
    assert(!guard.retry(3.) && guard.waiting); // 重发耗尽仍不可解除零速保护

    // 即使收到的队列消息写着 walk，也不能把请求之前的状态当作本次回切确认。
    assert(!freshStatusAfter(99.9, 100.1, guard.requested_ros_sec));
    assert(!freshStatusAfter(100., 100.1, guard.requested_ros_sec));
    assert(freshStatusAfter(100.05, 100.1, guard.requested_ros_sec));
    assert(!freshStatusAfter(100.05, 100.7, guard.requested_ros_sec)); // 消息已过期
    assert(!freshStatusAfter(100.2, 100.1, guard.requested_ros_sec)); // 时钟明显超前
    assert(!freshStatusAfter(0., .1, 0.)); // 不接受没有时间戳的反馈
    assert(!freshStatusAfter(101., 1., 100.)); // ROS 时间回退不能解除等待
    const double nan = std::numeric_limits<double>::quiet_NaN();
    assert(!freshStatusAfter(nan, 100.1, 100.));
    assert(!freshStatusAfter(100.05, nan, 100.));
    assert(!freshStatusAfter(100.05, 100.1, nan));
    // 相同相对时序在真机 epoch 和仿真时间下应有相同结论。
    const double epoch = 1795000000.;
    assert(freshStatusAfter(epoch+100.05, epoch+100.1, epoch+100.));
    assert(!freshStatusAfter(epoch+99.9, epoch+100.1, epoch+100.));
    // 仅模型名正确不足以交还控制：未准备、停推理、错误、恢复和主控切换分别阻挡。
    assert(healthyInference(true, true, false, true, true));
    assert(!healthyInference(false, true, false, true, true));
    assert(!healthyInference(true, false, false, true, true));
    assert(!healthyInference(true, true, true, true, true));
    assert(!healthyInference(true, true, false, false, true));
    assert(!healthyInference(true, true, false, true, false));
    // 慢启动允许等到4秒，但无推理、主控退出和硬超时仍会结束回合。
    assert(decide(true,false,false,2.5,4.,8.) == Decision::Wait);
    assert(decide(true,false,false,4.0,4.,8.) == Decision::ActivationTimeout);
    assert(decide(true,true,false,4.1,4.,8.) == Decision::Wait);
    assert(decide(false,true,true,1.,4.,8.) == Decision::Returned);
    double prepare=-1.;
    assert(prepareWait(true,false,1.,prepare));
    assert(prepareWait(true,false,1.19,prepare));
    assert(!prepareWait(true,true,1.21,prepare));
    assert(prepare==-1.);
    assert(prepareWait(true,false,2.,prepare));
    assert(!prepareWait(true,false,3.3,prepare));
    assert(!prepareWait(true,false,4.,prepare));
    assert(!prepareWait(false,false,4.1,prepare));
    assert(prepareWait(true,false,5.,prepare));
    guard.confirm(); assert(!guard.waiting && !guard.retry(4.));
    assert(decide(true,false,false,.5,1.5,8.) == Decision::Wait);
    assert(decide(true,false,false,1.6,1.5,8.) == Decision::ActivationTimeout);
    assert(decide(true,true,false,3.1,1.5,8.) == Decision::Wait); // 不按原3秒提前退出
    assert(decide(false,true,true,.6,1.5,8.) == Decision::Returned); // 早回切依然不是击球证明
    assert(decide(true,true,false,8.,1.5,8.) == Decision::HardTimeout);
    assert(decide(false,true,false,2.,1.5,8.) == Decision::HardTimeout);
}
