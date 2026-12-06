#include "search_observation.h"
#include <cassert>
#include <cmath>

int main() {
    using namespace search_observation;
    Controller control;
    double theta=0.,head=.8,pitch=.7,velocity=0.;
    control.reset(0.,theta,head,pitch);
    int moves=0,observes=0;
    double minPitch=1.,maxPitch=0.;
    for (int step=1;step<=12000;++step) {
        const double t=step*.01;
        const auto output=control.update(t,theta,head,pitch);
        // 头部目标限速，转身时偏航不动、俯仰连续扫描。
        assert(std::fabs(output.yaw-head)<=.0060001);
        assert(std::fabs(output.pitch-pitch)<=.0045001);
        if (output.move) {
            ++moves;
            assert(std::fabs(output.yaw-head)<1e-9);
            minPitch=std::min(minPitch,output.pitch);maxPitch=std::max(maxPitch,output.pitch);
            assert(output.pitch>=.22-1e-9 && output.pitch<=.70+1e-9);
            assert(std::fabs(head)<.12);
        }
        if (control.stage==Stage::Observe) {
            ++observes;assert(!output.move && std::fabs(control.rate)<.15);
        }
        // 一阶步态滞后，检验停车后确实等待残余转速衰减再扫头。
        velocity+=( (output.move?.7:0.)-velocity)*.04;
        theta+=velocity*.01;head=output.yaw;pitch=output.pitch;
    }
    assert(moves>10000 && observes>0 && theta>6.28);
    assert(minPitch<.23 && maxPitch>.69);
    auto out=control.update(1.,theta,head,pitch);
    assert(!out.move && control.stage==Stage::Center); // 时钟倒退不续接旧转身。
    Controller stuck;
    stuck.reset(0.,0.,.8,.7);
    for(int i=1;i<1000;++i) assert(!stuck.update(i*.01,0.,.8,.7).move);
    Controller fast;
    fast.reset(0.,0.,0.,.22);
    double body=0.; bool paused=false;
    for(int i=1;i<=300;++i) {
        body+=.012;
        const auto result=fast.update(i*.01,body,0.,.22);
        if(i>100 && !result.move) paused=true;
    }
    assert(paused); // 异常快速旋转不能继续发出移动许可。
    // 头部实际没有回中时，不能只凭目标已经发出就继续转身。
}
