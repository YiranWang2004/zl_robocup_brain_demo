#include "assist_motion.h"
#include <cassert>
#include <iostream>
#include <limits>
using namespace assist_motion;
int main(){
    State s;s.update(4);assert(s.travelling);
    s.update(2.9);assert(s.travelling);s.update(1.6);assert(s.travelling);
    s.update(1.5);assert(!s.travelling);s.update(2.9);assert(!s.travelling);
    s.update(3);assert(s.travelling);
    auto c=command(s,8,0,1,.8,2.2,1.6);assert(c.vx==2.2 && c.vy==0 && c.w==0);
    c=command(s,8,3.141592653589793,0,.8,2.2,1.6);
    assert(std::abs(c.vx)<1e-12 && c.vy==0 && std::abs(c.w)==1.6);
    c=command(s,8,.7,0,.8,2.2,1.6);assert(c.vx>0 && c.vx<1.1);
    c=command(s,8,0,0,.8,2.2,1.6,true);assert(c.vx==1.);
    const auto medium=command(s,2,0,0,.8,2.2,1.6);assert(medium.vx==1.6);
    s.update(.7);c=command(s,.7,2.,1.,.8,2.2,1.6);assert(c.vx==0 && c.vy==0 && c.w>0);
    s.update(2);c=command(s,2,0,0,.8,2.2,1.6);assert(c.vx<=1.); // 迟滞区不反复切远行
    s.update(std::numeric_limits<double>::quiet_NaN());assert(!s.travelling);
    c=command(s,2,std::numeric_limits<double>::quiet_NaN(),0,.8,2.2,1.6);assert(c.vx==0 && c.w==0);
    // 简化回防：目标在身体后方，先转身再前进，末段停稳并恢复面向球。
    double x=0,y=0,yaw=0,peak=0;State travel;
    for(int i=0;i<1200;++i){
        const double dx=-8-x,dy=-y,d=std::hypot(dx,dy);
        travel.update(d);
        auto v=command(travel,d,std::atan2(dy,dx)-yaw,-yaw,.8,2.2,1.6);
        // 保留真实出口后退上限的语义；这不是刚体/步态物理仿真。
        v.vx=std::max(-.35,v.vx);v.vy=std::clamp(v.vy,-.6,.6);
        peak=std::max(peak,v.vx);
        x+=(v.vx*std::cos(yaw)-v.vy*std::sin(yaw))*.02;
        y+=(v.vx*std::sin(yaw)+v.vy*std::cos(yaw))*.02;
        yaw+=v.w*.02;
    }
    assert(peak>2.1);assert(std::hypot(x+8,y)<=.81);
    assert(std::abs(std::atan2(std::sin(yaw),std::cos(yaw)))<.05);
    std::cout<<"assist_motion: 分级速度、先转后走、绕行限速、停稳看球与回防运动学通过\n";
}
