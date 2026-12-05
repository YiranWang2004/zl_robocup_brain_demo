#pragma once
#include <algorithm>
#include <cmath>

namespace assist_motion {
// 只供显式高速档使用。3m 进入前进回防，1.5m 退出，防止站位点抖动反复掉头。
struct State {
    bool travelling=false;
    void update(double distance) {
        if(!std::isfinite(distance) || distance<=1.5)travelling=false;
        else if(distance>=3.)travelling=true;
    }
};
inline double turnScale(double heading) {
    const double error=std::abs(std::atan2(std::sin(heading),std::cos(heading)));
    constexpr double pi=3.14159265358979323846;
    // 偏航小于15度允许请求全速；大于60度先转向，不能向身后高速倒退。
    return std::clamp((pi/3.-error)/(pi/3.-pi/12.),0.,1.);
}
inline double distanceCap(double distance) {
    // 距目标3m以上请求2.2；1~3m连续降至1.0；末段交由位置误差及刹车控制。
    return std::clamp(1.+.6*(distance-1.),.45,2.2);
}
struct Command {double vx=0,vy=0,w=0,cap=0;};
inline Command command(const State& state,double distance,double heading,double faceBall,
                       double tolerance,double vmax,double wmax,bool detour=false) {
    Command c;
    if(!std::isfinite(distance)||!std::isfinite(heading)||!std::isfinite(faceBall))return c;
    const double h=std::atan2(std::sin(heading),std::cos(heading));
    const double face=std::atan2(std::sin(faceBall),std::cos(faceBall));
    c.cap=std::min(distanceCap(distance),std::max(0.,vmax));
    if(detour)c.cap=std::min(c.cap,1.0); // 绕队友继续按原接应速度，不借提速扩大绕行风险。
    const bool travel=state.travelling && distance>tolerance;
    c.w=std::clamp(1.5*(travel?h:face),-wmax,wmax);
    if(distance<=tolerance)return c; // 站位到了就停止平移，只恢复看球方向。
    if(travel){
        const double speed=c.cap*turnScale(h);
        c.vx=speed*std::cos(h);
        c.vy=std::clamp(speed*std::sin(h),-.35,.35);
    }else{
        // 近端继续面对球，小步修正位置；后退仍受出口0.35m/s限制。
        c.cap=std::min(c.cap,1.0);
        c.vx=std::clamp(distance*std::cos(h),-c.cap,c.cap);
        c.vy=std::clamp(distance*std::sin(h),-.7,.7);
    }
    return c;
}
} // namespace assist_motion
