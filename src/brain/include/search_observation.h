#pragma once
#include <algorithm>
#include <cmath>

// 优先短看丢球方向，回中后转身并上下扫头；异常转速或偏航偏离时停车。
namespace search_observation {
enum class Stage { Center, Move, Settle, Observe };
inline const char* name(Stage stage) {
    switch (stage) {
        case Stage::Center:return "center";
        case Stage::Move:return "move";
        case Stage::Settle:return "settle";
        case Stage::Observe:return "observe";
    }
    return "center";
}
struct Output { double yaw=0.,pitch=.22; bool move=false; };
struct Controller {
    Stage stage=Stage::Center;
    double last=-1.,theta=0.,rate=0.,since=0.,stable=-1.,yaw=0.,pitch=.22;
    double lookYaw=0.,lookPitch=.22;
    void reset(double now,double bodyYaw,double headYaw,double headPitch,double initialYaw=0.,double initialPitch=.22) {
        lookYaw=std::clamp(initialYaw,-1.1,1.1);lookPitch=std::clamp(initialPitch,.22,.70);
        stage=Stage::Observe;last=since=now;stable=-1.;theta=bodyYaw;rate=0.;
        yaw=std::isfinite(headYaw)?std::clamp(headYaw,-1.1,1.1):0.;
        pitch=std::isfinite(headPitch)?std::clamp(headPitch,.15,1.0):.22;
    }
    Output update(double now,double bodyYaw,double headYaw,double headPitch) {
        if (!std::isfinite(now) || !std::isfinite(bodyYaw)) return {yaw,pitch,false};
        if (last<0 || now<last || now-last>.5) { reset(now,bodyYaw,headYaw,headPitch);stage=Stage::Center; }
        const double dt=std::clamp(now-last,0.,.1);
        if (dt>1e-4) {
            const double measured=std::remainder(bodyYaw-theta,2.*std::acos(-1.))/dt;
            rate+=std::min(1.,dt/.15)*(measured-rate);
        }
        theta=bodyYaw;last=now;
        const bool stopped=std::fabs(rate)<.15;
        const bool forward=std::isfinite(headYaw) && std::isfinite(headPitch) &&
            std::fabs(headYaw)<.12 && std::fabs(yaw)<.03;
        const bool centered=std::isfinite(headYaw) && std::isfinite(headPitch) &&
            std::fabs(headYaw)<.12 && std::fabs(headPitch-.22)<.12 &&
            std::fabs(yaw)<.03 && std::fabs(pitch-.22)<.03;
        auto enter=[&](Stage next){stage=next;since=now;stable=-1.;};
        if (stage==Stage::Center || stage==Stage::Settle) {
            const bool ready=stopped && (stage==Stage::Settle || centered);
            if (!ready) stable=-1.;
            else if (stable<0.) stable=now;
            else if (now-stable>=.20) enter(stage==Stage::Center?Stage::Move:Stage::Center);
        } else if (stage==Stage::Move) {
            if (!forward) enter(Stage::Center);
            else if (std::fabs(rate)>1.1) enter(Stage::Settle);
        } else if (!stopped) {
            enter(Stage::Settle);
        } else if (now-since>=.65) {
            enter(Stage::Center);
        }
        // 转身时偏航保持朝前，俯仰在0.22至0.70 rad之间平滑扫描。
        // 5秒一周期，最大俯仰目标速度约0.30 rad/s，避免左右转头叠加身体旋转。
        if (stage==Stage::Move) {
            const double targetPitch=.46-.24*std::cos(2.*std::acos(-1.)*(now-since)/5.);
            pitch+=std::clamp(targetPitch-pitch,-.31*dt,.31*dt);
        }
        // 停车阶段保持头部姿态，待身体停稳后再回中。
        if (stopped && stage!=Stage::Move) {
            const double targetYaw=stage==Stage::Observe?lookYaw:0.;
            const double targetPitch=stage==Stage::Observe?lookPitch:.22;
            yaw+=std::clamp(targetYaw-yaw,-.60*dt,.60*dt);
            pitch+=std::clamp(targetPitch-pitch,-.45*dt,.45*dt);
        }
        return {yaw,pitch,stage==Stage::Move && forward};
    }
};
} // namespace search_observation
