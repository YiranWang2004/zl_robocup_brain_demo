#pragma once
#include "strategy_motion.h"

// 五人阵容的固定号码槽位：掉线不压缩槽位，避免多名队员同时换到同一目标。
namespace five_team {
using strategy_motion::Vec;
inline bool enabled(int players) { return players == 5; }
inline int fieldSlot(int player, int keeper) {
    if (player<1 || player>5 || keeper<1 || keeper>5 || player==keeper) return -1;
    return player-1-(player>keeper ? 1 : 0);
}
inline const char* duty(int slot) {
    return slot==0 ? "cover" : slot==1 ? "block" : slot==2 ? "wide_block" : "outlet";
}
template<class Field> Vec inside(const Field& f,Vec p) {
    return {std::clamp(p.x,-f.length/2+.7,f.length/2-.7),
            std::clamp(p.y,-f.width/2+.7,f.width/2-.7)};
}
template<class Field> Vec ready(const Field& f,int slot,bool kickoff) {
    if(slot<0)return strategy_motion::readyTarget(f,-1,kickoff);
    const double wings=std::min(f.width*.24,f.width/2-.7);
    if(slot==0)return {-f.circleRadius-.60,0};
    if(slot==1 || slot==2)return {-(kickoff?1.0:1.5)*f.circleRadius-.8,slot==1?-wings:wings};
    return {-f.length*.30,0};
}
template<class Field> Vec support(const Field& f,Vec ball,int slot,bool keeperZone) {
    if(keeperZone) {
        // 门将处理球时设置禁区外补位槽及分边接应槽，不占用门将清球点。
        if(slot==0)return inside(f,{-f.length/2+f.penaltyAreaLength+1.5,0});
        if(slot==1)return inside(f,{-f.length*.22,-f.width*.24});
        if(slot==2)return inside(f,{-f.length*.22,f.width*.24});
        return inside(f,{f.length*.04,-f.width*.24});
    }
    if(slot==0)return inside(f,{std::clamp(ball.x-3.0,-f.length/2+f.penaltyAreaLength+1.0,-f.length*.20),
        std::clamp(ball.y*.25,-f.goalWidth*.3,f.goalWidth*.3)});
    if(slot==1)return inside(f,{std::clamp(ball.x-2.0,-f.length*.25,f.length*.12),-f.width*.24});
    if(slot==2)return inside(f,{std::clamp(ball.x-2.0,-f.length*.25,f.length*.12),f.width*.24});
    return inside(f,{std::clamp(ball.x+f.length*.08,-f.length*.10,f.length*.32),-f.width*.38});
}
template<class Field> double laneY(const Field& f,int slot) { return (slot-1.5)*f.width*.20; }
template<class Field> Vec search(const Field& f,int slot,int phase,bool reliable,Vec hint) {
    Vec target{(phase==0?-.20:.20)*f.length,laneY(f,slot)};
    if(reliable && std::isfinite(hint.x) && std::isfinite(hint.y)) {
        int owner=0;
        for(int i=1;i<4;++i)
            if(std::fabs(hint.y-laneY(f,i))<std::fabs(hint.y-laneY(f,owner)))owner=i;
        // 仅提示所属搜索带的队员去提示点；其他队员保持自己的横向区域。
        target=slot==owner ? hint : Vec{hint.x-2.0,laneY(f,slot)};
    }
    return inside(f,target);
}
// 缓存完整多障碍路径，最多5Hz重规划；每拍检查第一段，障碍变化即停车等待新路径。
struct RouteState {
    double stamp=-1.; int side=0; Vec goal{}; strategy_motion::Route cached{};
    strategy_motion::Route update(double now,Vec self,Vec target,
        const std::vector<strategy_motion::Disc>& obstacles,double hx,double hy) {
        const bool changed=strategy_motion::norm({target.x-goal.x,target.y-goal.y})>.5;
        const bool keep=stamp>=0 && now>=stamp && now-stamp<1.5 && !changed &&
            cached.detour && !cached.blocked &&
            strategy_motion::norm({self.x-cached.waypoint.x,self.y-cached.waypoint.y})>.3 &&
            strategy_motion::clearRouteEdge(self,cached.waypoint,obstacles);
        if(!keep && (stamp<0 || now<stamp || now-stamp>=.2 || changed)) {
            cached=strategy_motion::route(self,target,obstacles,side,hx,hy);stamp=now;goal=target;
        }
        if(!strategy_motion::clearRouteEdge(self,cached.waypoint,obstacles))return {self,true,true,-1};
        return cached;
    }
};
}
