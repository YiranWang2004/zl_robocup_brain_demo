#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

// 场地坐标中的出球通道；与 ROS、通信和控制器解耦，便于场景回归。
namespace kick_lane {
struct Point { double x=0, y=0; };
struct Lane {
    Point ball;
    double heading=0, length=3.5, half_width=.30, behind=.25;
    Point local(Point p) const {
        const double x=p.x-ball.x,y=p.y-ball.y,c=std::cos(heading),s=std::sin(heading);
        return {x*c+y*s,-x*s+y*c};
    }
    Point field(Point p) const {
        const double c=std::cos(heading),s=std::sin(heading);
        return {ball.x+p.x*c-p.y*s,ball.y+p.x*s+p.y*c};
    }
    bool contains(Point p, double extra=0) const {
        p=local(p);
        return p.x>=-behind-extra && p.x<=length+extra && std::abs(p.y)<=half_width+extra;
    }
    // 线段与通道矩形求交：不仅检查接应终点，也检查途中横穿。
    bool crosses(Point a, Point b, double extra=0) const {
        a=local(a);b=local(b);double lo=0,hi=1;
        auto clip=[&](double p,double d,double mn,double mx) {
            if(std::abs(d)<1e-9) return p>=mn && p<=mx;
            double u=(mn-p)/d,v=(mx-p)/d;if(u>v)std::swap(u,v);
            lo=std::max(lo,u);hi=std::min(hi,v);return lo<=hi;
        };
        return clip(a.x,b.x-a.x,-behind-extra,length+extra) &&
               clip(a.y,b.y-a.y,-half_width-extra,half_width+extra);
    }
    Point exit(Point p,int side,double margin=.25) const {
        auto q=local(p);q.y=side*(half_width+margin);return field(q);
    }
};
inline bool nearShooter(Point self,Point shooter,double heading) {
    const double dx=self.x-shooter.x,dy=self.y-shooter.y;
    const double angle=std::remainder(std::atan2(dy,dx)-heading,2*std::acos(-1.));
    return std::hypot(dx,dy)<.9 && std::abs(angle)<1.15;
}
// 默认退出点可能仍在主攻的近身区；逐级扩大侧移距离，所有候选仍走完整安全检查。
template<class Safe> bool exitCandidate(const Lane& lane,Point self,int side,Safe safe,Point& result) {
    for (double margin : {.25,.45,.65,.85,1.05}) {
        const auto candidate=lane.exit(self,side,margin);
        if (safe(candidate)) { result=candidate; return true; }
    }
    result=lane.exit(self,side);
    return false;
}
inline double segmentDistance(Point p,Point a,Point b) {
    const double x=b.x-a.x,y=b.y-a.y,n=x*x+y*y;
    const double t=n>1e-12?std::clamp(((p.x-a.x)*x+(p.y-a.y)*y)/n,0.,1.):0.;
    return std::hypot(p.x-a.x-t*x,p.y-a.y-t*y);
}
// 清空迟滞、短暂丢球保持均使用单调推进的本机时刻；跳时立即释放旧状态。
inline bool hold(double now,double since,double duration) {
    return std::isfinite(now) && std::isfinite(since) && since>=0 && now>=since && now-since<duration;
}
inline bool exitSafe(Point self,Point target,double length,double width,const std::vector<Point>& peers) {
    if(!std::isfinite(target.x) || !std::isfinite(target.y) ||
       std::abs(target.x)>length/2.-.35 || std::abs(target.y)>width/2.-.35)return false;
    for(const auto &other:peers){
        if(!std::isfinite(other.x) || !std::isfinite(other.y))continue;
        const double initial=std::hypot(other.x-self.x,other.y-self.y);
        if(segmentDistance(other,self,target)<std::min(.7,initial-.02))return false;
        if(std::hypot(other.x-target.x,other.y-target.y)<.7)return false;
    }
    return true;
}
// 双主攻短暂重叠时使用已有 cost 和号码确定优先者，不另设一套球权。
inline bool peerPriority(double selfCost,int selfId,double peerCost,int peerId) {
    return peerCost<selfCost-.5 || (std::abs(peerCost-selfCost)<=.5 && peerId<selfId);
}
struct YieldState {
    int owner=-1,side=0;
    double blocked_since=-1;
    void reset(){owner=-1;side=0;blocked_since=-1;}
    // 固定退出侧；仅持续受阻且另一侧可走时换侧，避免永久卡在已封死的一侧。
    template<class Safe> void choose(int id,double lateral,double now,Safe safe) {
        if(owner!=id){reset();owner=id;side=lateral>=0?1:-1;if(!safe(side)&&safe(-side))side=-side;}
        if(safe(side)){blocked_since=-1;return;}
        if(blocked_since<0 || now<blocked_since)blocked_since=now;
        if(now-blocked_since>=.6 && safe(-side)){side=-side;blocked_since=-1;}
    }
    bool needed(int id,const Lane& lane,Point self,Point target) {
        if(owner!=id)reset();
        // 已退出且下一段不穿通道时释放，不能永久锁在旧的退出点。
        const bool neededNow=lane.contains(self,.15) || lane.crosses(self,target,.15);
        if(!neededNow)reset();
        return neededNow;
    }
};
} // namespace kick_lane
