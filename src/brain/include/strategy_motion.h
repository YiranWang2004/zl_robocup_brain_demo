#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <queue>
#include <limits>

// 策略层纯几何：不依赖 ROS，便于对绕行、停稳和射门预判进行确定性回归。
namespace strategy_motion {
struct Vec { double x = 0.0, y = 0.0; };
// READY 连续受阻后原地观察：先停稳0.6秒，每次转4秒、停1秒，再反向。
// 这是观察动作，不修改障碍、不把超时解释为路径安全。
struct BlockedScan {
    double since=-1.0;
    void reset(){since=-1.0;}
    double update(double now,bool blocked,bool rotationSafe,int direction){
        if(!std::isfinite(now) || !blocked || !rotationSafe){reset();return 0.0;}
        if(since<0.0 || now<since)since=now;
        const double elapsed=now-since-.6;
        if(elapsed<0.0)return 0.0;
        const double phase=std::fmod(elapsed,5.0);
        if(phase>=4.0)return 0.0;
        const int cycle=static_cast<int>(std::fmod(std::floor(elapsed/5.0),2.0));
        return .45*(direction<0?-1:1)*(cycle?-1:1);
    }
};
struct Pose { double x = 0.0, y = 0.0, yaw = 0.0; };
struct Disc { Vec center; double radius = 0.85; int id = 0; bool allowEscape = false; };
inline double norm(Vec v) { return std::hypot(v.x, v.y); }
inline double angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double clamp(double a, double limit) { return std::clamp(a, -limit, limit); }
// 规则 §1.9 按接地身体判内外；Brain 没有足接触轮廓，暂以0.30m平面身体近似+0.05m线外留边。
// 此门仅约束估计身体中心，不能代替裁判对实际足部/身体接触的判定。
constexpr double kReadyRegionMargin=0.35;

template <typename Field>
inline bool readyRegionLegal(const Field& fd, Vec center) {
    return std::isfinite(center.x) && std::isfinite(center.y) &&
        center.x<=-kReadyRegionMargin && center.x>=-fd.length/2.0+kReadyRegionMargin &&
        std::fabs(center.y)<=fd.width/2.0-kReadyRegionMargin &&
        norm(center)>=fd.circleRadius+kReadyRegionMargin;
}

// 主前锋给中圈留0.60m中心距离，边路按场宽展开；额外队员从疏松网格分配。
// rank=-1 表示守门员。分配仅由场地、开球权和固定 rank 决定，不依赖瞬时队友位置。
template <typename Field>
inline Vec readyTarget(const Field& fd, int rank, bool kickoff) {
    const Vec keeper{-fd.length/2.0+fd.goalAreaLength,0.0};
    if (rank<0) return keeper;
    const double wingY=std::clamp(fd.width*(1.5/8.5),1.0,fd.width/2.0-0.65);
    const double secondX=kickoff ? -fd.circleRadius-0.5 : -fd.circleRadius*2.0;
    std::vector<Vec> assigned={
        {-fd.circleRadius-0.60,0.0}, {secondX,-wingY},
        {-fd.length/2.0+fd.penaltyAreaLength,fd.circleRadius/2.0},
        {-fd.length/2.0+fd.penaltyDist,-fd.circleRadius/2.0}, {secondX,wingY}};
    rank=std::min(rank,10);
    while (static_cast<int>(assigned.size())<=rank) {
        Vec chosen{}; double best=-1.0;
        for (int column=0;column<6;++column) {
            for (int row=-2;row<=2;++row) {
                const Vec candidate{-fd.length/2.0+0.65+column*(fd.length/2.0-1.3)/5.0,
                                    row*fd.width*0.18};
                if (!readyRegionLegal(fd,candidate)) continue;
                double clearance=norm({candidate.x-keeper.x,candidate.y-keeper.y});
                for (const auto& p:assigned)
                    clearance=std::min(clearance,norm({candidate.x-p.x,candidate.y-p.y}));
                if (clearance>best) { best=clearance;chosen=candidate; }
            }
        }
        assigned.push_back(chosen);
    }
    return assigned[rank];
}

// 目标投影到安全场内矩形；角落同时修正两个轴，避免沿一侧绕行。
template <typename Field>
inline Vec fieldReturnDelta(const Field& fd, Vec self, double margin) {
    const double mx=std::clamp(margin,0.0,fd.length/2.0-0.01);
    const double my=std::clamp(margin,0.0,fd.width/2.0-0.01);
    return {std::clamp(self.x,-fd.length/2.0+mx,fd.length/2.0-mx)-self.x,
            std::clamp(self.y,-fd.width/2.0+my,fd.width/2.0-my)-self.y};
}

// 搜索纵向两端相距0.4L，至少留出按搜索速度走完并转向的时间。
inline double searchLegSeconds(double fieldLength,double walkSpeed) {
    return std::max(8.0,0.4*fieldLength/std::max(0.1,walkSpeed)+3.0);
}

struct Arrival {
    bool settled = false;
    double insideSince = -1.0;
    bool update(double distance, double yawError, double now, double positionTolerance,
                double yawTolerance, double stableSeconds = 0.4) {
        if (!std::isfinite(distance) || !std::isfinite(yawError) || !std::isfinite(now)) {
            settled = false; insideSince = -1.0; return false;
        }
        // 已到位后放宽退出阈值，避免定位厘米级摆动反复启动步态。
        if (settled && distance <= positionTolerance + 0.12 &&
            std::fabs(yawError) <= yawTolerance + 0.10) return true;
        settled = false;
        if (distance > positionTolerance || std::fabs(yawError) > yawTolerance) {
            insideSince = -1.0; return false;
        }
        if (insideSince < 0.0 || now < insideSince) insideSince = now;
        settled = now - insideSince >= stableSeconds;
        return settled;
    }
};

struct Route { Vec waypoint; bool detour = false; bool blocked = false; int obstacle = -1; };
inline double segmentClearance(Vec start, Vec end, Vec center) {
    const Vec delta{end.x-start.x,end.y-start.y};
    const double lengthSquared=delta.x*delta.x+delta.y*delta.y;
    const double t=lengthSquared<1e-12 ? 0.0 : std::clamp(
        ((center.x-start.x)*delta.x+(center.y-start.y)*delta.y)/lengthSquared,0.0,1.0);
    return norm({start.x+t*delta.x-center.x,start.y+t*delta.y-center.y});
}
inline Route localRoute(Vec self, Vec target, const std::vector<Disc>& obstacles, int& side,
                   double halfLength, double halfWidth) {
    Route out{target};
    const Vec delta{target.x-self.x, target.y-self.y};
    const double distance = norm(delta);
    if (distance < 1e-6) return out;
    const Vec along{delta.x/distance, delta.y/distance}, left{-along.y, along.x};
    for (const auto& o:obstacles) {
        if (!o.allowEscape) continue;
        const Vec radial{self.x-o.center.x,self.y-o.center.y};
        const double radius=norm(radial);
        if (radius>=o.radius && segmentClearance(self,target,o.center)>=o.radius+0.015) {
            if (std::abs(side)==2) side=0;
            continue;
        }
        const double phi=radius>1e-6 ? std::atan2(radial.y,radial.x) : std::atan2(along.y,along.x);
        // +/-2 专用于中圈绕行方向；短弧方向锁存，不因目标切线每帧变化而反转。
        if (std::abs(side)!=2) {
            const double sweep=angle(std::atan2(target.y-o.center.y,target.x-o.center.x)-phi);
            side=sweep>=0.0 ? 2 : -2;
        }
        // 圈内先向外；圈外沿半径增加0.35m的短弧前进，弦段不会再切回圈内。
        const double nextPhi=phi+(radius<o.radius ? 0.0 : (side>0 ? 0.35 : -0.35));
        const Vec waypoint{o.center.x+(o.radius+0.35)*std::cos(nextPhi),
                           o.center.y+(o.radius+0.35)*std::sin(nextPhi)};
        std::vector<Disc> outside;
        for (const auto& other:obstacles) {
            if (other.allowEscape) continue;
            // 完全包含在中圈内的小球等障碍已被大禁区覆盖，不能优先选小圆而卡住。
            if (norm({other.center.x-o.center.x,other.center.y-o.center.y})+other.radius<=o.radius) continue;
            outside.push_back(other);
        }
        int dynamicSide=0;
        auto detour=localRoute(self,waypoint,outside,dynamicSide,halfLength,halfWidth);
        if (radius>=o.radius && segmentClearance(self,detour.waypoint,o.center)<o.radius-0.015) {
            detour.blocked=true;detour.waypoint=self;
        }
        detour.detour=true;
        if (detour.obstacle<0) detour.obstacle=o.id;
        return detour;
    }
    const Disc* nearest = nullptr;
    double nearestProjection = 1e9;
    for (const auto& o : obstacles) {
        if (o.allowEscape) continue;
        if (norm({target.x-o.center.x,target.y-o.center.y}) < o.radius) {
            out.obstacle=o.id;
            if (norm({self.x-o.center.x,self.y-o.center.y}) <= o.radius+0.30) {
                out.blocked=true; out.waypoint=self;
            } else {
                // 远处目标当前被占用时先靠近安全等待点，避免交换站位的两机隔空死等。
                out.detour=true;
                out.waypoint={o.center.x-along.x*(o.radius+0.25),o.center.y-along.y*(o.radius+0.25)};
            }
            return out;
        }
        const Vec rel{o.center.x-self.x, o.center.y-self.y};
        const double projection = rel.x*along.x + rel.y*along.y;
        const double lateral = rel.x*left.x + rel.y*left.y;
        if (projection > -0.15 && projection < distance && std::fabs(lateral) < o.radius &&
            projection < nearestProjection) { nearest = &o; nearestProjection = projection; }
    }
    if (!nearest) { side = 0; return out; }
    out.obstacle = nearest->id;
    // 目标被人占住时等待清空，不能绕过后从背面撞向同一个目标。
    if (norm({target.x-nearest->center.x, target.y-nearest->center.y}) < nearest->radius) {
        out.blocked = true; out.waypoint = self; return out;
    }
    auto candidate = [&](int s) {
        return Vec{nearest->center.x+s*left.x*(nearest->radius+0.25),
                   nearest->center.y+s*left.y*(nearest->radius+0.25)};
    };
    auto valid = [&](Vec p) {
        if (std::fabs(p.x) > halfLength-0.15 || std::fabs(p.y) > halfWidth-0.15) return false;
        for (const auto& o : obstacles)
            if (o.id != nearest->id && norm({p.x-o.center.x,p.y-o.center.y}) < o.radius) return false;
        return true;
    };
    // 一次绕行锁定同一侧；只有越界或另一障碍堵住时才换边。
    if (side == 0) {
        const Vec rel{nearest->center.x-self.x, nearest->center.y-self.y};
        side = rel.x*left.x+rel.y*left.y > 0.02 ? -1 : 1;
    }
    if (!valid(candidate(side))) {
        if (valid(candidate(-side))) side = -side;
        else { out.blocked = true; out.waypoint = self; return out; }
    }
    out.waypoint = candidate(side); out.detour = true; return out;
}


// 局部两侧都堵住时搜索多段通路；每一条边都检查整段，不能只检查终点。
// 起点落入膨胀安全圈时，只允许距离单调增大的退出段；物理近身限速仍由客户端执行。
inline bool clearRouteEdge(Vec a, Vec b, const std::vector<Disc>& obstacles) {
    for (const auto& o:obstacles) {
        const double d=norm({a.x-o.center.x,a.y-o.center.y});
        if (d<o.radius) {
            const double dot=(a.x-o.center.x)*(b.x-a.x)+(a.y-o.center.y)*(b.y-a.y);
            if (dot<0.0 || norm({b.x-o.center.x,b.y-o.center.y})<=d+1e-6) return false;
        } else if (segmentClearance(a,b,o.center)<o.radius) return false;
    }
    return true;
}
inline Route route(Vec self, Vec target, const std::vector<Disc>& obstacles, int& side,
                   double halfLength, double halfWidth) {
    auto local=localRoute(self,target,obstacles,side,halfLength,halfWidth);
    // 局部侧点可达不代表侧点之后有出口；多障碍必须确认完整路径。
    if (!local.blocked && !local.detour && clearRouteEdge(self,target,obstacles)) return local;
    // 中圈连续短弧已保持固定绕向，且仅单障碍时无需全局图。
    if (obstacles.size()==1 && !local.blocked && clearRouteEdge(self,local.waypoint,obstacles)) return local;
    // 被占用的最终站位不能强行到达，维持安全等待；每拍重新检查占用。
    for (const auto& o:obstacles)
        if (!o.allowEscape && norm({target.x-o.center.x,target.y-o.center.y})<o.radius)
            return {self,true,true,o.id};
    // 有界可见图：各障碍外圈取16个节点，Dijkstra选择完整最短绕行路径。
    std::vector<Vec> nodes{self,target};
    for (const auto& o:obstacles) for (int k=0;k<16;++k) {
        if (nodes.size()>=258) break; // 有界搜索预算；未找到通路时停车，不穿障碍。
        const double phi=k*2.0*3.141592653589793/16.0;
        const Vec p{o.center.x+(o.radius+0.16)*std::cos(phi),
                    o.center.y+(o.radius+0.16)*std::sin(phi)};
        if (std::fabs(p.x)>halfLength-0.35 || std::fabs(p.y)>halfWidth-0.35) continue;
        bool free=true;
        for (const auto& other:obstacles)
            if (norm({p.x-other.center.x,p.y-other.center.y})<other.radius) { free=false;break; }
        if (free) nodes.push_back(p);
    }
    const int n=static_cast<int>(nodes.size());
    std::vector<double> dist(n,std::numeric_limits<double>::infinity());
    std::vector<int> parent(n,-1);
    using Item=std::pair<double,int>;
    std::priority_queue<Item,std::vector<Item>,std::greater<Item>> pending;
    dist[0]=0.;pending.push({0.,0});
    while (!pending.empty()) {
        const auto [cost,u]=pending.top();pending.pop();
        if (cost>dist[u]) continue;
        if (u==1) break;
        for (int v=1;v<n;++v) {
            if (u==v) continue;
            const double next=cost+norm({nodes[v].x-nodes[u].x,nodes[v].y-nodes[u].y});
            if (next>=dist[v] || !clearRouteEdge(nodes[u],nodes[v],obstacles)) continue;
            dist[v]=next;parent[v]=u;pending.push({next,v});
        }
    }
    if (parent[1]<0) return {self,true,true,local.obstacle};
    int next=1;
    while (parent[next]>0) next=parent[next];
    return {nodes[next],true,false,local.obstacle};
}

struct Command { double vx=0.0, vy=0.0, wz=0.0; };
inline Command goTo(Pose self, Vec target, Vec waypoint, double finalYaw,
                    double vxLimit, double vyLimit, double wzLimit, double tolerance) {
    const Vec error{target.x-self.x,target.y-self.y};
    const double distance=norm(error);
    const Vec wp{waypoint.x-self.x,waypoint.y-self.y};
    const double bearing=angle(std::atan2(wp.y,wp.x)-self.yaw);
    const bool finalApproach=distance < 0.9;
    const double yawError=angle((finalApproach ? finalYaw : std::atan2(wp.y,wp.x))-self.yaw);
    Command cmd;
    cmd.wz=clamp(1.6*yawError,wzLimit);
    if (distance <= tolerance) {
        cmd.wz=clamp(1.6*angle(finalYaw-self.yaw),wzLimit); return cmd;
    }
    // 避免身体尚背向路径时向前切圆；近点允许小步侧移并同步对准对方半场。
    if (!finalApproach && std::fabs(bearing) > 0.65) return cmd;
    const double speed=std::min({vxLimit,1.15*distance,std::sqrt(2.0*0.8*std::max(0.0,distance-tolerance))});
    cmd.vx=std::clamp(speed*std::cos(bearing),-0.25,vxLimit);
    cmd.vy=clamp(speed*std::sin(bearing),vyLimit);
    return cmd;
}

struct Threat { bool valid=false; double seconds=0.0, y=0.0; };
enum class SearchPhase { Look, Turn, Travel };
inline SearchPhase searchPhase(double elapsed, double sweptAngle, bool localized) {
    if (elapsed < 0.65) return SearchPhase::Look;
    if (!localized || (sweptAngle < 2.0*3.141592653589793 && elapsed < 20.0)) return SearchPhase::Turn;
    return SearchPhase::Travel;
}

inline Threat goalThreat(Vec ball, Vec velocity, double ageMs, bool velocityValid,
                         double lineX, double halfGoal, double minSpeed=0.25,
                         double maxSeconds=3.5, double maxAgeMs=300.0) {
    Threat t;
    if (!velocityValid || !std::isfinite(ageMs) || !std::isfinite(ball.x) || !std::isfinite(ball.y) ||
        !std::isfinite(velocity.x) || !std::isfinite(velocity.y) ||
        ageMs < -20.0 || ageMs > maxAgeMs || norm(velocity) < minSpeed || velocity.x >= -0.12) return t;
    ball.x += velocity.x*std::max(0.0,ageMs)/1000.0;
    ball.y += velocity.y*std::max(0.0,ageMs)/1000.0;
    t.seconds=(lineX-ball.x)/velocity.x;
    t.y=ball.y+velocity.y*t.seconds;
    t.valid=t.seconds>0.0 && t.seconds<=maxSeconds && std::fabs(t.y)<=halfGoal+0.30;
    return t;
}
}  // namespace strategy_motion
