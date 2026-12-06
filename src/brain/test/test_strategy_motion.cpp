#include "strategy_motion.h"
#include "field_dimensions.h"
#include <cassert>
#include <iostream>

using namespace strategy_motion;

int main() {
    // 受阻观察不会立刻转动，不会在贴身危险、路线恢复或时间倒退时继承旧动作。
    BlockedScan scan;
    assert(scan.update(10,true,true,1)==0);
    assert(scan.update(10.5,true,true,1)==0);
    assert(scan.update(10.7,true,true,1)==.45);
    assert(scan.update(14.7,true,true,1)==0);
    assert(scan.update(15.7,true,true,1)==-.45);
    assert(scan.update(16,false,true,1)==0 && scan.since<0);
    assert(scan.update(17,true,false,1)==0 && scan.since<0);
    assert(scan.update(18,true,true,-1)==0);
    assert(scan.update(18.7,true,true,-1)==-.45);
    assert(scan.update(12,true,true,-1)==0);

    // 验证额外 rank 的兼容分配不会复用目标；正式 Large 3/5人满编仍必须含1名守门员。
    for (const auto& fd:{FD_ADULTSIZE,FD_ROBOLEAGUE,FD_RCAP_LARGE.lineCenters()}) {
        for (bool kickoff:{false,true}) {
            std::vector<Vec> goals;
            for (int rank=-1;rank<=10;++rank) {
                const auto goal=readyTarget(fd,rank,kickoff);
                assert(goal.x<0.0 && goal.x> -fd.length/2.0 && std::fabs(goal.y)<fd.width/2.0);
                assert(norm(goal)>fd.circleRadius);
                assert(readyRegionLegal(fd,goal));
                for (const auto& previous:goals)
                    assert(norm({goal.x-previous.x,goal.y-previous.y})>0.85);
                goals.push_back(goal);
            }
            assert(std::fabs(readyTarget(fd,0,kickoff).x+fd.circleRadius+0.60)<1e-9);
            assert(std::fabs(readyTarget(fd,4,kickoff).y-fd.width*(1.5/8.5))<1e-9);
        }
    }

    // 三种场地四边和角落回场，不能把边线内的安全余量写成边线外。
    for (const auto& fd:{FD_ADULTSIZE,FD_ROBOLEAGUE,FD_RCAP_LARGE.lineCenters()}) {
        assert(norm(fieldReturnDelta(fd,{0,0},0.3))==0);
        assert(fieldReturnDelta(fd,{0,fd.width/2.0-0.1},0.3).y<0);
        assert(fieldReturnDelta(fd,{0,-fd.width/2.0+0.1},0.3).y>0);
        auto corner=fieldReturnDelta(fd,{fd.length/2.0+0.2,fd.width/2.0+0.2},0.3);
        assert(corner.x<0 && corner.y<0);
        assert(fieldReturnDelta(fd,{-fd.length/2.0-0.2,0},0.3).x>0);
    }

    assert(searchLegSeconds(22.0,0.45)>22.0);
    assert(searchLegSeconds(22.0,0.45)>searchLegSeconds(14.0,0.45));
    assert(std::isfinite(searchLegSeconds(22.0,0.0)));

    // SET 合法站位的中心近似边界：不能因停位滞回而接受中圈内、半场外或边线外的位置。
    assert(!readyRegionLegal(FD_RCAP_LARGE,{-2.34,0.0}));
    assert(readyRegionLegal(FD_RCAP_LARGE,{-2.35,0.0}));
    assert(!readyRegionLegal(FD_RCAP_LARGE,{-0.34,4.0}));
    assert(readyRegionLegal(FD_RCAP_LARGE,{-0.35,4.0}));
    assert(!readyRegionLegal(FD_RCAP_LARGE,{-10.66,0.0}));
    assert(readyRegionLegal(FD_RCAP_LARGE,{-10.65,0.0}));
    assert(!readyRegionLegal(FD_RCAP_LARGE,{-4.0,6.66}));
    assert(readyRegionLegal(FD_RCAP_LARGE,{-4.0,6.65}));

    Arrival a;
    assert(!a.update(0.18,0.12,10.0,0.20,0.15));
    assert(!a.update(0.18,0.12,10.2,0.20,0.15));
    assert(a.update(0.18,0.12,10.5,0.20,0.15));
    assert(a.update(0.27,0.21,10.6,0.20,0.15));
    assert(!a.update(0.35,0.12,10.7,0.20,0.15));
    assert(!a.update(0.18,0.12,9.0,0.20,0.15));

    // 到位只转正，背向远处目标先转身，完全对准后才能前进。
    auto c=goTo({0.0,0.0,1.0},{0.1,0.0},{0.1,0.0},0.0,1.4,0.5,0.9,0.2);
    assert(c.vx==0.0 && c.vy==0.0 && c.wz<0.0);
    c=goTo({0.0,0.0,3.14159},{4.0,0.0},{4.0,0.0},0.0,1.4,0.5,0.9,0.2);
    assert(c.vx==0.0 && c.vy==0.0);
    c=goTo({0.0,0.0,0.0},{4.0,0.0},{4.0,0.0},0.0,1.4,0.5,0.9,0.2);
    assert(c.vx>1.0 && c.vx<=1.4 && c.vy==0.0);

    int side=0;
    std::vector<Disc> obstacles={{{0.0,0.0},0.85,1}};
    auto r=route({-3.0,0.0},{3.0,0.0},obstacles,side,11.0,7.0);
    assert(r.detour && !r.blocked && norm(r.waypoint)>0.85 && side!=0);
    int first=side;
    r=route({-2.5,0.02},{3.0,0.0},obstacles,side,11.0,7.0);
    assert(side==first);
    r=route({-3.0,0.0},{0.0,0.0},obstacles,side,11.0,7.0);
    assert(r.detour && !r.blocked);
    r=route({-1.0,0.0},{0.0,0.0},obstacles,side,11.0,7.0);
    assert(r.blocked);
    r=route({0.8,0.0},{-4.0,0.0},{{{0.0,0.0},2.1,98,true}},side,11.0,7.0);
    assert(!r.blocked && r.detour && r.waypoint.x>2.1);
    r=route({0.0,0.0},{-4.0,0.0},{{{0.0,0.0},2.1,98,true}},side,11.0,7.0);
    assert(!r.blocked && r.waypoint.x< -2.1);

    // 复现真实 PLAY→READY：从中圈内退出后沿短弧回位，不能反复进出圆盘、切换转向。
    // 小球排在大圆之前，仍须由外层中圈约束主导，不能两个绕行候选都被中圈否决而死锁。
    Pose circlePose{0.79,1.56,0.30};side=0;
    const Vec circleGoal{-2.6,0.0};
    const std::vector<Disc> circleDiscs={{{0.0,0.0},0.60,99},{{0.0,0.0},2.35,98,true}};
    bool escaped=false,arrived=false;double circleLength=0.0,circleSeconds=0.0;
    for (int tick=0;tick<750;++tick) {
        const auto rr=route({circlePose.x,circlePose.y},circleGoal,circleDiscs,side,11.0,7.0);
        assert(!rr.blocked);
        const auto cc=goTo(circlePose,circleGoal,rr.waypoint,0.0,rr.detour?0.65:1.4,0.5,0.9,0.2);
        const double dx=(std::cos(circlePose.yaw)*cc.vx-std::sin(circlePose.yaw)*cc.vy)*0.02;
        const double dy=(std::sin(circlePose.yaw)*cc.vx+std::cos(circlePose.yaw)*cc.vy)*0.02;
        circlePose.x+=dx;circlePose.y+=dy;circlePose.yaw=angle(circlePose.yaw+cc.wz*0.02);
        circleLength+=std::hypot(dx,dy);circleSeconds=tick*0.02;
        const double radius=std::hypot(circlePose.x,circlePose.y);
        if (escaped) assert(radius>=2.33);
        if (radius>=2.35) escaped=true;
        if (std::hypot(circlePose.x-circleGoal.x,circlePose.y)<0.21 && std::fabs(circlePose.yaw)<0.15) {
            arrived=true;break;
        }
    }
    assert(escaped && arrived && circleLength<6.5 && circleSeconds<15.0);

    // 16 个方向、圈内/边界附近/圈外 5 个半径的确定性几何回归；不声称物理步态稳定性。
    double worstCircleSeconds=0.0;
    for (int direction=0;direction<16;++direction) {
        for (double startRadius:{1.0,2.30,2.37,2.85,4.0}) {
            const double phi=direction*2.0*3.141592653589793/16.0;
            Pose sample{startRadius*std::cos(phi),startRadius*std::sin(phi),0.0};
            int lockedSide=0;bool done=false,hasEscaped=startRadius>=2.35;
            for (int tick=0;tick<1250;++tick) {
                const auto rr=route({sample.x,sample.y},circleGoal,circleDiscs,lockedSide,11.0,7.0);
                assert(!rr.blocked);
                const auto cc=goTo(sample,circleGoal,rr.waypoint,0.0,rr.detour?0.65:1.4,0.5,0.9,0.2);
                sample.x+=(std::cos(sample.yaw)*cc.vx-std::sin(sample.yaw)*cc.vy)*0.02;
                sample.y+=(std::sin(sample.yaw)*cc.vx+std::cos(sample.yaw)*cc.vy)*0.02;
                sample.yaw=angle(sample.yaw+cc.wz*0.02);
                const double radius=std::hypot(sample.x,sample.y);
                if (hasEscaped) assert(radius>=2.33);
                if (radius>=2.35) hasEscaped=true;
                if (std::hypot(sample.x-circleGoal.x,sample.y)<0.21 && std::fabs(sample.yaw)<0.15) {
                    worstCircleSeconds=std::max(worstCircleSeconds,tick*0.02);done=true;break;
                }
            }
            assert(done);
        }
    }

    // 简单运动学闭环检验：不发生障碍穿越，绕行能结束且非原地打圈。
    Pose p{-3.0,0.0,0.0}; side=0;
    double length=0.0,clearance=99.0;
    for (int tick=0;tick<4000;++tick) {
        r=route({p.x,p.y},{3.0,0.0},obstacles,side,11.0,7.0);
        assert(!r.blocked);
        c=goTo(p,{3.0,0.0},r.waypoint,0.0,r.detour?0.65:1.4,0.5,0.9,0.2);
        const double dt=0.02;
        const double dx=(std::cos(p.yaw)*c.vx-std::sin(p.yaw)*c.vy)*dt;
        const double dy=(std::sin(p.yaw)*c.vx+std::cos(p.yaw)*c.vy)*dt;
        p.x+=dx;p.y+=dy;p.yaw=angle(p.yaw+c.wz*dt);
        length+=std::hypot(dx,dy);clearance=std::min(clearance,std::hypot(p.x,p.y));
        if (std::hypot(3.0-p.x,p.y)<0.21 && std::fabs(p.yaw)<0.15) break;
    }
    assert(std::hypot(3.0-p.x,p.y)<0.21);
    assert(clearance>0.72 && length<10.0);

    // 两台相向交换位置：对方暂占目标不能导致远距离死锁，也不能穿过同一中心线。
    Pose pair[2]={{-3.0,0.0,0.0},{3.0,0.0,3.141592653589793}};
    const Vec goals[2]={{3.0,0.0},{-3.0,0.0}};
    int sides[2]={0,0}; double pairClearance=99.0;
    for (int tick=0;tick<2500;++tick) {
        Command commands[2];
        for (int k=0;k<2;++k) {
            const auto rr=route({pair[k].x,pair[k].y},goals[k],
                {{{pair[1-k].x,pair[1-k].y},0.85,1-k}},sides[k],11.0,7.0);
            if (!rr.blocked) commands[k]=goTo(pair[k],goals[k],rr.waypoint,0.0,
                                              rr.detour?0.65:1.4,0.5,0.9,0.2);
        }
        for (int k=0;k<2;++k) {
            auto& pose=pair[k];const auto cmd=commands[k];
            pose.x+=(std::cos(pose.yaw)*cmd.vx-std::sin(pose.yaw)*cmd.vy)*0.02;
            pose.y+=(std::sin(pose.yaw)*cmd.vx+std::cos(pose.yaw)*cmd.vy)*0.02;
            pose.yaw=angle(pose.yaw+cmd.wz*0.02);
        }
        pairClearance=std::min(pairClearance,std::hypot(pair[0].x-pair[1].x,pair[0].y-pair[1].y));
    }
    assert(pairClearance>0.84);
    for (int k=0;k<2;++k) assert(std::hypot(pair[k].x-goals[k].x,pair[k].y-goals[k].y)<0.21);

    // 三名对手堵住局部左右候选：多段绕行必须绕过队列端部，不能无限停车。
    const std::vector<Disc> wall={{{0.,0.},.85,101},{{0.,1.1},.85,102},{{0.,-1.1},.85,103}};
    Pose trapped{-2.,0.,0.};int escapeSide=0;double wallClearance=99.;
    assert(localRoute({trapped.x,trapped.y},{2.,0.},wall,escapeSide,11.,7.).blocked);
    for (int tick=0;tick<3000 && norm({trapped.x-2.,trapped.y})>.2;++tick) {
        auto path=route({trapped.x,trapped.y},{2.,0.},wall,escapeSide,11.,7.);
        assert(!path.blocked);
        assert(clearRouteEdge({trapped.x,trapped.y},path.waypoint,wall));
        const auto c=goTo(trapped,{2.,0.},path.waypoint,0.,.6,.4,.9,.19);
        trapped.x+=(std::cos(trapped.yaw)*c.vx-std::sin(trapped.yaw)*c.vy)*.02;
        trapped.y+=(std::sin(trapped.yaw)*c.vx+std::cos(trapped.yaw)*c.vy)*.02;
        trapped.yaw=angle(trapped.yaw+c.wz*.02);
        for(const auto& o:wall) wallClearance=std::min(wallClearance,norm({trapped.x-o.center.x,trapped.y-o.center.y}));
    }
    assert(norm({trapped.x-2.,trapped.y})<=.2 && wallClearance>.84);
    // 目标被占用时仍应等待，不能为了“必须到位”穿过对手。
    auto occupied=route({-2.,0.},{0.,0.},wall,escapeSide,11.,7.);
    assert(occupied.blocked || clearRouteEdge({-2.,0.},occupied.waypoint,wall));

    auto shot=goalThreat({-5.0,1.0},{-2.0,-0.2},100.0,true,-9.5,2.5);
    assert(shot.valid && std::fabs(shot.seconds-2.15)<1e-9 && std::fabs(shot.y-0.55)<1e-9);
    assert(!goalThreat({-5.0,1.0},{2.0,0.0},100.0,true,-9.5,2.5).valid);
    assert(!goalThreat({-5.0,1.0},{-2.0,0.0},600.0,true,-9.5,2.5).valid);
    assert(!goalThreat({-5.0,5.0},{-2.0,0.0},100.0,true,-9.5,2.5).valid);
    assert(!goalThreat({-5.0,1.0},{-2.0,0.0},100.0,false,-9.5,2.5).valid);
    assert(searchPhase(0.3,0.0,true)==SearchPhase::Look);
    assert(searchPhase(0.7,0.0,true)==SearchPhase::Turn);
    assert(searchPhase(12.0,6.4,true)==SearchPhase::Travel);
    assert(searchPhase(9.0,4.0,true)==SearchPhase::Turn);
    assert(searchPhase(21.0,4.0,true)==SearchPhase::Travel);
    assert(searchPhase(6.0,6.4,true)==SearchPhase::Travel);
    assert(searchPhase(12.0,6.4,false)==SearchPhase::Turn);
    std::cout<<"strategy_motion passed: route_length="<<length<<" clearance="<<clearance
             <<" head_on_clearance="<<pairClearance<<" center_circle_path="<<circleLength
             <<" center_circle_seconds="<<circleSeconds<<" 80_routes_worst_seconds="<<worstCircleSeconds<<'\n';
}
