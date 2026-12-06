#include "five_team.h"
#include "field_dimensions.h"
#include <cassert>
#include <iostream>
#include <set>
using namespace five_team;
int main(){
    assert(!enabled(3) && enabled(5) && !enabled(4));
    assert(fieldSlot(2,0)==-1 && fieldSlot(6,1)==-1 && fieldSlot(0,1)==-1);
    for(int keeper=1;keeper<=5;++keeper){
        std::set<int> slots;
        for(int p=1;p<=5;++p)if(p!=keeper)slots.insert(fieldSlot(p,keeper));
        assert(slots==std::set<int>({0,1,2,3}));
        assert(fieldSlot(keeper,keeper)==-1);
    }
    unsigned cases=0;
    for(auto f:{FD_ADULTSIZE,FD_ROBOLEAGUE,FD_RCAP_LARGE.lineCenters()}){
        for(bool kickoff:{false,true}){
            std::vector<Vec> targets;
            for(int slot=-1;slot<4;++slot){
                auto p=ready(f,slot,kickoff);
                assert(strategy_motion::readyRegionLegal(f,p));
                for(auto q:targets)assert(std::hypot(p.x-q.x,p.y-q.y)>1.0);
                targets.push_back(p);
            }
        }
        // 球在场内各位置、每个掉线子集的支援目标仍唯一，不按在线人数重新编号。
        for(int xi=-10;xi<=10;++xi)for(int yi=-10;yi<=10;++yi){
            Vec ball{xi*f.length/20,yi*f.width/20};
            const bool zone=ball.x < -f.length/2+f.penaltyAreaLength+1;
            std::vector<Vec> targets;
            for(int slot=0;slot<4;++slot){
                auto p=support(f,ball,slot,zone);
                assert(std::isfinite(p.x)&&std::isfinite(p.y));
                assert(std::fabs(p.x)<=f.length/2-.69 && std::fabs(p.y)<=f.width/2-.69);
                for(auto q:targets)assert(std::hypot(p.x-q.x,p.y-q.y)>1.0);
                targets.push_back(p);
                for(bool hint:{false,true})for(int phase=0;phase<2;++phase){
                    auto point=search(f,slot,phase,hint,ball);
                    assert(std::fabs(point.x)<=f.length/2-.69 && std::fabs(point.y)<=f.width/2-.69);
                    for(int other=0;other<slot;++other){
                        auto q=search(f,other,phase,hint,ball);
                        assert(std::hypot(point.x-q.x,point.y-q.y)>.8);
                    }
                }
                ++cases;
            }
        }
    }
    RouteState planner;
    std::vector<strategy_motion::Disc> obstacles={{{0,-.7},.8,1},{{0,.7},.8,2},{{1,1.5},.8,3}};
    Vec self{-3,0},target{3,0};
    auto route=planner.update(10,self,target,obstacles,11,7);
    assert(!route.blocked && route.detour);
    assert(strategy_motion::clearRouteEdge(self,route.waypoint,obstacles));
    // 缓存尚未到重规划时间，第一段突然出现实体时必须停车。
    obstacles.push_back({{(self.x+route.waypoint.x)/2,(self.y+route.waypoint.y)/2},.8,4});
    assert(planner.update(10.01,self,target,obstacles,11,7).blocked);
    // 目标被占、时钟倒退、障碍移走：停车与恢复均不得沿用旧危险线段。
    obstacles={{{3,0},.8,5}};
    route=planner.update(9,self,target,obstacles,11,7);
    assert(route.blocked || (std::hypot(route.waypoint.x-target.x,route.waypoint.y-target.y)>=.8 &&
        strategy_motion::clearRouteEdge(self,route.waypoint,obstacles)));
    route=planner.update(11,self,target,{},11,7);
    assert(!route.blocked && !route.detour);
    // 多障碍运动学回放：持续重规划走过重叠障碍群；只验证几何指令，不模拟步态惯性。
    for(int scene=0;scene<24;++scene){
        RouteState controller;Vec position{-4.,(scene%3-1)*.5};const Vec end{4.,0};
        std::vector<strategy_motion::Disc> obs={
            {{-.8,-.7+(scene%4)*.15},.85,1},{{0,.6},.85,2},{{1.2,-.3},.85,3}};
        bool arrived=false;
        for(int step=0;step<1200;++step){
            auto r=controller.update(step*.05,position,end,obs,11,7);
            if(r.blocked)continue;
            const double d=std::hypot(r.waypoint.x-position.x,r.waypoint.y-position.y);
            if(d<1e-9)continue;
            const double advance=std::min(.6*.05,d);
            Vec next{position.x+(r.waypoint.x-position.x)*advance/d,
                     position.y+(r.waypoint.y-position.y)*advance/d};
            assert(strategy_motion::clearRouteEdge(position,next,obs));
            position=next;
            if(std::hypot(position.x-end.x,position.y-end.y)<.2){arrived=true;break;}
        }
        assert(arrived);
    }
    std::cout<<"five_team: "<<cases<<" 个场地/球位/槽位组合、守门员任意号码、目标分离、动态路径与24组多障碍几何回放通过\n";
}
