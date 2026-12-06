#include "kick_lane.h"
#include <cassert>
#include <iostream>
using namespace kick_lane;
int main(){
    // 实际默认通道长3.5m、半宽0.3m；横向超过边界的队友不算占用通道。
    const Lane narrow;
    assert(narrow.length==3.5 && narrow.half_width==.30);
    assert(narrow.contains({2,.30}));
    assert(!narrow.contains({2,.31}));
    assert(!narrow.contains({3.51,0}));
    assert(narrow.crosses({1,-1},{1,1}));
    assert(!narrow.crosses({1,.31},{3,.31}));
    const auto narrowExit=narrow.exit({1,0},1);
    assert(std::abs(narrowExit.y-.55)<1e-9);
    assert(!narrow.contains(narrowExit,.15));
    // 近球队友的旧0.55米退出点仍距主攻不足0.7米；扩大候选后才真正清出通道。
    const Point closePeer{0.,0.},shooter{-.3,0.};
    auto safeExit=[&](Point target) {
        return exitSafe(closePeer,target,22.,14.,{shooter}) && !nearShooter(target,shooter,0.);
    };
    assert(!safeExit(narrow.exit(closePeer,1)));
    Point expanded;
    assert(exitCandidate(narrow,closePeer,1,safeExit,expanded));
    assert(expanded.y>.55 && safeExit(expanded));
    assert(!exitCandidate(narrow,closePeer,1,[](Point){return false;},expanded));
    // 保留自定义较宽通道的几何回归，验证参数可覆盖默认值。

    const Lane lane{{0,0},0,3.5,.65,.25};
    // 球前两米的队友必须识别；球后接应和远端队员不扩大成全场禁区。
    assert(lane.contains({2,0}));assert(!lane.contains({-1,0}));
    assert(!lane.contains({4,0}));assert(!lane.contains({2,1.2}));
    // 接应点都在通道外，但行走路线横穿；同侧行进无需让路。
    assert(lane.crosses({1,-2},{1,2}));
    assert(!lane.crosses({1,1.2},{2,1.2},.15));
    assert(!lane.crosses({-1,-2},{-1,2}));
    assert(lane.crosses({2,0},{2,0}));
    // 旋转/平移不改变几何判定，覆盖门将斜向清球。
    const Lane rotated{{-6,2},1.5707963267948966,3.5,.65,.25};
    assert(rotated.contains({-6,4}));assert(!rotated.contains({-4,4}));
    assert(rotated.crosses({-8,4},{-4,4}));
    const auto exit=rotated.exit({-6,4},1);
    assert(!rotated.contains(exit,.15));assert(std::abs(exit.x+6.9)<1e-9);
    // 双主攻使用同一优先规则，近 cost 按号码裁决。
    assert(peerPriority(3,3,3.2,1));assert(!peerPriority(3.2,1,3,3));
    assert(peerPriority(3,1,2,3));assert(!peerPriority(2,3,3,1));
    // 让路后持续保持；自位置噪声翻过中心线也不改变选边。
    YieldState state;
    assert(state.needed(1,lane,{2,.02},{2,.02}));state.owner=1;state.side=1;
    assert(state.needed(1,lane,{2,-.02},{2,0}));assert(state.side==1);
    assert(!state.needed(1,lane,{2,.91},{2,2}));assert(state.owner==-1);
    assert(!state.needed(2,lane,{2,2},{3,2}));assert(state.side==0);
    // 主攻在球后0.7m、队友在球后0.35m：虽不在通道矩形内，也挡近距起脚。
    assert(!lane.contains({-.35,0}));
    assert(nearShooter({-.35,0},{-.7,0},0));
    assert(!nearShooter({-1.1,0},{-.7,0},0));
    // 途中一侧受阻不立刻反向，持续 0.6 秒且另一侧畅通才切换。
    state.reset();state.choose(1,.1,1.,[](int){return true;});assert(state.side==1);
    state.choose(1,-.1,2.,[](int side){return side<0;});assert(state.side==1);
    state.choose(1,-.1,2.3,[](int side){return side<0;});assert(state.side==1);
    state.choose(1,-.1,2.7,[](int side){return side<0;});assert(state.side==-1);
    state.choose(1,.1,3.,[](int){return true;});assert(state.side==-1);
    // 失联不能维持旧预约；连续清空和时钟跳变具有确定边界。
    assert(hold(10.2,10.,.25));assert(!hold(10.3,10.,.25));
    assert(!hold(9.,10.,.8));assert(!hold(10.9,10.,.8));
    assert(!hold(0.,-1.,.8));
    // 边线侧退出不可用时可以换侧；队友封住两侧时必须等待。
    const Lane edge{{0,4},0,3.5,.65,.25};
    Point self{1,4};
    assert(!exitSafe(self,edge.exit(self,1),14,8.5,{}));
    assert(exitSafe(self,edge.exit(self,-1),14,8.5,{}));
    assert(!exitSafe({1,0},lane.exit({1,0},1),14,8.5,{{1,.8}}));
    assert(!exitSafe({1,0},lane.exit({1,0},-1),14,8.5,{{1,-.8}}));
    assert(exitSafe({1,0},lane.exit({1,0},1),14,8.5,{{1,-.4}}));
    assert(!exitSafe({1,0},lane.exit({1,0},1),14,8.5,{{1,.4}}));
    // 三人/五人通道场景：不同纵向位置独立侧移，均能退出通道。
    for(int count:{2,4})for(int i=0;i<count;++i){
        Point p{.5+i*.8,(i%2?-.2:.2)};const int side=p.y>=0?1:-1;
        for(int tick=0;tick<150;++tick){
            const auto goal=lane.exit(p,side);
            const double dy=goal.y-p.y;
            p.y+=std::clamp(dy,-.45*.02,.45*.02);
        }
        assert(!lane.contains(p,.15));
    }
    // 路径距离包含线段端点，不能绕过阻挡者或越界后才判断。
    assert(segmentDistance({1,0},{0,0},{2,0})==0);
    assert(std::abs(segmentDistance({3,0},{0,0},{2,0})-1)<1e-9);
    std::cout<<"kick_lane: geometry, arbitration, hysteresis, 3V3/5V5 kinematics passed\n";
}
