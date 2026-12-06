#include "ball_ownership.h"
#include "goalkeeper_clearance.h"
#include "field_dimensions.h"
#include <cassert>
#include <initializer_list>
#include <limits>

int main() {
    using namespace ball_ownership;
    // 复现脚下球：同距离时门将让前锋，前锋不能再为门将退出到接应。
    assert(strikerPriority(.45,.5));
    assert(!yieldToKeeper(true,.45,.5));
    assert(yieldToKeeper(true,.9,.3));
    assert(!yieldToKeeper(false,.9,.3));
    assert(!strikerPriority(std::numeric_limits<double>::quiet_NaN(),.3));
    for (const auto& f:{FD_ADULTSIZE,FD_ROBOLEAGUE,FD_RCAP_LARGE.lineCenters()}) {
        const double back=-f.length/2.+f.penaltyAreaLength-.1;
        assert(keeperReachable(f,back,2.9)); // 原hold缩圈会拒绝这一段，造成互等。
        assert(!keeperReachable(f,back,3.1));
        assert(!keeperReachable(f,f.length/2.-.5,.3)); // 对方禁区不得抢占前锋责任。
        for (int s=1;s<=50;++s) for (int g=1;g<=50;++g) {
            const double sr=s*.05,gr=g*.05;
            const bool reachable=keeperReachable(f,back,gr);
            const bool strikerYields=yieldToKeeper(reachable,sr,gr);
            goalkeeper_clearance::Input i;
            i.known=i.fresh=i.enabled=i.ready=i.field_valid=i.target_valid=true;
            i.in_zone=reachable;i.range=gr;
            i.teammate_priority=strikerPriority(sr,gr);
            const auto action=goalkeeper_clearance::decide(i);
            // 当前锋让球，门将必须继续调整/接近，而不能也因为前锋存在而保持站位。
            if (strikerYields) assert(action==goalkeeper_clearance::Action::Chase ||
                action==goalkeeper_clearance::Action::Adjust);
            assert(!(strikerYields && i.teammate_priority));
        }
    }
}
