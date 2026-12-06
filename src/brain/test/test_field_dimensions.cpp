// 规则外缘尺寸到标线中心的转换回归，避免真实场地与定位地图相差半个线宽。
#include "field_dimensions.h"
#include <cassert>
#include <cmath>
int main() {
    const auto &demo=FD_DEMO_15_7X10;
    assert(demo.length == 15.7 && demo.width == 10);
    assert(std::abs(demo.penaltyAreaLength - 2.5) < 1e-10);
    assert(std::abs(demo.penaltyAreaWidth - 5.0) < 1e-10);
    assert(std::abs(demo.circleRadius - 2.0*5.0/7.0) < 1e-10);
    const auto dc=demo.lineCenters();
    assert(std::abs(dc.length - (15.7-0.12*5.0/7.0)) < 1e-10);
    assert(dc.goalAreaLength > 0 && dc.penaltyAreaWidth < dc.width);
    const auto &f=FD_RCAP_LARGE;
    const auto c=f.lineCenters();
    const auto near=[](double x,double y){return std::abs(x-y)<1e-10;};
    assert(near(f.length,22) && near(f.width,14));
    assert(near(c.length/2,10.94) && near(c.width/2,6.94));
    assert(near(c.length/2-c.penaltyAreaLength,7.56));
    assert(near(c.length/2-c.goalAreaLength,10.06));
    assert(near(c.penaltyAreaWidth/2,3.44) && near(c.goalAreaWidth/2,2.44));
    assert(near(c.length/2-c.penaltyDist,8.5));
    assert(near(c.circleRadius,1.94));
    assert(near(c.lineCenters().length,c.length));
    assert(near(f.length+2*f.runoff,26) && near(f.width+2*f.runoff,18));
    assert(near(FD_ADULTSIZE.lineCenters().length,14));
    assert(near(FD_ROBOLEAGUE.penaltyDist,3.6));
}
