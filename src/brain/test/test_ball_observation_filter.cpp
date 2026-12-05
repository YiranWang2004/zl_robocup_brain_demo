#include "ball_observation_filter.h"
#include <cassert>
#include <cmath>
int main() {
    BallObservationFilter f;
    double rawError=0, filteredError=0;
    for(int i=0;i<60;++i) {
        const double x=2.0+(i%2 ? .04 : -.04);
        assert(f.observe(1.+i/30.,x,1.));
        rawError += std::abs(x-2.); filteredError += std::abs(f.x()-2.);
    }
    assert(filteredError < rawError*.65);
    assert(!f.observe(3.,8.,1.)); // 孤立误检不污染决策球位
    assert(f.observe(3.033,2.,1.));
    assert(!f.observe(3.033,2.,1.)); // 重复旧帧不能伪装成新观测
    assert(!f.observe(3.05,NAN,1.));
    f.reset(); assert(f.observe(4.,0.,0.));
    for(int i=1;i<15;++i) { assert(f.observe(4.+i/30.,i*.15,0.)); assert(std::abs(f.x()-i*.15)<1e-9); }
    assert(!f.observe(4.5,8.,0.)); assert(f.observe(4.533,8.05,0.));
    assert(std::abs(f.x()-8.05)<1e-9); // 新目标连续证实后可重新捕获
    assert(f.observe(1.,2.,1.)); // 仿真时间重置后可恢复，不等到旧时间追上
    assert(!f.observe(.95,2.,1.)); // 小幅乱序仍丢弃
}
