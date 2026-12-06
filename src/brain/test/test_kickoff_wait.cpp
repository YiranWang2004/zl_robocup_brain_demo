#include "kickoff_wait.h"
#include <cassert>

int main() {
    KickoffWait gate;
    gate.prepare(1., true, 1., 2., 1., 10);
    assert(gate.update(2., true, 1.03, 2., 11));  // 小抖动不解锁
    assert(gate.update(2.1, true, 1.8, 2., 12)); // 单帧大跳不解锁
    assert(gate.update(2.2, true, 1.8, 2., 12)); // 重复旧帧不增加证据
    assert(gate.update(2.3, false, 0., 0., 13)); // 丢帧切断连续证据
    assert(gate.update(2.4, true, 1.8, 2., 14));
    assert(!gate.update(2.5, true, 1.9, 2., 15));
    gate.prepare(20., false, 0., 0., 0., 0);
    assert(gate.update(21., true, 4., 5., 100)); // 无初始球位时首帧只建基线
    assert(gate.update(29.9, false, 0., 0., 0));
    assert(!gate.update(30., false, 0., 0., 0)); // 10秒等待上限
    gate.prepare(40., true, 1., 1., 1., 110);
    assert(gate.update(1., true, 5., 5., 1)); // 时钟回退重新计时/建基线
    assert(gate.update(10.9, false, 0., 0., 0));
    assert(!gate.update(11., false, 0., 0., 0));
    gate.prepare(40., true, 1., 1., 12., 100);
    gate.prepare(50., false, 0., 0., 0., 0);
    assert(!gate.anchored && gate.threshold == .3);
    assert(gate.update(51., true, 5., 5., 101)); // 新准备阶段无球，不能按旧锚误解锁
    assert(gate.update(51.1, true, 5., 5., 102));
}
