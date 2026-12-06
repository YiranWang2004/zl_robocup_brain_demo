#include "manual_damp_guard.h"
#include <cassert>
int main() {
    ManualDampGuard g;
    g.observe(false,false,true); assert(!g.locked);
    g.observe(true,false,false); assert(g.locked);
    g.observe(false,false,true); assert(g.locked); // 单条迟到的行走反馈不能解锁。
    g.observe(false,false,false); assert(g.locked); // 待机不能解锁。
    g.observe(false,true,false); assert(g.locked);
    g.observe(false,false,true); assert(!g.locked);
    g.observe(true,false,false);g.observe(false,true,false);
    g.observe(true,false,false);g.observe(false,false,true);assert(g.locked);
    ManualDampGuard startup;
    startup.observe(true,false,false);assert(startup.locked); // 启动时已经处于阻尼也保护。
}
