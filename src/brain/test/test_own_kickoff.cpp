#include "own_kickoff.h"
#include <cassert>
int main(){
    OwnKickoff k;
    k.prepare(true,0,0,1,1);assert(k.pending);
    // 静止观测再多也不能依赖10秒超时直接射门。
    for(int i=2;i<1000;++i)k.update(true,0.05,0,i);
    assert(k.pending);
    // 重复时间戳、无效帧和门限以内的移动都不能放行。
    k.update(true,.5,0,999);assert(k.pending);
    k.update(false,.5,0,1000);assert(k.pending && k.moved==0);
    k.update(true,.30,0,1001);assert(k.pending);
    // 一个新鲜有效帧超过移动门限立即恢复常规踢球。
    k.update(true,.5,0,1002);assert(!k.pending && k.moved==1);
    k.reset();k.prepare(false,0,0,1,0);assert(k.pending && !k.anchored);
    k.update(true,4,2,20);assert(k.pending && k.moved==0);
    k.update(true,4.5,2,21);
    assert(!k.pending);
    k.reset();assert(!k.pending);
    k.prepare(true,1,1,6,30);
    k.update(true,1.4,1,31);k.update(true,1.4,1,32);k.update(true,1.4,1,33);
    assert(k.pending); // 远距离小幅检测波动不能冒充已开球。
    k.prepare(true,0,0,1,100);
    k.update(true,10,10,5);assert(k.pending && !k.anchored);
    k.update(true,10,10,6);assert(k.pending && k.moved==0);
    k.reset();assert(!k.pending);
}
