#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

// 本方开球先行走推球。一个有效新观测确认球移动即解除；时间到不能冒充已开球。
struct OwnKickoff {
    bool pending=false, anchored=false;
    double x=0, y=0, threshold=.30;
    int moved=0;
    int64_t stamp=0;
    void reset(){*this=OwnKickoff{};}
    void prepare(bool valid,double px,double py,double range,int64_t ns){
        pending=true; moved=0;
        if(valid && std::isfinite(px) && std::isfinite(py) && std::isfinite(range)){
            anchored=true;x=px;y=py;stamp=ns;threshold=std::max(.30,range*.15);
        }
    }
    void update(bool valid,double px,double py,int64_t ns){
        if(!pending)return;
        if(!valid || !std::isfinite(px) || !std::isfinite(py)){moved=0;return;}
        if(ns<stamp){anchored=false;moved=0;stamp=ns;return;}
        if(ns==stamp)return;
        stamp=ns;
        if(!anchored){anchored=true;x=px;y=py;return;}
        moved=std::hypot(px-x,py-y)>threshold?moved+1:0;
        if(moved>=1)pending=false;
    }
};
