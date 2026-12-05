#include "gc_protocol.h"
#include "match_motion_gate.h"
#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>

int main(int argc, char** argv) {
    // 构造按线上偏移排列的报文；不使用被测代码的结构体布局生成v20输入。
    std::vector<uint8_t> b(158);
    std::memcpy(b.data(), "RGme", 4);
    b[4]=20; b[5]=250; b[6]=3; b[7]=1; b[10]=3; b[12]=1; b[13]=29;
    b[14]=0xfe; b[15]=0xff; b[16]=25;
    b[18]=29; b[19]=1; b[20]=5; b[21]=1; b[22]=7; b[23]=2;
    b[24]=0x34; b[25]=0x12; b[26]=0x60; b[27]=0xea; // 60000预算
    b[28]=0; b[29]=0; b[30]=2;
    b[31]=12; b[32]=15; b[33]=1; // 红牌
    b[34]=13; // 替补
    b[88]=30;
    gc_protocol::Packet p; std::string error;
    assert(gc_protocol::decode(b.data(), b.size(), p, error));
    assert(p.legacy.version==20 && p.legacy.packetNumber==250 && p.legacy.state==3);
    assert(p.secs_remaining==-2 && p.secondary_time==25 && p.legacy.secsRemaining==0);
    assert(p.budgets[0]==60000 && p.goalkeeper_colours[0]==5);
    assert(p.legacy.teams[0].score==7 && p.legacy.teams[0].singleShots==0x1234);
    assert(p.legacy.teams[0].players[0].goalKeeper==1);
    assert(p.legacy.teams[0].players[0].yellowCardCount==2);
    assert(p.legacy.teams[0].players[1].redCardCount==1);
    for (int j=1;j<11;++j) assert(p.legacy.teams[0].players[j].penalty!=0);
    assert(p.legacy.teams[1].teamNumber==30);
    for (size_t n=0;n<b.size();++n) assert(!gc_protocol::decode(b.data(),n,p,error));
    b.push_back(0); assert(!gc_protocol::decode(b.data(),b.size(),p,error)); b.pop_back();
    b[0]='X'; assert(!gc_protocol::decode(b.data(),b.size(),p,error)); b[0]='R';
    b[2]='T'; b[3]='D'; assert(!gc_protocol::decode(b.data(),b.size(),p,error)); b[2]='m';b[3]='e';
    b[4]=21;assert(!gc_protocol::decode(b.data(),b.size(),p,error));b[4]=20;
    b[6]=5;assert(gc_protocol::decode(b.data(),b.size(),p,error));
    b[6]=11;assert(gc_protocol::decode(b.data(),b.size(),p,error));
    b[6]=0;assert(!gc_protocol::decode(b.data(),b.size(),p,error));
    b[6]=12;assert(!gc_protocol::decode(b.data(),b.size(),p,error));b[6]=3;
    b[8]=2;assert(!gc_protocol::decode(b.data(),b.size(),p,error));b[8]=0;

    HlRoboCupGameControlData old{};
    std::memcpy(old.header,"RGme",4);old.version=12;old.playersPerTeam=3;
    old.teams[0].teamNumber=29;old.teams[1].teamNumber=30;old.secondaryState=4;
    old.secondaryStateInfo[1]=2; old.state=3;
    assert(gc_protocol::decode(reinterpret_cast<const uint8_t*>(&old),sizeof(old),p,error));
    assert(p.legacy.secondaryState==4 && p.legacy.secondaryStateInfo[1]==2 && p.legacy.version==12);
    assert(!gc_protocol::decode(reinterpret_cast<const uint8_t*>(&old),sizeof(old)+1,p,error));

    using gc_protocol::state_v20;
    for (int state=0;state<=4;++state) {
        auto m=state_v20(state,false,0,0,29,29);assert(m.primary==state&&m.secondary==0);
        for (int sp=0;sp<=6;++sp) {
            m=state_v20(state,true,0,sp,29,29);assert(m.secondary==255);
        }
    }
    assert(state_v20(3,false,3,0,29,29).secondary==3); // 暂停
    assert(state_v20(3,false,1,0,29,29).secondary==255); // 点球决胜
    assert(state_v20(3,false,0,3,29,29).secondary==255); // 罚球点球
    assert(state_v20(3,false,2,0,29,29).secondary==0); // 加时
    for (int sp: {1,2,4,5,6}) {
        auto ready=state_v20(1,false,0,sp,29,29); assert(ready.primary==3&&ready.stage==1&&ready.secondary!=0);
        auto set=state_v20(2,false,0,sp,29,29);assert(set.stage==2);
        auto own=state_v20(3,false,0,sp,29,29);assert(own.secondary==0);
        assert(own.direct_shoot==(sp==1||sp==5));
        auto opp=state_v20(3,false,0,sp,30,29);assert(opp.secondary!=0&&opp.stage==1);
        assert(!match_motion::evaluate(true,"PLAY","FREE_KICK","GET_READY",false).kick);
    }
    assert(state_v20(9,false,0,0,29,29).secondary==255);
    assert(state_v20(3,false,9,0,29,29).secondary==255);
    assert(state_v20(3,false,0,9,29,29).secondary==255);
    assert(!match_motion::evaluate(true,"INITIAL","UNSUPPORTED","STOP",false).move);
    auto status=gc_protocol::status_v4(29,2,true,1.25,-0.5,0.75,-1,0.45,-0.2);
    assert(status[4]==4&&status[5]==2&&status[6]==29&&status[7]==1);
    const uint8_t x[]={0,0x40,0x9c,0x44}; // 1250.0，小端float
    assert(std::memcmp(status.data()+8,x,4)==0);
    if (argc>1) {
        std::ofstream(std::string(argv[1])+"/v20.bin",std::ios::binary).write(reinterpret_cast<char*>(b.data()),b.size());
        std::ofstream(std::string(argv[1])+"/v4.bin",std::ios::binary).write(reinterpret_cast<char*>(status.data()),status.size());
        std::ofstream(std::string(argv[1])+"/v12.bin",std::ios::binary).write(reinterpret_cast<char*>(&old),sizeof(old));
    }
    std::cout<<"通过：HL/v20解码、拒绝非法包、比赛状态门控、v4序列化\n";
}
