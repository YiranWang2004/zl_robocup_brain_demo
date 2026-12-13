#include "protocol.h"
#include "gc_protocol.h"
#include <cassert>
#include <thread>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

using namespace rcss;

template<class F> void reject(F fn) {
    try { fn(); } catch (const std::exception&) { return; }
    assert(false && "bad packet accepted");
}

std::string snapshot() {
    std::string text =
        "(time (now 4.04))(GS (gp first_half)(s playing)(sp goal_kick)(kt Blue)(rt 503)"
        "(TI (n Red)(gk 1)(s 0)(mb 0)(RI (id 2)(p motion_in_set 0)))"
        "(TI (n Blue)(gk 1)(s 3)(mb 60000)(RI (id 1))(RI (id 2)(p pushing 4))))"
        "(pos (p -3 8 .9))(quat (q .707 0 0 .707))(GYR (rt 0 0 90))(ACC (a 0 0 9.81))";
    for (int i=int(names.size())-1; i>=0; --i)
        text += "(HJ (n q_"+std::string(names[i])+")(ax "+std::to_string(i)+")(vx -180))";
    return text;
}

template<class T> void put(Bytes& bytes,size_t offset,T value) {
    std::memcpy(bytes.data()+offset,&value,sizeof(value));
}
Bytes rgbd() {
    Bytes b(80);
    std::memcpy(b.data(),"RGBD\x01\x03\x3c",7);
    put(b,8,4.); put(b,16,200u);
    put(b,20,uint16_t(2)); put(b,22,uint16_t(2));
    put(b,24,1.f); put(b,28,2.f); put(b,40,.001f);
    put(b,44,12u); put(b,48,8u); put(b,52,4u);
    std::memcpy(b.data()+56,"rgbd",4);
    return b;
}

void transport() {
    int s[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, s) == 0);
    std::thread writer([&] {
        const char stream[] = "\0\0\0\x03" "abc" "\0\0\0\x02" "de";
        assert(write(s[1],stream,1)==1);
        assert(write(s[1],stream+1,4)==4);
        assert(write(s[1],stream+5,sizeof(stream)-6)==sizeof(stream)-6);
        sendPacket(s[1],"(syn)");
        const uint32_t tooLong=htonl(64*1024*1024+1);
        assert(write(s[1],&tooLong,4)==4);
        assert(write(s[1],stream,5)==5);
        close(s[1]);
    });
    assert(receivePacket(s[0]) == Bytes({'a','b','c'}));
    assert(receivePacket(s[0]) == Bytes({'d','e'}));
    assert(receivePacket(s[0]) == Bytes({'(','s','y','n',')'}));
    reject([&] { receivePacket(s[0]); });
    reject([&] { receivePacket(s[0]); });
    close(s[0]);
    writer.join();
}
int main() {
    transport();
    const Player player{"Blue",29,2,3};
    auto parse = [&](const std::string& text) { return decodeFrame(text,player); };
    const auto text = snapshot();
    auto f = parse(text+"(See (B (pol 1 2 3)))(RGBD (n rgbd)(f 200))");
    assert(!f.home && f.imageId == 200 && f.penalty == "pushing");
    assert(f.game.version == 20 && f.game.teams[1].team_number == 29 && f.game.teams[1].score == 3);
    assert(f.game.kick_off_team == 29 && f.game.set_play == 5 && f.game.state == 3);
    assert(f.game.teams[0].players[1].penalty && f.game.teams[0].message_budget == 0);
    assert(f.game.teams[1].players[2].penalty == PENALTY_SUBSTITUTE);
    assert(f.game.teams[1].players[1].secs_till_unpenalised == 4);
    assert(std::abs(f.body->gyro.z()-M_PI_2)<1e-9);
    assert((f.body->orientation*Eigen::Vector3d::UnitX()-Eigen::Vector3d::UnitY()).norm()<1e-9);
    for(size_t i=0;i<names.size();++i) {
        assert(std::abs(f.body->joints[i].q-i*M_PI/180)<1e-9);
        assert(std::abs(f.body->joints[i].dq+M_PI)<1e-9);
    }
    assert(!parse(text+"(See)").imageId && !parse("(ok)").body);
    reject([&]{ parse(text+"(HJ (n q_head_yaw)(ax 0)(vx 0))"); });
    reject([&]{ parse(text.substr(0,text.rfind("(HJ"))); });
    reject([&]{ parse(text+"("); });
    reject([&]{ parse(std::string(text).replace(text.find("4.04"),4,"nan")); });
    reject([&]{ parse(std::string(text).replace(text.find(".707 0 0 .707"),13,"0 0 0 0")); });
    reject([&]{ parse(text+"(RGBD(n rgbd)(f 1))(RGBD(n rgbd)(f 2))"); });

    auto b=rgbd();
    auto im=decodeImage(b,200);
    assert(im.width==2 && im.height==2 && im.rgb.size()==12 && im.depth.size()==8);
    reject([&]{ decodeImage(b,201); });
    b.pop_back(); reject([&]{ decodeImage(b,200); });
    b=rgbd(); b[5]=7; reject([&]{ decodeImage(b,200); });
    b=rgbd(); put(b,40,NAN); reject([&]{ decodeImage(b,200); });
    b=rgbd(); put(b,44,64u); reject([&]{ decodeImage(b,200); });
    Motors motors{};
    motors[0] = {M_PI_2,-M_PI,10,.5,1};
    const auto cmd=response(&motors,true);
    assert(cmd.find("(rgbd 1 rgb 1)(head_yaw 90 -180 10 0.5 1)")==0);
    assert(cmd.find("(syn)")==cmd.size()-5 && std::count(cmd.begin(),cmd.end(),'(')==31);
    motors[2].q=NAN;
    reject([&] { response(&motors,false); });
}
