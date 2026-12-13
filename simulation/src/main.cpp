#include "motion.h"
#include <charconv>
#include <cstdlib>
#include <iostream>
#include <sstream>

namespace {
using namespace rcss;
struct Options {
    Player player{"ZJUDancer",29,1,3};
    std::string host="127.0.0.1", runtime, role;
    Field field=Field::Large;
    Side side=Side::Left;
    int port=60000, timeout=0, cycles=0;
};

void usage() {
    std::cout<<"z01_player [--runtime DIR] [--host 127.0.0.1] [--port 60000]\n"
        <<"  [--team ZJUDancer] [--team-id 29] [--number 1] [--players 3|5]\n"
        <<"  [--field large|middle] [--role goal_keeper|striker] [--home-side left|right]\n"
        <<"  [--timeout SECONDS] [--cycles N]\n"
        <<"Default runtime from ZL_RUNTIME. Requires a synchronous RGB-D server.\n";
}

Options parse(int argc,char** argv) {
    Options o;
    if (auto* env=std::getenv("ZL_RUNTIME")) o.runtime=env;
    for (int i=1;i<argc;i+=2) {
        const std::string option=argv[i];
        if (option=="--help") { usage(); std::exit(0); }
        if (i+1==argc) throw std::invalid_argument("missing value for "+option);
        const std::string value=argv[i+1];
        auto number=[&] {
            int n{};
            auto result=std::from_chars(value.data(),value.data()+value.size(),n);
            if(result.ec!=std::errc{} || result.ptr!=value.data()+value.size() || n<1)
                throw std::invalid_argument("expected positive integer for "+option);
            return n;
        };
        if(option=="--host") o.host=value;
        else if(option=="--port") o.port=number();
        else if(option=="--runtime") o.runtime=value;
        else if(option=="--timeout") o.timeout=number();
        else if(option=="--team") o.player.team=value;
        else if(option=="--team-id") o.player.id=number();
        else if(option=="--number") o.player.number=number();
        else if(option=="--players") o.player.count=number();
        else if(option=="--cycles") o.cycles=number();
        else if(option=="--role" && (value=="striker" || value=="goal_keeper")) o.role=value;
        else if(option=="--field" && (value=="large" || value=="middle"))
            o.field=value=="large" ? Field::Large : Field::Middle;
        else if(option=="--home-side" && (value=="left" || value=="right"))
            o.side=value=="left" ? Side::Left : Side::Right;
        else throw std::invalid_argument("invalid option or value: "+option+" "+value);
    }
    if (o.runtime.empty()) throw std::invalid_argument("set ZL_RUNTIME or --runtime");
    if ((o.player.count!=3 && o.player.count!=5) || o.player.number>o.player.count ||
        o.player.id>=255 || o.port>65535)
        throw std::invalid_argument("invalid team size, player number, team ID or port");
    return o;
}
}

int main(int argc,char** argv) try {
#ifdef Z01_SIM_TRT
    if (argc == 2 && std::string(argv[1]) == "--trt-info") {
        std::cout << rcss::trtTarget() << std::endl;
        return 0;
    }
#endif
    const Options opt=parse(argc,argv);
    const Player& p=opt.player;
    // Load all models before joining the synchronous simulation.
    Motion motion(opt.runtime);
    Native native(p,opt.role,opt.field);
    Placement placement(p,opt.field,opt.side);
    Connection connection(opt.host,opt.port,p,opt.timeout);
    int cycles=0;
    unsigned odom=0, resets=0, skipped=0;
    std::string active;
    while (!opt.cycles || cycles<opt.cycles) {
        std::optional<Image> image;
        const auto frame=connection.next(image);
        if (!frame.body) {
            connection.reply(nullptr);
            continue;
        }
        const auto step=placement.update(frame);
        const auto& body=*frame.body;
        if (step.reset) {
            native.placed(body.time);
            ++resets;
        }
        Command cmd;
        if (!step.waiting) {
            native.sensors(body,frame.game);
            if (image && !native.camera(std::move(*image))) ++skipped;
            cmd=native.decide();
        }
        auto result=motion.step(body,cmd,step.waiting,step.reset);
        connection.reply(&result.motors,step.beam);
        if (!step.waiting) native.feedback(result);
        ++cycles;
        odom+=result.odometry.has_value();
        if (cycles%50==0 || step.reset || active!=result.active || cycles==opt.cycles) {
            active=result.active;
            const auto s=native.stats();
            std::ostringstream line;
            line<<"[rcss] "<<p.team<<" #"<<p.number<<" side="<<(placement.onLeft()?"left":"right")
                     <<" phase="<<frame.phase<<" gc="<<int(frame.game.state)<<" cycles="<<cycles
                     <<" ticks="<<s.ticks<<" skipped="<<skipped<<" resets="<<resets
                     <<" odom="<<odom<<" model="<<active<<" recover="<<result.recovery
                     <<" vx="<<cmd.velocity.linear.x<<" upright="<<body.orientation.toRotationMatrix()(2,2)<<'\n';
            std::cerr<<line.str();
        }
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"z01_player: "<<e.what()<<'\n';
    return 1;
}
