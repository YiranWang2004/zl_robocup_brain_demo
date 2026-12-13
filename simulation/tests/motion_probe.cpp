// Isolated locomotion test: command a forward walk after a zero-speed phase.
#include "motion.h"
#include <iostream>

int main(int argc,char** argv) try {
    using namespace rcss;
    if(argc!=3) throw std::runtime_error("usage: motion_probe AGENT_PORT RUNTIME");
    Player player{"Probe",29,1,3};
    Motion motion(argv[2]);
    Connection connection("127.0.0.1",std::stoi(argv[1]),player);
    Placement placement(player,Field::Large,Side::Left);
    int count=0;
    double initialY=0., initialOdom=0.;
    while (count<300) {
        std::optional<Image> image;
        auto f=connection.next(image);
        if (!f.body) { connection.reply(nullptr); continue; }
        auto step=placement.update(f);
        Command cmd;
        cmd.permission={true,false,true};
        if(count>=100) cmd.velocity.linear.x=.5;
        auto out=motion.step(*f.body,cmd,step.waiting,step.reset);
        connection.reply(&out.motors,step.beam);
        if (step.waiting) continue;
        if (count==100) {
            initialY=f.position.y();
            initialOdom=out.odometry.value().position.x;
        }
        if (count%20==0 || count==299) {
            std::cout<<count<<" "<<out.active<<" xyz="<<f.position.transpose()<<" odom="
                     <<(out.odometry?out.odometry->position.x:0)<<" up="
                     <<f.body->orientation.toRotationMatrix()(2,2)<<std::endl;
        }
        if (f.position.z()<.45) return 1;
        if (count==299) {
            const double distance=initialY-f.position.y();
            const double estimate=out.odometry.value().position.x-initialOdom;
            std::cout<<"forward="<<distance<<" estimated="<<estimate<<std::endl;
            if (distance<.5 || std::abs(estimate-distance)>.25) return 1;
        }
        ++count;
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
