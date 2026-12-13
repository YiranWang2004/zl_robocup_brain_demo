#include "motion.h"
#include <utility>
#include <csignal>
#include <fcntl.h>
#include <iomanip>
#include <poll.h>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <sys/wait.h>
#include <unistd.h>

namespace rcss {
namespace {
struct Pipe {
    int fds[2];
    Pipe() {
        if (pipe2(fds,O_CLOEXEC)) throw std::system_error(errno,std::generic_category(),"motion pipe");
    }
    ~Pipe(){ for (int fd:fds) if (fd>=0) close(fd); }
};
void requireOK(int e) {
    if (e) throw std::system_error(e,std::generic_category(),"spawn motion worker");
}
}

Motion::Motion(const std::string& root) {
    Pipe request, reply;
    std::vector<std::string> args{"python3","-B","-u",Z01_ASSETS_DIR "/simulation/motion/worker.py",root};
    for (auto name:names) args.emplace_back(name);
    std::vector<char*> cmd;
    for (auto& a:args) cmd.push_back(a.data());
    cmd.push_back(nullptr);
    std::signal(SIGPIPE,SIG_IGN);
    posix_spawn_file_actions_t actions;
    requireOK(posix_spawn_file_actions_init(&actions));
    try {
        requireOK(posix_spawn_file_actions_adddup2(&actions,request.fds[0],STDIN_FILENO));
        requireOK(posix_spawn_file_actions_adddup2(&actions,reply.fds[1],STDOUT_FILENO));
        requireOK(posix_spawnp(&pid,cmd.front(),&actions,nullptr,cmd.data(),environ));
    } catch (...) {
        posix_spawn_file_actions_destroy(&actions);
        throw;
    }
    posix_spawn_file_actions_destroy(&actions);
    input=std::exchange(request.fds[1],-1);
    output=std::exchange(reply.fds[0],-1);
    close(std::exchange(reply.fds[1],-1));
    close(std::exchange(request.fds[0],-1));
    try {
        if (readLine()!="READY") throw std::runtime_error("invalid worker handshake");
    } catch (...) { stop(); throw; }
}
Motion::~Motion() { stop(); }

void Motion::stop() {
    close(input);
    close(output);
    if (pid<=0) return;
    for (int i=0;i<100;++i) {
        const auto child=waitpid(pid,nullptr,WNOHANG);
        if (child==pid || (child<0 && errno==ECHILD)) return;
        usleep(10000);
    }
    kill(pid,SIGKILL);
    while (waitpid(pid,nullptr,0)<0 && errno==EINTR) {}
}

std::string Motion::readLine() {
    std::string line;
    pollfd p{output,POLLIN,0};
    while (line.size()<16384) {
        const auto ready=poll(&p,1,60000);
        if (ready<0 && errno==EINTR) continue;
        if (ready<=0) throw std::runtime_error("no response from motion worker");
        char buf[4096];
        const auto n=read(output,buf,sizeof(buf));
        if (n<0 && errno==EINTR) continue;
        if (n<=0) throw std::runtime_error("motion worker stopped");
        line.append(buf,n);
        if (line.back()=='\n') {
            line.pop_back();
            return line;
        }
    }
    throw std::runtime_error("oversized motion response");
}

MotionResult Motion::step(const Body& b,const Command& c,bool prepare,bool reset) {
    std::string action="-";
    for (const auto& msg:c.intents) {
        if (msg.intent_type=="model" && msg.command=="switch_model") action=msg.action;
        if (msg.intent_type=="status") action=msg.command;
    }
    const auto& v=c.velocity;
    const auto& q=b.orientation;
    std::ostringstream line;
    line.imbue(std::locale::classic());
    line<<std::setprecision(16)<<action<<' '<<reset<<' '<<prepare<<' '<<c.permission.move
        <<' '<<c.permission.kick<<' '<<c.permission.recover
        <<' '<<v.linear.x<<' '<<v.linear.y<<' '<<v.angular.z;
    if (c.head) {
        if (c.head->is_relative) throw std::runtime_error("expected absolute head angles");
        line<<" 1 "<<c.head->yaw*M_PI/180.<<' '<<c.head->pitch*M_PI/180.;
    } else line<<" 0 0 0";
    if (c.ball) {
        const auto& s=c.ball->header.stamp;
        line<<' '<<s.sec+s.nanosec*1e-9<<' '<<c.ball->x<<' '<<c.ball->y<<' '<<c.ball->confidence;
    } else line<<" 0 0 0 0";
    if (c.destination && c.normal) {
        const auto& d=*c.destination;
        const auto& n=*c.normal;
        line<<" 1 "<<d.x<<' '<<d.y<<' '<<d.z<<' '<<n.x<<' '<<n.y<<' '<<n.z;
    } else line<<" 0 0 0 0 0 0 0";
    line<<' '<<q.w()<<' '<<q.x()<<' '<<q.y()<<' '<<q.z();
    for (const auto& vec : {b.gyro,b.accel}) line<<' '<<vec.x()<<' '<<vec.y()<<' '<<vec.z();
    for (const auto& j:b.joints) line<<' '<<j.q<<' '<<j.dq;
    const std::string data=line.str()+"\n";
    for (size_t i=0;i<data.size();) {
        const auto n=write(input,data.data()+i,data.size()-i);
        if (n<0 && errno==EINTR) continue;
        if (n<=0) throw std::system_error(errno,std::generic_category(),"motion request");
        i+=n;
    }

    MotionResult result;
    result.sampleTime=b.time;
    result.preparing=prepare;
    std::istringstream reply(readLine());
    reply.imbue(std::locale::classic());
    bool valid=false;
    reply>>result.active>>result.recovery>>result.damped>>valid;
    if (valid) {
        auto& pose=result.odometry.emplace();
        auto& r=pose.orientation;
        reply>>pose.position.x>>pose.position.y>>r.x>>r.y>>r.z>>r.w;
    }
    for (auto& m:result.motors) reply>>m.q>>m.dq>>m.kp>>m.kd>>m.tau;
    if (!reply || result.recovery<0 || result.recovery>3 || !(reply>>std::ws).eof())
        throw std::runtime_error("invalid motion result");
    return result;
}
} // namespace rcss
