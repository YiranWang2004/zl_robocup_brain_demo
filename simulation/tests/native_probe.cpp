#include "native.h"
#include "placement.h"
#include <chrono>
#include <iostream>

int main(int argc,char** argv) try {
    using namespace rcss;
    if (argc!=3) throw std::invalid_argument("usage: native_probe AGENT_PORT FIELD");
    Player player{"Probe",29,1,3};
    const auto field = std::string(argv[2])=="large" ? Field::Large : Field::Middle;
    Native brain(player,"",field);
    Placement placement(player,field,Side::Left);
    Connection conn("127.0.0.1",std::stoi(argv[1]),player);
    unsigned frames=0;
    double ms=0;
    for (int i=0;i<100 && frames<32;++i) {
        std::optional<Image> image;
        auto f=conn.next(image);
        auto step=placement.update(f);
        if (f.body && !step.waiting) {
            if (step.reset) brain.placed(f.body->time);
            brain.sensors(*f.body,f.game);
            if (image) {
                auto start=std::chrono::steady_clock::now();
                if (brain.camera(std::move(*image))) {
                    if (frames>0)
                        ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
                    ++frames;
                }
            }
            auto cmd=brain.decide();
            if (cmd.permission.move || cmd.permission.kick) throw std::runtime_error("motion in Initial");
        }
        conn.reply(nullptr,step.beam);
    }
    auto s=brain.stats();
    std::cout << "native ticks=" << s.ticks << " detections=" << s.detections << " segments=" << s.segments
              << " objects=" << s.objects << " lines=" << s.lines << " ms=" << ms/31 << std::endl;
    return frames==32 && s.ticks==frames && s.detections==frames && s.segments==frames ? 0 : 1;
} catch(const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
