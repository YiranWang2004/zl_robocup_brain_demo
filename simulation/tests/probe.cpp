// Disposable protocol probe. No balance controller. Use an isolated test server.
#include "placement.h"
#include <iostream>

int main(int argc, char** argv) try {
    if (argc != 6) throw std::runtime_error("usage: probe AGENT_PORT FIELD COUNT TEAM NUMBER");
    rcss::Player player{argv[4],29,std::stoi(argv[5]),std::stoi(argv[3])};
    const auto field = std::string(argv[2]) == "large" ? rcss::Field::Large : rcss::Field::Middle;
    rcss::Placement placement(player,field,rcss::Side::Left);
    rcss::Connection connection("127.0.0.1",std::stoi(argv[1]),player);
    unsigned cycles=0, images=0, beams=0, resets=0;
    while (cycles<100 || !images) {
        std::optional<rcss::Image> image;
        auto frame=connection.next(image);
        if (frame.body) {
            ++cycles;
            if (image) ++images;
        }
        const auto step = placement.update(frame);
        beams += step.beam.has_value();
        resets += step.reset;
        connection.reply(nullptr,step.beam);
    }
    std::cout << player.team << '-' << player.number
              << (placement.onLeft() ? " left" : " right") << " cycles=" << cycles
              << " beams=" << beams << " resets=" << resets << " rgbd=" << images << '\n';
    return images && beams==1 && resets==1 ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
