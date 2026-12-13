#include "protocol.h"
#include "RoboCupGameControlData.h"

#include <algorithm>
#include <arpa/inet.h>
#include <bitset>
#include <charconv>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <memory>
#include <netdb.h>
#include <netinet/tcp.h>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace rcss {
namespace {
constexpr double rad = M_PI / 180.;
constexpr size_t maxPacket = 64 * 1024 * 1024;

void check(bool valid, const std::string& error) {
    if (!valid) throw std::runtime_error("RCSS: " + error);
}
struct Expr {
    std::string_view key;
    std::vector<std::string_view> args;
    std::vector<Expr> children;
    const Expr* find(std::string_view name) const {
        const Expr* result = nullptr;
        for (const auto& child : children) if (child.key == name) {
            if (result) throw std::runtime_error("duplicate " + std::string(name));
            result = &child;
        }
        return result;
    }
    const Expr& require(std::string_view name) const {
        const auto* e = find(name);
        if (!e) throw std::runtime_error("missing " + std::string(name));
        return *e;
    }
    std::string_view arg(size_t i = 0) const {
        if (i >= args.size()) throw std::runtime_error("missing value in " + std::string(key));
        return args[i];
    }
    template<class T = double> T number(size_t i = 0) const {
        const auto s = arg(i);
        T v{};
        const auto result = std::from_chars(s.begin(), s.end(), v);
        check(result.ec == std::errc{} && result.ptr == s.end() && std::isfinite(v),
              "invalid number in " + std::string(key));
        return v;
    }
    Eigen::Vector3d xyz() const {
        check(args.size() == 3, "expected 3-vector");
        return {number(),number(1),number(2)};
    }
};
class Parser {
    std::string_view input;
    size_t tokens = 0;
    void space() {
        while (!input.empty() && std::isspace(static_cast<unsigned char>(input.front())))
            input.remove_prefix(1);
    }
    std::string_view atom() {
        const auto n = input.find_first_of("() \r\t\n");
        check(n != 0 && n != input.npos && ++tokens <= 65536, "invalid S-expression atom");
        const auto s = input.substr(0,n);
        input.remove_prefix(n);
        space();
        return s;
    }
    Expr expression(int depth) {
        check(depth < 32 && !input.empty() && input.front() == '(', "invalid S-expression");
        input.remove_prefix(1);
        space();
        Expr result{atom(),{},{}};
        while (!input.empty() && input.front() != ')') {
            if (input.front() == '(') result.children.push_back(expression(depth + 1));
            else result.args.push_back(atom());
        }
        check(!input.empty(), "unclosed expression");
        input.remove_prefix(1);
        space();
        return result;
    }
public:
    explicit Parser(std::string_view text) : input(text) {}
    Expr parse() {
        Expr root{};
        space();
        while (!input.empty()) root.children.push_back(expression(0));
        check(!root.children.empty() && !root.find("error"), "empty frame or server error");
        return root;
    }
};

void decodeGame(Frame& f, const Expr& gs, const Player& p) {
    auto& g = f.game;
    g.header = {'R','G','m','e'};
    g.version = 20;
    g.players_per_team = p.count;
    g.packet_number = static_cast<uint8_t>((std::llround(f.body->time * 1000) + 19) / 20);
    f.phase = gs.require("gp").arg();
    g.first_half = f.phase == "first_half" || f.phase == "first_extra_half";
    if (f.phase == "penalty_shootout") g.game_phase = 1;
    else if (f.phase == "first_extra_half" || f.phase == "second_extra_half") g.game_phase = 2;
    else check(f.phase == "first_half" || f.phase == "second_half", "invalid phase");
    g.stopped = gs.find("stop") != nullptr;
    constexpr std::string_view states[] = {"initial","ready","set","playing","finished"};
    g.state = std::find(std::begin(states), std::end(states), gs.require("s").arg()) - states;
    check(g.state < std::size(states), "unknown game state");
    if (const auto* sp = gs.find("sp")) {
        constexpr std::string_view plays[] = {"none","direct_free_kick","indirect_free_kick",
            "penalty_kick","throw_in","goal_kick","corner_kick"};
        if (sp->arg() != "kick_off")
            g.set_play = std::find(std::begin(plays), std::end(plays), sp->arg()) - plays;
        check(g.set_play < std::size(plays), "unknown set play");
    }
    g.signed_secs_remaining = gs.require("rt").number<int16_t>();
    if (const auto* st = gs.find("st")) g.signed_secondary_time = st->number<int16_t>();
    g.secs_remaining = std::max<int>(0,g.signed_secs_remaining);
    g.secondary_time = std::max<int>(0,g.signed_secondary_time);
    g.kick_off_team = DROPBALL;
    size_t teams = 0, matches = 0;
    for (const auto& ti : gs.children) if (ti.key == "TI") {
        check(teams < 2, "too many teams");
        const auto name = ti.require("n").arg();
        const bool own = name == p.team;
        if (own) { f.home = teams == 0; ++matches; }
        auto& t = g.teams[teams++];
        // RCSS carries names, no numeric opponent ID. Brain only compares with self.
        t.team_number = own ? p.id : (p.id == 1 ? 2 : 1);
        if (auto* kt = gs.find("kt"); kt && kt->arg() == name) g.kick_off_team = t.team_number;
        t.score = ti.require("s").number<uint8_t>();
        const int keeper = ti.require("gk").number<int>();
        if (auto* mb = ti.find("mb")) t.message_budget = mb->number<uint16_t>();
        if (auto* ps = ti.find("ps")) {
            t.penalty_shot = ps->number<uint8_t>();
            t.single_shots = ps->number<uint16_t>(1);
        }
        t.players.resize(HL_MAX_NUM_PLAYERS);
        for (auto& robot : t.players) robot.penalty = PENALTY_SUBSTITUTE;
        std::bitset<HL_MAX_NUM_PLAYERS> seen;
        for (const auto& ri : ti.children) if (ri.key == "RI") {
            int n = ri.require("id").number<int>();
            check(n >= 1 && n <= HL_MAX_NUM_PLAYERS && !seen[n-1], "invalid player ID");
            seen.set(n-1);
            auto& r = t.players[n-1];
            r.goal_keeper = n == keeper;
            r.penalty = PENALTY_NONE;
            if (auto* c = ri.find("c")) r.yellow_card_count = c->number<uint8_t>();
            if (auto* pen = ri.find("p")) {
                const auto reason = pen->arg();
                if (own && n == p.number) f.penalty = reason;
                r.red_card_count = reason == "sent_off";
                r.penalty = r.red_card_count || reason == "substitute" ? PENALTY_SUBSTITUTE :
                            reason == "none" ? PENALTY_NONE : PENALTY_MANUAL;
                r.secs_till_unpenalised = std::clamp(pen->number<int>(1),0,255);
            }
        }
        if (own) check(seen.test(p.number-1), "player missing from roster");
    }
    check(teams == 2 && matches == 1, "missing/ambiguous team");
}

template<class T> T little(const Bytes& b, size_t at) {
    static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Z01 Linux target must be little endian");
    T v;
    std::memcpy(&v, b.data()+at, sizeof(v));
    check(std::isfinite(v), "non-finite image header");
    return v;
}
void transfer(int fd, void* buffer, size_t count, bool writing) {
    auto* ptr = static_cast<uint8_t*>(buffer);
    while (count) {
        const auto n = writing ? send(fd,ptr,count,MSG_NOSIGNAL) : recv(fd,ptr,count,0);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) throw std::system_error(errno,std::generic_category(),writing ? "send" : "recv");
        check(n > 0, "unexpected disconnect");
        count -= n;
        ptr += n;
    }
}
} // namespace

Frame decodeFrame(std::string_view text, const Player& player) {
    const Expr root = Parser(text).parse();
    Frame f{};
    if (const auto* ann = root.find("RGBD")) {
        check(ann->require("n").arg() == "rgbd", "unexpected camera");
        f.imageId = ann->require("f").number<uint32_t>();
    }
    const auto* time = root.find("time");
    if (!time) return f;
    Body& b = f.body.emplace();
    b.time = time->require("now").number();
    check(b.time >= 0 && b.time < 2e9, "invalid simulation time");
    decodeGame(f,root.require("GS"),player);
    b.gyro = root.require("GYR").require("rt").xyz() * rad;
    b.accel = root.require("ACC").require("a").xyz();
    f.position = root.require("pos").require("p").xyz();
    const auto& q = root.require("quat").require("q");
    b.orientation = {q.number(),q.number(1),q.number(2),q.number(3)};
    check(q.args.size() == 4 && b.orientation.norm() > 1e-8 &&
          std::isfinite(b.orientation.norm()), "invalid quaternion");
    b.orientation.normalize();
    std::bitset<names.size()> seen;
    for (const auto& hj : root.children) if (hj.key == "HJ") {
        const auto name = hj.require("n").arg();
        check(name.substr(0,2) == "q_", "invalid joint name");
        const size_t i = std::find(names.begin(),names.end(),name.substr(2)) - names.begin();
        check(i < names.size() && !seen[i], "unknown/duplicate " + std::string(name));
        seen.set(i);
        b.joints[i] = {hj.require("ax").number()*rad, hj.require("vx").number()*rad};
    }
    check(seen.all(), "incomplete Z01 joint feedback");
    return f;
}

Image decodeImage(const Bytes& packet, uint32_t announcedId) {
    check(packet.size() >= 60 && std::memcmp(packet.data(),"RGBD",4) == 0 &&
          packet[4] == 1 && packet[5] == 3, "expected RGB-D v1 RGB + depth");
    check(little<uint16_t>(packet,6) == 60 && little<uint32_t>(packet,52) == 4 &&
          std::memcmp(packet.data()+56,"rgbd",4) == 0, "invalid camera header");
    Image im{little<uint32_t>(packet,16), little<double>(packet,8),
             little<uint16_t>(packet,20),little<uint16_t>(packet,22),
             little<float>(packet,24),little<float>(packet,28),
             little<float>(packet,32),little<float>(packet,36),little<float>(packet,40),{},{}};
    check(im.id == announcedId && im.capture >= 0 && im.fx > 0 && im.fy > 0 && im.depthScale > 0,
          "invalid frame ID or camera geometry");
    const size_t pixels = size_t(im.width) * im.height;
    check(pixels && packet.size() == 60 + pixels*5 && little<uint32_t>(packet,44) == pixels*3 &&
          little<uint32_t>(packet,48) == pixels*2, "invalid RGB-D plane sizes");
    const auto depth = packet.begin()+60+pixels*3;
    im.rgb.assign(packet.begin()+60,depth);
    im.depth.assign(depth,packet.end());
    return im;
}

std::string response(const Motors* motors, bool subscribe, std::optional<Beam> beam) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10);
    if (subscribe) out << "(rgbd 1 rgb 1)";
    if (beam) out << "(beam " << beam->x << ' ' << beam->y << ' ' << beam->yawDegrees << ')';
    if (motors) for (size_t i=0;i<names.size();++i) {
        const auto& m = (*motors)[i];
        out << '(' << names[i];
        for (double value : {m.q/rad,m.dq/rad,m.kp,m.kd,m.tau}) {
            check(std::isfinite(value), "non-finite motor command");
            out << ' ' << value;
        }
        out << ')';
    }
    return out.str()+"(syn)";
}

Bytes receivePacket(int fd) {
    uint32_t header;
    transfer(fd,&header,4,false);
    size_t n = ntohl(header);
    check(n && n <= maxPacket, "invalid packet length");
    Bytes bytes(n);
    transfer(fd,bytes.data(),n,false);
    return bytes;
}
void sendPacket(int fd, std::string_view text) {
    check(!text.empty() && text.size() <= maxPacket, "invalid outbound packet length");
    uint32_t header = htonl(text.size());
    transfer(fd,&header,4,true);
    transfer(fd,const_cast<char*>(text.data()),text.size(),true);
}

Connection::Connection(const std::string& host, int port, const Player& p, int timeoutSeconds) : player(p) {
    check(p.number >= 1 && p.number <= p.count && (p.count == 3 || p.count == 5) &&
          p.id > 0 && p.id < DROPBALL && port > 0 && port <= 65535, "invalid identity/port");
    check(!p.team.empty() && p.team.find_first_not_of(
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string::npos,
        "invalid team name");
    check(timeoutSeconds >= 0, "invalid TCP timeout");
    if (!timeoutSeconds) timeoutSeconds = p.count==5 ? 60 : 10;
    addrinfo hints{}, *addresses{};
    hints.ai_socktype = SOCK_STREAM;
    int rc = getaddrinfo(host.c_str(),std::to_string(port).c_str(),&hints,&addresses);
    if (rc) throw std::runtime_error(gai_strerror(rc));
    std::unique_ptr<addrinfo,decltype(&freeaddrinfo)> guard(addresses,freeaddrinfo);
    for (auto* a=addresses;a;a=a->ai_next) {
        fd = socket(a->ai_family,SOCK_STREAM|SOCK_CLOEXEC,0);
        if (fd < 0) continue;
        timeval timeout{timeoutSeconds,0};
        int one = 1;
        if (!setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout)) &&
            !setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout)) &&
            !setsockopt(fd,IPPROTO_TCP,TCP_NODELAY,&one,sizeof(one)) &&
            !connect(fd,a->ai_addr,a->ai_addrlen)) break;
        close(fd); fd = -1;
    }
    if (fd < 0) throw std::system_error(errno,std::generic_category(),"connect "+host);
    try { sendPacket(fd,"(init Z01 "+p.team+" "+std::to_string(p.number)+")"); }
    catch (...) { close(fd); throw; }
}
Connection::~Connection() { close(fd); }

Frame Connection::next(std::optional<Image>& image) {
    const auto bytes = receivePacket(fd);
    auto f = decodeFrame({reinterpret_cast<const char*>(bytes.data()),bytes.size()},player);
    image.reset();
    if (f.imageId) {
        image = decodeImage(receivePacket(fd),*f.imageId);
        check(image->capture > lastCapture, "non-increasing exposure time");
        lastCapture = image->capture;
    }
    if (f.body) {
        const auto t = f.body->time;
        check(t > lastTime, "non-increasing simulation time");
        if (image) check(image->capture <= t + .010001, "future exposure");
        if (image || lastImageAt < 0) lastImageAt = t;
        check(t-lastImageAt < 2., "no camera for 2 simulation seconds (server --rgbd required)");
        lastTime = t;
    }
    return f;
}
void Connection::reply(const Motors* motors, std::optional<Beam> beam) {
    sendPacket(fd,response(motors,subscribe,beam));
    subscribe = false;
}
} // namespace rcss
