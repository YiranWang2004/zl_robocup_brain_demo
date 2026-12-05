#include "sim/perceptions.h"

namespace sim {

namespace {

SeenObject parse_object(const SExpr& node) {
    // node: (<name> (pol <dist> <az> <el>))
    SeenObject o;
    o.name = node.tag();
    if (const SExpr* pol = node.find("pol")) {
        o.distance = pol->num(1);
        o.azimuth = pol->num(2);
        o.elevation = pol->num(3);
    }
    return o;
}

void parse_see(const SExpr& see, Perceptions& p) {
    p.has_see = true;
    for (size_t i = 1; i < see.size(); ++i) {
        const SExpr& child = see.items[i];
        if (!child.isList()) continue;
        // NOTE: "P" is ambiguous. A player is (P (team <t>)(id <n>)(<part> (pol ...))...),
        // while a penalty-point world marker is (P (pol <d> <az> <el>)) -- same class
        // letter, distinguishable only by structure (presence of (team ...)).
        if (child.tag() == "P" && child.find("team") != nullptr) {
            SeenPlayer pl;
            if (const SExpr* t = child.find("team")) pl.team = t->str(1);
            if (const SExpr* id = child.find("id")) pl.id = static_cast<int>(id->num(1));
            for (size_t j = 1; j < child.size(); ++j) {
                const SExpr& g = child.items[j];
                if (!g.isList()) continue;
                const std::string& gt = g.tag();
                if (gt == "team" || gt == "id") continue;
                if (g.find("pol")) pl.parts.push_back(parse_object(g));
            }
            p.players.push_back(std::move(pl));
        } else if (child.find("pol")) {
            // static world objects: B=ball, G=goalpost, L/T/X=line crossings,
            // P=penalty point (see soccer_sim.py _create_world() add_marker()).
            p.objects.push_back(parse_object(child));
        }
    }
}

TeamGameInfo parse_team_info(const SExpr& node) {
    TeamGameInfo team;
    if (const SExpr* n = node.find("n")) team.name = n->str(1);
    if (const SExpr* gk = node.find("gk")) team.goalkeeper = static_cast<int>(gk->num(1));
    if (const SExpr* s = node.find("s")) team.score = static_cast<int>(s->num(1));
    if (const SExpr* ps = node.find("ps")) {
        team.penalty_shot = static_cast<int>(ps->num(1));
        team.single_shots = static_cast<int>(ps->num(2));
    }
    if (const auto* budget = node.find("mb")) team.message_budget = static_cast<int>(budget->num(1));
    for (size_t i = 1; i < node.size(); ++i) {
        const SExpr& child = node.items[i];
        if (!child.isList() || child.tag() != "RI") continue;
        RobotGameInfo robot;
        if (const SExpr* id = child.find("id")) robot.id = static_cast<int>(id->num(1));
        if (const SExpr* penalty = child.find("p")) {
            robot.penalty = penalty->str(1);
            robot.secs_till_unpenalised = static_cast<int>(penalty->num(2));
        }
        if (const SExpr* cautions = child.find("c"))
            robot.cautions = static_cast<int>(cautions->num(1));
        team.players.push_back(std::move(robot));
    }
    return team;
}

}  // namespace

Perceptions parse_perceptions(const std::vector<SExpr>& exprs) {
    Perceptions p;
    for (const SExpr& e : exprs) {
        if (!e.isList()) continue;
        const std::string& tag = e.tag();

        if (tag == "time") {
            if (const SExpr* now = e.find("now")) { p.time = now->num(1); p.has_time = true; }

        } else if (tag == "GS") {
            p.has_gs = true;
            if (const SExpr* gp = e.find("gp")) p.game_phase = gp->str(1);
            if (const SExpr* state = e.find("s")) p.game_state = state->str(1);
            if (const SExpr* sp = e.find("sp")) p.set_play = sp->str(1);
            if (const SExpr* kt = e.find("kt")) p.kicking_team = kt->str(1);
            if (const SExpr* rt = e.find("rt")) p.remaining_time = static_cast<int>(rt->num(1));
            if (const SExpr* st = e.find("st")) p.secondary_time = static_cast<int>(st->num(1));
            p.stopped = e.find("stop") != nullptr;
            size_t team_index = 0;
            for (size_t i = 1; i < e.size() && team_index < p.teams.size(); ++i) {
                const SExpr& child = e.items[i];
                if (child.isList() && child.tag() == "TI")
                    p.teams[team_index++] = parse_team_info(child);
            }

        } else if (tag == "GYR") {
            if (const SExpr* rt = e.find("rt")) {
                p.gyro = {rt->num(1), rt->num(2), rt->num(3)};
                p.has_gyro = true;
            }

        } else if (tag == "ACC") {
            if (const SExpr* a = e.find("a")) {
                p.acc = {a->num(1), a->num(2), a->num(3)};
                p.has_acc = true;
            }

        } else if (tag == "pos") {
            if (const SExpr* pp = e.find("p")) {
                const auto* n=e.find("n");
                if(n && n->str(1)=="torso_pos") {
                    p.torso_pos = {pp->num(1), pp->num(2), pp->num(3)};
                    p.has_pos = true;
                }
            }

        } else if (tag == "quat") {
            if (const SExpr* q = e.find("q")) {
                p.torso_quat = {q->num(1), q->num(2), q->num(3), q->num(4)};
                p.has_quat = true;
            }

        } else if (tag == "HJ") {
            // one joint per HJ node: (HJ (n <joint>)(ax <deg>)(vx <deg/s>))
            std::string name;
            double ax = 0.0, vx = 0.0;
            if (const SExpr* n = e.find("n")) name = n->str(1);
            if (const SExpr* a = e.find("ax")) ax = a->num(1);
            if (const SExpr* v = e.find("vx")) vx = v->num(1);
            if (!name.empty()) {
                p.joint_names.push_back(name);
                p.joint_ax.push_back(ax);
                p.joint_vx.push_back(vx);
            }

        } else if (tag == "See") {
            parse_see(e, p);
        }
    }
    return p;
}

void TeamSide::apply(Perceptions& p) {
    if (p.has_gs) {
        const bool home = p.teams[0].name == team_name_;
        const bool away = p.teams[1].name == team_name_;
        if (home || away) {
            // The server starts home on the left, then switches sides at the
            // start of second half, first extra half and second extra half.
            const bool home_left = p.game_phase == "first_half" ||
                                   p.game_phase == "first_extra_half";
            is_left_ = home ? home_left : !home_left;
            known_ = true;
        }
    }
    if (is_left_) return;  // left team already matches the server frame

    if (p.has_pos) {
        p.torso_pos[0] = -p.torso_pos[0];
        p.torso_pos[1] = -p.torso_pos[1];
    }
    if (p.has_quat) {
        // premultiply by Rz(180 deg), i.e. (w,x,y,z) = (0,0,0,1):
        //   (qw, qx, qy, qz) -> (-qz, -qy, qx, qw)
        const auto q = p.torso_quat;
        p.torso_quat = {-q[3], -q[2], q[1], q[0]};
    }
}

}  // namespace sim
