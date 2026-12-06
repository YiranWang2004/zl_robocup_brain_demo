#pragma once
// Typed representation of one cycle of rcssservermj perceptions, parsed from
// the S-expression message the server sends each step.
#include <array>
#include <string>
#include <vector>

#include "sim/sexpr.h"

namespace sim {

// A polar detection in the camera frame: distance (m), azimuth & elevation (deg).
struct SeenObject {
    std::string name;
    double distance = 0.0;
    double azimuth = 0.0;      // degrees
    double elevation = 0.0;    // degrees
};

struct SeenPlayer {
    std::string team;
    int id = 0;
    std::vector<SeenObject> parts;   // per body-part polar detections
};

struct RobotGameInfo {
    int id = 0;
    std::string penalty;
    int secs_till_unpenalised = 0;
    int cautions = 0;
};

struct TeamGameInfo {
    std::string name;
    int goalkeeper = 1;
    int score = 0;
    int penalty_shot = 0;
    int single_shots = 0;
    int message_budget = 0;
    std::vector<RobotGameInfo> players;
};

struct Perceptions {
    // --- time & game state ---
    bool has_time = false;
    double time = 0.0;                 // sim time (s)

    bool has_gs = false;
    std::string game_phase;             // first_half, second_half, ...
    std::string game_state;             // initial, ready, set, playing, finished
    std::string set_play;               // empty or official SetPlay value
    std::string kicking_team;           // empty or team name
    int remaining_time = 0;
    int secondary_time = 0;
    std::array<TeamGameInfo, 2> teams;   // official protocol: home, away
    bool stopped = false;

    // --- IMU (torso) ---
    bool has_gyro = false;
    std::array<double, 3> gyro{{0, 0, 0}};     // deg/s
    bool has_acc = false;
    std::array<double, 3> acc{{0, 0, 0}};      // m/s^2

    // --- ground-truth pose (torso site) ---
    bool has_pos = false;
    std::array<double, 3> torso_pos{{0, 0, 0}};        // m (field frame)
    bool has_quat = false;
    std::array<double, 4> torso_quat{{1, 0, 0, 0}};    // (qw, qx, qy, qz)

    // --- joints (degrees) ---
    std::vector<std::string> joint_names;
    std::vector<double> joint_ax;      // position, deg
    std::vector<double> joint_vx;      // velocity, deg/s

    // --- vision ---
    bool has_see = false;
    std::vector<SeenObject> objects;   // static world objects (ball, goals, flags)
    std::vector<SeenPlayer> players;
};

// Parse a full message (already split into top-level expressions).
Perceptions parse_perceptions(const std::vector<SExpr>& exprs);

// Maps the server's absolute field frame onto the team-relative frame the
// unchanged robocup_demo brain assumes: own goal at -x, attacking +x. The two
// teams' field frames differ by a 180 deg rotation about the field centre, so a
// right-side (+x) robot negates (x, y) and adds 180 deg of yaw. After this every
// robot believes it plays the -x half, which is what the behaviour tree and the
// locator's enter-field priors are written against. Mirrors piplus-mujocosim
// Physical_PiPlus's world_parser ("flips 180 deg considering team side").
//
// NOTE: a 180 deg rotation, NOT a mirror -- it preserves handedness, so left/right
// relationships stay physically correct. Only field-frame quantities are
// rewritten; gyro / accelerometer / joints / vision are body- or camera-relative
// and must NOT be touched.
class TeamSide {
public:
    explicit TeamSide(std::string team_name) : team_name_(std::move(team_name)) {}

    // Resolve our current side from the official home/away team order and game
    // phase, then rewrite p's absolute pose into the team-relative frame.
    void apply(Perceptions& p);

    bool isLeft() const { return is_left_; }
    bool known() const { return known_; }

private:
    std::string team_name_;
    bool is_left_ = true;   // assume left until the GameState says otherwise
    bool known_ = false;
};

}  // namespace sim
