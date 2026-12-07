#include "brain.h"
#include "sim/connection.h"
#include "sim/field.h"
#include "sim/sexpr.h"
#include "sim/timing.h"
#include "sim/z01_bridge.h"
#include <yaml-cpp/yaml.h>
#ifdef Z01_RGBD_VISION
#include "soccer_vision/base/vision_run_log.h"
#include "soccer_vision/vision_node.h"
#endif
#include <cerrno>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <optional>
#include <system_error>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
void install_stop_handlers() {
    struct sigaction action {};
    action.sa_handler = stop;
    sigemptyset(&action.sa_mask);
    // Interrupt a player waiting for the next server frame on Ctrl-C.
    if (sigaction(SIGINT, &action, nullptr) == -1 || sigaction(SIGTERM, &action, nullptr) == -1)
        throw std::system_error(errno, std::generic_category(), "sigaction");
}
struct Args {
    sim::ClientConfig client;
    std::string detection_model, segmentation_model;
    std::string host = "127.0.0.1", assets = Z01_ASSETS_DIR, log, protocol_log, log_dir;
    int port = 60000;
    double speed = 1, duration = 0, kick_at = -1;
    bool no_com = false, team_mode = false;
    std::optional<std::array<double, 3>> command;
};
Args parse(int argc, char **argv) {
    Args a;
    bool explicit_player = false;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        auto next = [&]() {
            if (++i >= argc)
                throw std::runtime_error("missing value for " + k);
            return std::string(argv[i]);
        };
        if (k == "--host")
            a.host = next();
        else if (k == "--port")
            a.port = std::stoi(next());
        else if (k == "--team")
            a.client.team = next();
        else if (k == "--num") {
            a.client.player = std::stoi(next());
            explicit_player = true;
        } else if (k == "--team-mode")
            a.team_mode = true;
        else if (k == "--log-dir")
            a.log_dir = next();
        else if (k == "--team-id")
            a.client.team_id = std::stoi(next());
        else if (k == "--rgbd")
            a.client.rgbd = true;
        else if (k == "--camera-model")
            a.client.camera_model = next();
        else if (k == "--detection-model")
            a.detection_model = std::filesystem::absolute(next()).string();
        else if (k == "--segmentation-model")
            a.segmentation_model = std::filesystem::absolute(next()).string();
        else if (k == "--num-players")
            a.client.players = std::stoi(next());
        else if (k == "--field")
            a.client.field = next();
        else if (k == "--localization")
            a.client.localization = next();
        else if (k == "--assets-dir")
            a.assets = next();
        else if (k == "--models-dir")
            a.client.models = next();
        else if (k == "--sim-speed")
            a.speed = std::stod(next());
        else if (k == "--duration")
            a.duration = std::stod(next());
        else if (k == "--protocol-log")
            a.protocol_log = next();
        else if (k == "--test-kick-at")
            a.kick_at = std::stod(next());
        else if (k == "--telemetry")
            a.log = next();
        else if (k == "--no-com")
            a.no_com = true;
        else if (k == "--test-cmd") {
            std::array<double, 3> v{};
            auto value = next();
            char end;
            if (std::sscanf(value.c_str(), "%lf,%lf,%lf%c", &v[0], &v[1], &v[2], &end) != 3)
                throw std::runtime_error("--test-cmd expects vx,vy,wz");
            a.command = v;
        } else if (k == "--help") {
            std::puts("run_player [--host IP --port 60000 --team NAME --team-id 29]\n  "
                      "--team-mode [--log-dir NEW_DIRECTORY]  run all players in one team\n  "
                      "--num N  run a single player (default: 1)\n  "
                      "--field middle|large --localization truth|measured --num-players 3\n  "
                      "--models-dir PATH --sim-speed FACTOR --duration SECONDS --telemetry CSV\n  "
                      "--rgbd [--detection-model FILE.onnx --segmentation-model FILE.onnx]\n  "
                      "--camera-model /path/to/server/Z01/robot.xml\n  "
                      "--test-cmd vx,vy,wz --test-kick-at SECONDS --no-com");
            std::exit(0);
        } else
            throw std::runtime_error("unknown option: " + k);
    }
    a.client.assets = a.assets;
    if (a.client.rgbd && !a.command) {
#ifndef Z01_RGBD_VISION
        throw std::runtime_error("RGB-D competition requires a build with -DZ01_RGBD_VISION=ON");
#else
        const auto model_dir = std::filesystem::absolute(a.assets) / "src/vision/model";
        if (a.detection_model.empty())
            a.detection_model = (model_dir / "sim_data_det_0126_z01.onnx").string();
        if (a.segmentation_model.empty())
            a.segmentation_model = (model_dir / "sim_data_seg_0126.onnx").string();
        for (const auto &model : {a.detection_model, a.segmentation_model}) {
            if (!std::filesystem::is_regular_file(model) || std::filesystem::path(model).extension() != ".onnx")
                throw std::runtime_error("RGB-D needs an ONNX model at " + model +
                    ". Run git lfs pull to retrieve repository models or pass model paths.");

            constexpr char lfs_marker[] = "version https://git-lfs.github.com/spec/v1";
            std::string header(sizeof(lfs_marker) - 1, '\0');
            std::ifstream weights(model, std::ios::binary);
            if (weights.read(header.data(), header.size()) && header == lfs_marker)
                throw std::runtime_error("RGB-D model is a Git LFS pointer: " + model + ". Run git lfs pull.");
        }
#endif
    }
    if (a.client.models.empty())
        a.client.models = a.assets + "/simulation/.local/motion";
    if (a.client.field != "middle" && a.client.field != "large")
        throw std::runtime_error("field must be middle or large");
    if (a.client.localization != "truth" && a.client.localization != "measured")
        throw std::runtime_error("localization must be truth or measured");
    if (a.client.player < 1 || a.client.player > a.client.players ||
        a.client.players > HL_MAX_NUM_PLAYERS || a.client.players < 1)
        throw std::runtime_error("invalid roster");
    if (a.client.team.empty() || a.client.team.find_first_of("() \t\r\n") != std::string::npos)
        throw std::runtime_error("team must be one S-expression atom");
    if (a.client.team_id < 1 || a.client.team_id > 127 || a.port < 1 || a.port > 65535 ||
        !std::isfinite(a.speed) || a.speed <= 0)
        throw std::runtime_error("invalid ID, port or speed");
    if (!std::isfinite(a.duration) || a.duration < 0 || !std::isfinite(a.kick_at))
        throw std::runtime_error("invalid duration or kick time");
    if (a.command)
        for (double v : *a.command)
            if (!std::isfinite(v))
                throw std::runtime_error("nonfinite test velocity");
    if (a.kick_at >= 0 && !a.command)
        throw std::runtime_error("--test-kick-at requires --test-cmd");
    if (a.team_mode && a.command)
        throw std::runtime_error("--test-cmd requires a single-player client");
    if (a.team_mode && (explicit_player || !a.log.empty() || !a.protocol_log.empty()))
        throw std::runtime_error("--team-mode assigns player numbers and per-player logs");
    if (!a.team_mode && !a.log_dir.empty())
        throw std::runtime_error("--log-dir requires --team-mode");
    return a;
}
void configure(const Args &a, const sim::CameraModel &camera, const FieldDimensions &field) {
    auto &p = rclcpp::ParameterStore::instance();
    p.load_yaml_file(a.assets + "/src/brain/config/config.yaml");
    auto put = [&](const std::string &k, auto v) { p.set(k, rclcpp::ParamValue(v)); };
    put("tree_file_path", a.assets + "/src/brain/behavior_trees/game.xml");
    put("vision_config_path", a.assets + "/src/vision/config/vision.yaml");
    put("vision_config_local_path", std::string(""));
    put("game.team_id", int64_t(a.client.team_id));
    put("game.player_id", int64_t(a.client.player));
    put("game.number_of_players", int64_t(a.client.players));
    put("game.player_role", std::string(a.client.player == 1 ? "goal_keeper" : "striker"));
    put("game.field_type", std::string(a.client.field == "middle" ? "adult_size" : "rcap_large"));
    put("game.agent_mode", false);
    put("robot.robot_name", std::string(""));
    put("robot.odom_factor", 1.0);
    put("enable_com", !a.no_com);
    put("comm.multi_instance", true);
    put("comm.mujoco_local_only", true);
    put("ground_truth.enable_pose", a.client.localization == "truth");
    put("ground_truth.enable_ball", false);
    put("zl_io.topic_ns", std::string("/robot"));
    put("zl_io.cmd_vel_topic", std::string("/cmd_vel"));
    put("zl_io.odom_topic", std::string("/robot/odometry/odom"));
    put("zl_io.odom_convention", std::string("consistent"));
    put("zl_io.goal_line_x", field.length / 2);
    const auto [yaw_min, yaw_max] = camera.yaw_limits();
    const auto [pitch_min, pitch_max] = camera.pitch_limits();
    put("robot.head_yaw_limit_left", yaw_max);
    put("robot.head_yaw_limit_right", yaw_min);
    put("robot.head_pitch_limit_up", camera.optical_pitch(pitch_min));
    put("robot.head_pitch_limit_down", camera.optical_pitch(pitch_max));
    put("zl_io.head_pitch_offset_deg", -camera.optical_pitch(0) * 180.0 / M_PI);
    if (a.client.rgbd) {
        put("detection_model_path", a.detection_model);
        put("segmentation_model_path", a.segmentation_model);
        put("save_data", false);
        put("save_depth", false);
    }
}
int run_player(const Args &args, int argc, char **argv) {
    try {
        install_stop_handlers();
        rclcpp::init(argc, argv);
        const sim::CameraModel camera(args.client.camera_model_path());
        const auto layout = sim::field_layout(args.client.field);
        const auto &fd = layout.dimensions;
        configure(args, camera, fd);
        sim::SimulationClock clock;
        clock.anchor(0);
        rclcpp::set_sim_time_hook([&]() { return rclcpp::Time(clock.now_ns()); });
        auto brain = std::make_shared<Brain>();
        brain->init();
        brain->config->fieldDimensions = fd;
        brain->locator->init(fd, brain->config->get_min_marker_count(), brain->config->get_max_residual());
        brain->locator->fieldMarkers = sim::field_markers(layout);
        brain->publishFieldDimensions();
        brain->config->cameraImageWidth = camera.intrinsics.width;
        brain->config->cameraImageHeight = camera.intrinsics.height;
        const auto vision_config = args.assets + "/src/vision/config/vision.yaml";
        auto config = args.client;
        if (config.rgbd)
            config.color_topic = YAML::LoadFile(vision_config)["camera"]["color_topic"].as<std::string>();
        auto bridge = std::make_shared<sim::Z01Bridge>(brain, config);
#ifdef Z01_RGBD_VISION
        std::optional<soccer_vision::VisionRunLog> vision_log;
#endif
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(brain);
        exec.add_node(bridge);
#ifdef Z01_RGBD_VISION
        std::shared_ptr<soccer_vision::VisionNode> vision;
        if (config.rgbd && !args.command) {
            vision_log.emplace();
            vision = std::make_shared<soccer_vision::VisionNode>("vision_node", *vision_log);
            vision->Init(vision_config, "");
            exec.add_node(vision);
        }
#endif
        sim::Connection conn;
        if (!conn.connect(args.host, args.port, &stopping)) {
            if (stopping)
                return 0;
            throw std::runtime_error("server connection failed");
        }
        if (!conn.send_message("(init Z01 " + args.client.team + " " +
                               std::to_string(args.client.player) + ")"))
            throw std::runtime_error("init send failed");
        sim::TeamSide side(args.client.team);
        sim::BrainTickScheduler ticks(100);
        sim::SimulationPacer pacer(args.speed);
        double first = -1, last = -1;
        bool beamed = false, kicked = false;
        size_t frames = 0, rgbd_frames = 0;
        double last_rgbd = -1;
        std::ofstream telemetry;
        if (!args.log.empty()) {
            telemetry.open(args.log);
            if (!telemetry)
                throw std::runtime_error("cannot open telemetry");
            telemetry << "time,model,roll,pitch,yaw,odom_status,field_x,field_y,ball_visible,ball_"
                         "x,ball_y,localized,game_state,vx,vy,wz,max_joint_velocity,game_phase,set_"
                         "play,own_score,opponent_score,penalized\n";
        }
        std::ofstream protocol;
        if (!args.protocol_log.empty()) {
            protocol.open(args.protocol_log);
            if (!protocol)
                throw std::runtime_error("cannot open protocol log");
        }
        std::string payload;
        while (!stopping && conn.receive_message(payload)) {
            if (protocol)
                protocol << "IN " << payload << '\n';
            const auto message = sim::parse_sexpr(payload);
            auto p = sim::parse_perceptions(message);
            if (!p.has_time) {
                if (payload.find("error") != std::string::npos)
                    throw std::runtime_error(payload);
                continue;
            }
            if (first < 0) {
                first = p.time;
                clock.anchor(p.time);
                std::fprintf(stderr, "[sim] connected team=%s #%d\n", args.client.team.c_str(),
                             args.client.player);
            }
            if (last >= 0 && p.time <= last)
                throw std::runtime_error("non-increasing server time");
            double dt = last < 0 ? .02 : p.time - last;
            last = p.time;
            auto ns = clock.frame_time(p.time);
            clock.set(ns);
            side.apply(p);
            if (args.client.localization == "measured") {
                p.has_pos = false;
                p.torso_pos = {};
            }
            const bool needs_beam = !beamed && p.has_gs && p.game_state == "initial";
            bridge->receive(p, !needs_beam);
            if (config.rgbd) {
                for (const auto &expr : message) {
                    if (expr.tag() != "RGBD") continue;
                    const auto id = sim::rgbd_frame_number(expr);
                    if (!conn.receive_message(payload))
                        throw std::runtime_error("Missing binary RGB-D packet");
                    const auto frame = sim::decode_rgbd(payload, id);
                    if (bridge->publish_rgbd(frame)) {
                        last_rgbd = p.time;
                        if (++rgbd_frames == 1)
                            std::fprintf(stderr, "[rgbd] %dx%d fx=%.3f fy=%.3f cx=%.3f cy=%.3f\n",
                                         frame.width, frame.height, frame.intrinsics[0], frame.intrinsics[1],
                                         frame.intrinsics[2], frame.intrinsics[3]);
                    }
                }
                if (p.time - (last_rgbd < 0 ? first : last_rgbd) > 3)
                    throw std::runtime_error("No synchronized RGB-D frames; check server --rgbd and camera model");
            }
            exec.spin_some();
            if (!args.command && !needs_beam)
                for (auto t : ticks.ticks_for_frame(ns, dt)) {
                    clock.set(t);
                    brain->tick();
                    exec.spin_some();
                }
            else if (args.command)
                bridge->test_command(*args.command);
            if (args.kick_at >= 0 && p.time - first >= args.kick_at && !kicked) {
                bridge->test_kick();
                kicked = true;
            }
            std::string action = bridge->action();
            if (needs_beam) {
                double bx = -fd.length / 2 + .5 + (args.client.player - 1), by = fd.width / 2 + .25;
                // Beam uses a side-relative x/theta and world y in this server.
                if (!side.isLeft())
                    by = -by;
                action =
                    "(beam " + std::to_string(bx) + " " + std::to_string(by) + " -90)" + action;
                beamed = true;
            }
            if (config.rgbd && frames == 0) action = "(rgbd 1 rgb 1)" + action;
            if (protocol)
                protocol << "OUT " << action << '\n';
            pacer.wait_for_frame(p.time);
            if (!conn.send_message(action))
                break;
            if (telemetry) {
                auto &s = bridge->sample();
                auto pose = brain->data->robotPoseToField;
                telemetry << std::setprecision(8) << s.time << ',' << bridge->active_model() << ','
                          << s.euler[0] << ',' << s.euler[1] << ',' << s.euler[2] << ','
                          << bridge->odometry_status() << ',' << pose.x << ',' << pose.y << ','
                          << s.ball_visible << ',' << s.ball[0] << ',' << s.ball[1] << ','
                          << brain->tree->getEntry<bool>("odom_calibrated") << ',' << p.game_state
                          << ',' << s.command[0] << ',' << s.command[1] << ',' << s.command[2]
                          << ','
                          << *std::max_element(
                                 s.dq.begin(), s.dq.end(),
                                 [](double a, double b) { return std::abs(a) < std::abs(b); })
                          << ',' << p.game_phase << ',' << p.set_play << ',' << brain->data->score
                          << ',' << brain->data->oppoScore << ','
                          << brain->tree->getEntry<bool>("gc_is_under_penalty") << '\n';
                if (frames % 50 == 0)
                    telemetry.flush();
            }
            if (++frames % 250 == 0)
                std::fprintf(stderr, "[sim] team=%s #%d t=%.2f model=%s odom=%s\n",
                             args.client.team.c_str(), args.client.player, p.time,
                             bridge->active_model().c_str(), bridge->odometry_status().c_str());
            if (args.duration > 0 && p.time - first >= args.duration)
                break;
        }
        conn.close();
        if (!stopping && frames == 0)
            throw std::runtime_error("server disconnected before the first control frame");
        rclcpp::shutdown();
        std::fprintf(stderr, "[sim] stopped after %zu frames\n", frames);
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "[sim] fatal: %s\n", e.what());
        return 1;
    }
}

std::filesystem::path team_log_directory(const Args &args) {
    namespace fs = std::filesystem;
    if (!args.log_dir.empty()) {
        const fs::path path(args.log_dir);
        if (!fs::create_directories(path))
            throw std::runtime_error("log directory already exists: " + args.log_dir);
        return path;
    }
    const auto parent = fs::path(args.assets) / "simulation/logs";
    fs::create_directories(parent);
    auto path = (parent / ("team-" + std::to_string(args.client.team_id) + "-XXXXXX")).string();
    if (!mkdtemp(path.data()))
        throw std::system_error(errno, std::generic_category(), "create team log directory");
    return path;
}

int run_team(Args args, int argc, char **argv) {
    const auto logs = team_log_directory(args);
    std::fprintf(stderr, "[sim] starting %s (%d players), logs: %s\n", args.client.team.c_str(),
                 args.client.players, logs.c_str());

    sigset_t signals, previous;
    sigemptyset(&signals);
    sigaddset(&signals, SIGINT);
    sigaddset(&signals, SIGTERM);
    sigaddset(&signals, SIGCHLD);
    if (sigprocmask(SIG_BLOCK, &signals, &previous) == -1)
        throw std::system_error(errno, std::generic_category(), "block team signals");

    std::vector<pid_t> children;
    auto stop_children = [&] {
        for (auto child : children)
            kill(child, SIGTERM);
        for (auto child : children)
            while (waitpid(child, nullptr, 0) == -1 && errno == EINTR) {}
    };
    try {
        children.reserve(args.client.players);
        for (int player = 1; player <= args.client.players; ++player) {
            const auto base = logs / ("player-" + std::to_string(player));
            const auto pid = fork(); // Fork before initializing ROS shim or ONNX Runtime.
            if (pid == -1)
                throw std::system_error(errno, std::generic_category(), "fork player");
            if (pid == 0) {
                children.clear();
                const int fd = open((base.string() + ".log").c_str(), O_WRONLY | O_CREAT | O_EXCL,
                                    0644);
                if (fd == -1 || dup2(fd, STDOUT_FILENO) == -1 || dup2(fd, STDERR_FILENO) == -1) {
                    std::perror("open player log");
                    _exit(1);
                }
                if (fd > STDERR_FILENO)
                    close(fd);
                install_stop_handlers();
                sigprocmask(SIG_SETMASK, &previous, nullptr);
                args.client.player = player;
                args.log = base.string() + ".csv";
                std::exit(run_player(args, argc, argv));
            }
            children.push_back(pid);
        }

        while (!children.empty()) {
            const int signal = sigwaitinfo(&signals, nullptr);
            if (signal == SIGINT || signal == SIGTERM) {
                stop_children();
                return 0;
            }
            if (signal == -1) {
                if (errno == EINTR)
                    continue;
                throw std::system_error(errno, std::generic_category(), "wait for team signals");
            }
            for (auto it = children.begin(); it != children.end();) {
                int status;
                const auto child = waitpid(*it, &status, WNOHANG);
                if (child == -1)
                    throw std::system_error(errno, std::generic_category(), "wait for player");
                if (child == 0) {
                    ++it;
                    continue;
                }
                it = children.erase(it);
                if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
                    throw std::runtime_error("a player exited with an error; check " + logs.string());
            }
        }
    } catch (...) {
        stop_children();
        throw;
    }
    return 0;
}
} // namespace

int main(int argc, char **argv) {
    try {
        auto args = parse(argc, argv);
        return args.team_mode ? run_team(std::move(args), argc, argv) : run_player(args, argc, argv);
    } catch (const std::exception &e) {
        std::fprintf(stderr, "[sim] fatal: %s\n", e.what());
        return 1;
    }
}
