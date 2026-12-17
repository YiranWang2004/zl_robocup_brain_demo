#include "native.h"
#include "camera.h"
#include "motion.h"
#include "brain.h"
#include <soccer_vision/vision_node.h>
#include <soccer_vision/base/vision_run_log.h>
#include <atomic>
#include <filesystem>

namespace rcss {
namespace {
using namespace robot_interfaces::msg;
using RosImage = sensor_msgs::msg::Image;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using Detections = vision_interface::msg::Detections;
using Segments = vision_interface::msg::LineSegments;
using Nav = yesense_interface::msg::NavAll;

// The shim uses zero as an invalid stamp. Keep a single epoch for every
// sensor, the delayed RGB-D frames, the behavior tree and the UDP threads.
int64_t stamp(double t) { return 100000000000LL + std::llround(t * 1e9); }
std::atomic<int64_t> clockNs{stamp(0)};

void setup(const Player& player, const std::string& role, const std::string& fieldType) {
    rclcpp::init(0,nullptr);
    clockNs = stamp(0);
    rclcpp::set_sim_time_hook([] { return rclcpp::Time(clockNs.load()); });
    auto& p = rclcpp::ParameterStore::instance();
    const std::string root = Z01_ASSETS_DIR "/src/";
    p.load_yaml_file(root+"brain/config/config.yaml");
    p.set("game.team_id", int64_t(player.id));
    p.set("game.player_id", int64_t(player.number));
    p.set("game.number_of_players", int64_t(player.count));
    p.set("game.player_role", role.empty() ? std::string(player.number==1 ? "goal_keeper" : "striker") : role);
    p.set("game.field_type", fieldType);
    p.set("game.agent_mode", false);
    p.set("zl_io.odom_convention",std::string("consistent"));
    p.set("zl_io.consistent_odom_scale",1.0);
    p.set("comm.multi_instance", true);
    p.set("comm.mujoco_local_only", true);
    p.set("ground_truth.enable_pose", false);
    p.set("ground_truth.enable_ball", false);
    p.set("tree_file_path", root+"brain/behavior_trees/game.xml");
    p.set("vision_config_path", root+"vision/config/vision.yaml");
    p.set("save_data",false);
    p.set("save_depth",false);
    auto model = [&](std::string file) {
#ifdef Z01_SIM_TRT
        const auto path = (std::filesystem::path(Z01_ENGINE_DIR) /
                           std::filesystem::path(file).replace_extension(".engine")).string();
        if (!std::filesystem::is_regular_file(path) || std::filesystem::file_size(path)<1024)
            throw std::runtime_error("missing engine " + path + ", run bash simulation/scripts/prepare_sim_gpu.sh");
#else
        const auto path = Z01_ASSETS_DIR "/simulation/model/"+file;
        if (!std::filesystem::exists(path) || std::filesystem::file_size(path)<1024)
            throw std::runtime_error("missing model " + path + ", run bash simulation/scripts/setup_sim.sh");
#endif
        return path;
    };
    p.set("detection_model_path", model("det_261130_v8sp2.onnx"));
    p.set("segmentation_model_path", model("seg_261112.onnx"));
}
} // namespace

struct Native::Graph : rclcpp::Node {
    soccer_vision::VisionRunLog log;
    std::shared_ptr<soccer_vision::VisionNode> vision;
    std::shared_ptr<Brain> brain;
    rclcpp::executors::SingleThreadedExecutor executor;
    Command output;
    VisionStats count;
    ExposureHistory exposures;
    bool newImage = false;
    std::vector<std::shared_ptr<void>> subscriptions;
    static constexpr auto cameraNs = "/camera/camera/";
    rclcpp::Publisher<RobotState>::SharedPtr state = create_publisher<RobotState>("/robot/state",1);
    rclcpp::Publisher<RlManagerStatus>::SharedPtr status = create_publisher<RlManagerStatus>(
        "/robot/rl_manager/status",1);
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr recovery =
        create_publisher<std_msgs::msg::UInt8MultiArray>("/robot/recovery_state",1);
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry =
        create_publisher<nav_msgs::msg::Odometry>("/robot/odometry/odom",1);
    rclcpp::Publisher<JointStates>::SharedPtr joints = create_publisher<JointStates>("/robot/driver/joint_states",1);
    rclcpp::Publisher<Nav>::SharedPtr nav = create_publisher<Nav>("/robot/imu/nav_all",1);
    rclcpp::Publisher<PoseStamped>::SharedPtr pose = create_publisher<PoseStamped>("/robot/head_to_base",1);
    rclcpp::Publisher<RosImage>::SharedPtr depth = create_publisher<RosImage>(
        std::string(cameraNs)+"aligned_depth_to_color/image_raw",1);
    rclcpp::Publisher<RosImage>::SharedPtr color = create_publisher<RosImage>(
        std::string(cameraNs)+"color/image_raw",1);

    template<class T, class Fn> void watch(const std::string& topic, Fn callback) {
        subscriptions.push_back(create_subscription<T>(topic,1,callback));
    }
    Graph() : Node("rcss") {
        vision = std::make_shared<soccer_vision::VisionNode>("vision_node",log);
        vision->Init(Z01_ASSETS_DIR "/src/vision/config/vision.yaml","");
        brain = std::make_shared<Brain>();
        brain->init();
        watch<Detections>("/soccer/detection",[this](const Detections& m) {
            ++count.detections;
            count.objects += m.detected_objects.size();
        });
        watch<Segments>("/soccer/line_segments",[this](const Segments& m) {
            ++count.segments;
            count.lines += m.coordinates.size()/4;
        });
        watch<geometry_msgs::msg::Twist>("/cmd_vel",
            [this](const geometry_msgs::msg::Twist& v) { output.velocity = v; });
        watch<HeadControl>("/robot/external/head_control",[this](const HeadControl& h) { output.head = h; });
        watch<RobotIntent>("/robot/input/intent",[this](const RobotIntent& i) { output.intents.push_back(i); });
        watch<robot_interfaces::msg::Ball>("/soccer/ball_robot",
            [this](const robot_interfaces::msg::Ball& b) { output.ball = b; });
        watch<geometry_msgs::msg::Point>("/soccer/goal_destination_robot",
            [this](const geometry_msgs::msg::Point& p) { output.destination = p; });
        watch<geometry_msgs::msg::Vector3>("/soccer/goal_normal_robot",
            [this](const geometry_msgs::msg::Vector3& v) { output.normal = v; });
    }
    ~Graph() override {
        brain->communication.reset();
        brain.reset();
        vision.reset();
    }
};

Native::Native(const Player& player, const std::string& role, Field field) {
    setup(player,role,field==Field::Large ? "rcap_large" : "adult_size");
    graph = std::make_unique<Graph>();
}
Native::~Native() {
    graph.reset();
    rclcpp::set_sim_time_hook({});
    rclcpp::shutdown();
}
VisionStats Native::stats() const { return graph->count; }

void Native::feedback(const MotionResult& result) {
    auto& g = *graph;
    RobotState state;
    state.header.stamp = rclcpp::Time(stamp(result.sampleTime));
    state.active_rl_model = result.active;
    state.state = result.damped ? RobotState::STATE_DAMP :
                  result.preparing ? RobotState::STATE_DO_READY : RobotState::STATE_RL_ACTIVE;
    state.state_name = result.damped ? "DAMP" : result.preparing ? "DO_READY" : "RL_ACTIVE";
    g.state->publish(state);

    std_msgs::msg::UInt8MultiArray recovery;
    recovery.data = {static_cast<uint8_t>(result.recovery),1,0};
    g.recovery->publish(recovery);
    RlManagerStatus status;
    status.header = state.header;
    status.online = status.model_loaded = status.model_ready = status.imu_ready = true;
    status.inference_active = state.state == RobotState::STATE_RL_ACTIVE;
    status.ankle_in_series = result.active == "z01_amp_recovery";
    status.active_model = result.active;
    status.policy_backend = "onnx";
    g.status->publish(status);
    if (result.odometry) {
        nav_msgs::msg::Odometry msg;
        msg.header = state.header;
        msg.header.frame_id = "odom";
        msg.child_frame_id = "torso_link";
        msg.pose.pose = *result.odometry;
        g.odometry->publish(msg);
    }
    g.executor.spin_some();
}

void Native::sensors(const Body& b, const GameControl& game) {
    clockNs = stamp(b.time);
    auto& g = *graph;
    g.exposures.push(b);
    g.brain->gameControlCallback(game);
    JointStates joints;
    joints.header.stamp = g.now();
    for (size_t i=0;i<names.size();++i) {
        auto& j = joints.states.emplace_back();
        j.joint_name = names[i];
        j.position = b.joints[i].q;
        j.velocity = b.joints[i].dq;
    }
    g.joints->publish(joints);
    Nav imu;
    const auto rot = b.orientation.toRotationMatrix();
    constexpr double deg = 180./M_PI;
    imu.euler.roll = deg*std::atan2(rot(2,1),rot(2,2));
    imu.euler.pitch = deg*std::atan2(-rot(2,0),std::hypot(rot(2,1),rot(2,2)));
    imu.euler.yaw = deg*std::atan2(rot(1,0),rot(0,0));
    imu.quat.q0=b.orientation.w(); imu.quat.q1=b.orientation.x();
    imu.quat.q2=b.orientation.y(); imu.quat.q3=b.orientation.z();
    imu.acc.x=b.accel.x(); imu.acc.y=b.accel.y(); imu.acc.z=b.accel.z();
    imu.gyro.x=b.gyro.x()*deg; imu.gyro.y=b.gyro.y()*deg; imu.gyro.z=b.gyro.z()*deg;
    g.nav->publish(imu);
    g.executor.spin_some();
}

void Native::placed(double t) {
    auto& g = *graph;
    auto& brain = *g.brain;
    auto& data = *brain.data;
    clockNs = stamp(t);
    g.exposures.clear();
    g.output = {};
    g.newImage = false;
    // Keep the native tree and UDP sessions. Invalidate measurements from
    // the previous location, never seed the locator from the beam target.
    for (const char* key : {"odom_calibrated","ball_location_known","ball_est_valid",
                            "tm_ball_pos_hint","tm_ball_pos_reliable","ball_out","ball_self_suspect"})
        brain.tree->setEntry<bool>(key,false);
    data.robotPoseToOdom = {};
    data.odomToField = {};
    data.robotPoseToField = {};
    data.camToRobotValid = false;
    data.lastSuccessfulLocalizeTime = g.now();
    data.ballDetected = false;
    data.ball = {};
    data.tmBall = {};
    data.setMarkings({});
    data.setObstacles({});
    data.setRobots({});
    data.setGoalposts({});
    data.setFieldLines({});
    brain.ballEstimator.reset();
    brain.ballObservationFilter.reset();
    std::lock_guard<std::mutex> lock(brain.localBallOdomMutex);
    brain.localBallOdom = {};
}

bool Native::camera(Image im) {
    auto& g = *graph;
    if (g.newImage) throw std::logic_error("multiple cameras in one cycle");
    if (im.depthScale != .001f) throw std::runtime_error("expected RCSS depth in millimetres");
    PoseStamped transform;
    transform.header.stamp = rclcpp::Time(stamp(im.capture));
    transform.header.frame_id = "base_link";
    // No CameraInfo publisher. Both native nodes keep vision.yaml intrinsics.
    const auto* exposure = g.exposures.at(im.capture);
    if (!exposure) return false;
    transform.pose = opticalPose(*exposure);
    g.pose->publish(transform);
    auto frame = [&](Bytes& data, const char* encoding, int stride) {
        auto msg = std::make_unique<RosImage>();
        msg->header.stamp = transform.header.stamp;
        msg->header.frame_id = "camera_color_optical_frame";
        msg->height = im.height;
        msg->width = im.width;
        msg->step = stride * im.width;
        msg->encoding = encoding;
        msg->data = std::move(data);
        return msg;
    };
    const auto before = g.count;
    g.depth->publish(frame(im.depth,"16UC1",2));
    g.color->publish(frame(im.rgb,"rgb8",3));
    g.executor.spin_some();
    if (g.count.detections != before.detections+1 || g.count.segments != before.segments+1)
        throw std::runtime_error("expected one Detections and one LineSegments for RGB-D exposure");
    g.newImage = true;
    return true;
}

Command Native::decide() {
    auto& g = *graph;
    if (g.newImage) {
        g.brain->tick();
        ++g.count.ticks;
        g.newImage = false;
    } else g.brain->client->tick();
    g.executor.spin_some();
    g.output.permission = g.brain->client->matchMotionPermission();
    if (!g.output.permission.move) g.output.velocity = {};
    // Mirror the runtime's last-value subscriptions. Only intents are events.
    Command result = g.output;
    g.output.intents.clear();
    return result;
}
} // namespace rcss
