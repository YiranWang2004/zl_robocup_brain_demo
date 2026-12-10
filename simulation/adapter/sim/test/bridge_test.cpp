#include "sim/sexpr.h"
#include "sim/z01_bridge.h"
#include <cassert>
#include <cmath>
#include <filesystem>
#include <limits>

// Exercise the transport boundary without running the Brain behavior tree or physics.
int main(int argc, char **argv) {
    assert(argc == 3);
    rclcpp::init(argc, argv);
    int64_t ns = 946684800000000000LL;
    rclcpp::set_sim_time_hook([&]() { return rclcpp::Time(ns); });
    auto brain = std::make_shared<Brain>();
    brain->config = std::make_shared<BrainConfig>(brain.get());
    brain->data = std::make_shared<BrainData>();
    auto observer = std::make_shared<rclcpp::Node>("bridge_test");
    std::vector<std::string> order;
    nav_msgs::msg::Odometry odom;
    geometry_msgs::msg::Pose2D truth;
    robot_interfaces::msg::RobotState driver_state;
    std_msgs::msg::UInt8MultiArray recovery;
    auto driver_sub = observer->create_subscription<robot_interfaces::msg::RobotState>(
        "/robot/state", 10, [&](const robot_interfaces::msg::RobotState &msg) { driver_state = msg; });
    auto recovery_sub = observer->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "/robot/recovery_state", 10, [&](const std_msgs::msg::UInt8MultiArray &msg) { recovery = msg; });
    auto os = observer->create_subscription<nav_msgs::msg::Odometry>("/robot/odometry/odom", 10,
                                                                     [&](const nav_msgs::msg::Odometry &m) {
                                                                         odom = m;
                                                                         order.push_back("odom");
                                                                     });
    auto ts = observer->create_subscription<geometry_msgs::msg::Pose2D>(
        "/soccer/ground_truth_pose", 10, [&](const geometry_msgs::msg::Pose2D &m) {
            truth = m;
            order.push_back("truth");
        });
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(observer);
    sim::Z01Motion reference(argv[2], argv[1]);
    sim::Perceptions p;
    p.has_time = p.has_quat = p.has_gyro = p.has_pos = true;
    p.torso_pos = {std::numeric_limits<double>::quiet_NaN(), 1e99, -1e99};
    p.torso_quat = {std::sqrt(.5), 0, 0, std::sqrt(.5)};
    for (size_t i = 0; i < 29; ++i) {
        p.joint_names.push_back("q_" + sim::z01_joints[i]);
        p.joint_ax.push_back(reference.reference()[i].q * 180 / M_PI);
        p.joint_vx.push_back(0);
    }
    sim::ClientConfig cfg;
    cfg.models = argv[1];
    cfg.assets = argv[2];
    cfg.localization = "measured";
    if (!std::filesystem::exists(cfg.camera_model_path()))
        cfg.camera_model = (std::filesystem::path(cfg.assets).parent_path() /
                            "rcssservermj/src/rcsssmj/resources/robots/Z01/robot.xml").string();
    {
        auto bridge = std::make_shared<sim::Z01Bridge>(brain, cfg);
        exec.add_node(bridge);
        auto intents = observer->create_publisher<robot_interfaces::msg::RobotIntent>("/robot/input/intent", 10);
        bridge->test_command({0, 0, 0});
        bridge->receive(p, false);
        exec.spin_some();
        assert(order.empty());
        // Away team is beamed through 180 degrees before the odom origin is captured.
        p.torso_quat = {std::sqrt(.5), 0, 0, -std::sqrt(.5)};
        p.time = .02;
        ns += 20000000;
        bridge->receive(p);
        exec.spin_some();
        assert(order.size() == 1 && order.back() == "odom");
        assert(std::abs(odom.pose.pose.orientation.z) < 1e-12);
        assert(odom.pose.pose.position.x == 0 && odom.pose.pose.position.y == 0);
        for (int i = 0; i < 55; ++i) {
            p.time += .02;
            ns += 20000000;
            bridge->receive(p);
            exec.spin_some();
        }
        assert(bridge->odometry_status() == "OK");
        assert(std::isfinite(odom.pose.pose.position.x));
        assert(std::find(order.begin(), order.end(), "truth") == order.end());
        // No timestep-specific PD adaptation is allowed in the motor command.
        auto actions = sim::parse_sexpr(bridge->action());
        assert(actions.size() == 30);
        for (size_t i = 0; i < 29; ++i) {
            assert(actions[i].tag() == sim::z01_joints[i]);
            assert(std::abs(actions[i].num(3) - reference.reference()[i].kp) < 1e-7);
            assert(std::abs(actions[i].num(4) - reference.reference()[i].kd) < 1e-7);
        }
        auto head = observer->create_publisher<robot_interfaces::msg::HeadControl>(
            "/robot/external/head_control", 10);
        robot_interfaces::msg::HeadControl head_request;
        head_request.yaw = 30.;
        head_request.pitch = 10.;
        head_request.is_relative = false;
        p.joint_ax[27] = 12.;
        p.joint_ax[28] = 4.;
        p.time += .02;
        ns += 20000000;
        bridge->receive(p);
        head->publish(head_request);
        exec.spin_some();
        actions = sim::parse_sexpr(bridge->action());
        assert(actions.size() == 33);
        for (size_t i = 0; i < 3; ++i) {
            const auto &step = actions[29 + i];
            assert(step.tag() == "motor_at");
            assert(std::abs(step.num(1) - .005 * (i + 1)) < 1e-7);
            const auto *yaw = step.find("head_yaw");
            const auto *pitch = step.find("head_pitch");
            assert(yaw && pitch);
            assert(std::abs(yaw->num(1) - (12. + .6 * (i + 1))) < 1e-5);
            assert(std::abs(pitch->num(1) - (4. + .2 * (i + 1))) < 1e-5);
            assert(yaw->num(3) == 20. && yaw->num(4) == 2.);
        }
        const double walking_head_target = actions[27].num(1);
        p.time += .02;
        ns += 20000000;
        bridge->receive(p);
        bridge->test_kick();
        assert(bridge->active_model() == "t4_kicking");
        actions = sim::parse_sexpr(bridge->action());
        assert(actions.size() == 30);
        assert(actions[27].num(1) == walking_head_target);
        assert(actions[27].num(4) == reference.reference()[27].kd);
        p.torso_quat = {std::cos(.6), std::sin(.6), 0, 0};
        p.time += .1;
        ns += 100000000;
        bridge->receive(p);
        exec.spin_some();
        p.time += .1;
        ns += 100000000;
        bridge->receive(p);
        exec.spin_some();
        assert(bridge->active_model() == "z01_pa_walk");
        // Brain's manual stop guard should only see DAMP for an explicit stop.
        assert(driver_state.state_name == "READY");
        assert(recovery.data.size() == 3 && recovery.data[0] == 2);
        assert(sim::parse_sexpr(bridge->action())[0].num(3) == 0.);
        robot_interfaces::msg::RobotIntent walk;
        walk.intent_type = "status";
        walk.command = "walk";
        intents->publish(walk);
        exec.spin_some();
        assert(bridge->active_model() == "z01_amp_recovery");
        assert(sim::parse_sexpr(bridge->action()).size() == 30);
        walk.command = "damp";
        intents->publish(walk);
        exec.spin_some();
        p.time += .02;
        ns += 20000000;
        bridge->receive(p);
        exec.spin_some();
        assert(driver_state.state_name == "DAMP");
        assert(sim::parse_sexpr(bridge->action())[0].num(3) == 0.);
    }
    cfg.localization = "truth";
    order.clear();
    p.time = 0;
    p.torso_quat = {1, 0, 0, 0};
    p.torso_pos = {1, 2, .83};
    {
        auto bridge = std::make_shared<sim::Z01Bridge>(brain, cfg);
        bridge->receive(p, false);
        exec.spin_some();
        assert(order.empty());
        p.time = .02;
        ns += 20000000;
        bridge->receive(p);
        exec.spin_some();
        assert(order == std::vector<std::string>({"odom", "truth"}));
        assert(truth.x == 1 && truth.y == 2 && truth.theta == 0);
    }

    cfg.rgbd = true;
    cfg.color_topic = "/camera/test/color";
    {
        auto bridge = std::make_shared<sim::Z01Bridge>(brain, cfg);
        geometry_msgs::msg::PoseStamped pose;
        sensor_msgs::msg::Image color, depth;
        sensor_msgs::msg::CameraInfo info;
        auto head = observer->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/robot/head_to_base", 5, [&](const geometry_msgs::msg::PoseStamped &m) { pose = m; });
        auto rgb = observer->create_subscription<sensor_msgs::msg::Image>(
            cfg.color_topic, 5, [&](const sensor_msgs::msg::Image &m) { color = m; });
        auto registered_depth = observer->create_subscription<sensor_msgs::msg::Image>(
            brain->config->get_depth_image_topic(), 5, [&](const sensor_msgs::msg::Image &m) { depth = m; });
        auto intrinsics = observer->create_subscription<sensor_msgs::msg::CameraInfo>(
            brain->config->get_image_camera_info_topic(), 5, [&](const sensor_msgs::msg::CameraInfo &m) { info = m; });
        const std::string pixels(12, '\x12'), ranges(8, '\x01');
        sim::RgbdFrame frame{2, 2, {2., 3., .5, .75}, p.time, .002, pixels, ranges};
        const auto capture_stamp = ns;
        bridge->receive(p);
        const double first_pitch = p.joint_ax[28];
        p.joint_ax[28] += 15.;
        p.time += .04;
        ns += 40000000;
        bridge->receive(p);
        assert(bridge->publish_rgbd(frame));
        exec.spin_some();
        assert(rclcpp::Time(pose.header.stamp).nanoseconds() == capture_stamp);
        assert(rclcpp::Time(info.header.stamp).nanoseconds() == capture_stamp);
        assert(rclcpp::Time(color.header.stamp).nanoseconds() == capture_stamp);
        assert(rclcpp::Time(depth.header.stamp).nanoseconds() == capture_stamp);
        assert(info.k[0] == 2. && info.k[4] == 3. && info.k[5] == .75);
        assert(color.encoding == "rgb8" && color.step == 6 && color.data.size() == 12);
        assert(depth.encoding == "16UC1" && depth.step == 4 && depth.data.size() == 8);
        assert(depth.data[0] == 2 && depth.data[1] == 2); // 257 counts * 2 mm
        const double pitch = first_pitch * M_PI / 180.;
        assert(std::abs(pose.pose.position.z - (.379 - .065162 * std::sin(pitch)
                                                + .0934945 * std::cos(pitch))) < 1e-8);
        frame.capture_time += 1.;
        assert(!bridge->publish_rgbd(frame));
    }
    rclcpp::shutdown();
}
