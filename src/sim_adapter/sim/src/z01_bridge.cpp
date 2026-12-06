#include "sim/z01_bridge.h"
#include "sim/game_controller.h"
#include "robot_common/ankle_transform.hpp"
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
namespace sim {
namespace {
constexpr double rad = M_PI / 180.;
Eigen::Matrix3d rz(double a) {
    return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}
Eigen::Vector3d optical_ray(double azimuth, double elevation) {
    const double az = azimuth * rad, el = elevation * rad;
    return {-std::cos(el) * std::sin(az), -std::sin(el), std::cos(el) * std::cos(az)};
}

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
} // namespace
std::string ClientConfig::camera_model_path() const {
    if (!camera_model.empty()) return camera_model;
    return (std::filesystem::absolute(assets).parent_path() /
            "dancer-rcssservermj/src/rcsssmj/resources/robots/Z01/robot.xml").string();
}
Z01Bridge::Z01Bridge(std::shared_ptr<Brain> b, ClientConfig c)
    : Node("z01_sim_bridge"), brain_(std::move(b)), config_(std::move(c)),
      camera_(config_.camera_model_path()), motion_(config_.assets, config_.models) {
    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 5, [this](const geometry_msgs::msg::Twist &m) {
            command_ = {m.linear.x, m.linear.y, m.angular.z};
        });
    intent_sub_ = create_subscription<robot_interfaces::msg::RobotIntent>(
        "/robot/input/intent", 10,
        [this](const robot_interfaces::msg::RobotIntent &m) { intent(m); });
    head_sub_ = create_subscription<robot_interfaces::msg::HeadControl>(
        "/robot/external/head_control", 10, [this](const robot_interfaces::msg::HeadControl &m) {
            const auto [yaw_min, yaw_max] = camera_.yaw_limits();
            const auto [pitch_min, pitch_max] = camera_.pitch_limits();
            head_target_ = {
                std::clamp(m.yaw * rad + (m.is_relative ? sample_.q[27] : 0), yaw_min, yaw_max),
                std::clamp(m.pitch * rad + (m.is_relative ? sample_.q[28] : 0), pitch_min, pitch_max)};
        });
    state_pub_ = create_publisher<robot_interfaces::msg::RobotState>("/robot/state", 5);
    joints_pub_ =
        create_publisher<robot_interfaces::msg::JointStates>("/robot/driver/joint_states", 5);
    imu_pub_ = create_publisher<yesense_interface::msg::NavAll>("/robot/imu/nav_all", 5);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/robot/odometry/odom", 5);
    recovery_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>("/robot/recovery_state", 5);
    rl_pub_ =
        create_publisher<robot_interfaces::msg::RlManagerStatus>("/robot/rl_manager/status", 5);
    intent_pub_ = create_publisher<robot_interfaces::msg::RobotIntent>(
        "/robot/router/active_intent", rclcpp::QoS(1).transient_local());
    truth_pub_ = create_publisher<geometry_msgs::msg::Pose2D>("/soccer/ground_truth_pose", 5);
    head_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/robot/head_to_base", 5);
    color_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        brain_->config->get_image_camera_info_topic(), 5);
    if (config_.rgbd) {
        const auto qos = rclcpp::SensorDataQoS();
        color_pub_ = create_publisher<sensor_msgs::msg::Image>(config_.color_topic, qos);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>(brain_->config->get_depth_image_topic(), qos);
        depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            brain_->config->get_depth_camera_info_topic(), qos);
    }

    vision_pub_ = create_publisher<vision_interface::msg::Detections>("/soccer/detection", 5);
    const auto topic = [this](const char *parameter, const char *fallback) {
        return brain_->get_parameter_or<std::string>(parameter, fallback);
    };
    ball_pub_ = create_publisher<vision_interface::msg::Ball>(
        topic("zl_io.ball_in_topic", "/soccer/ball"), 10);
    ball_sub_ = create_subscription<robot_interfaces::msg::Ball>(
        topic("zl_io.ball_out_topic", "/soccer/ball_robot"), 10,
        [this](const robot_interfaces::msg::Ball &ball) {
            sample_.ball = {ball.x, ball.y};
            sample_.ball_stamp_ns = rclcpp::Time(ball.header.stamp).nanoseconds();
            sample_.ball_confidence = ball.confidence;
            sample_.ball_visible = ball.confidence > 0;
        });
    goal_sub_ = create_subscription<geometry_msgs::msg::Point>(
        topic("zl_io.goal_dest_topic", "/soccer/goal_destination_robot"), 10,
        [this](const geometry_msgs::msg::Point &goal) {
            sample_.goal = std::array<double, 3>{goal.x, goal.y, goal.z};
        });
    goal_normal_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
        topic("zl_io.goal_normal_topic", "/soccer/goal_normal_robot"), 10,
        [this](const geometry_msgs::msg::Vector3 &normal) {
            sample_.normal = std::array<double, 3>{normal.x, normal.y, normal.z};
        });
    active_intent_.source = "api";
    active_intent_.priority = 50;
    state_ = 4;
}
void Z01Bridge::switch_policy(Motion motion) {
    if (active_ == motion) return;
    active_ = motion;
    reset_policy_ = true;
    std::fprintf(stderr, "[motion] t=%.2f model=%s\n", sample_.time, motion_name(motion));
}
void Z01Bridge::intent(const robot_interfaces::msg::RobotIntent &m) {
    active_intent_ = m;
    if (m.intent_type == "status") {
        if (m.command == "damp") {
            state_ = 11;
            command_ = {};
            switch_policy(Motion::walk);
        } else if (m.command == "reinit")
            state_ = 2;
        else if (m.command == "ready")
            state_ = 4;
        else if (m.command == "walk") {
            state_ = 6;
            if (has_fallen_ && active_ != Motion::recovery) {
                switch_policy(Motion::recovery);
                recovery_start_ = sample_.time;
                recovered_since_ = -1;
            } else if (active_ != Motion::recovery) {
                switch_policy(Motion::walk);
            }
        }
    } else if (m.intent_type == "reset")
        state_ = 2;
    else if (m.intent_type == "model" && m.command == "switch_model") {
        if (m.action == "t4_kicking" && active_ != Motion::recovery && !has_fallen_) {
            switch_policy(Motion::kick);
            state_ = 6;
        } else if (m.action == "z01_pa_walk" && active_ != Motion::recovery)
            switch_policy(Motion::walk);
    }
    intent_pub_->publish(active_intent_);
}
void Z01Bridge::test_kick() {
    switch_policy(Motion::kick);
    state_ = 6;
}
void Z01Bridge::publish_status() {
    robot_interfaces::msg::RobotState state;
    state.header.stamp = now();
    state.state = state_;
    state.state_name = state_ == 6 ? "RL_ACTIVE" : state_ == 11 ? "DAMP" : "READY";
    state.active_mode = "rl";
    state.active_rl_model = motion_name(active_);
    state_pub_->publish(state);
    robot_interfaces::msg::RlManagerStatus rl;
    rl.header.stamp = now();
    rl.online = rl.model_loaded = rl.model_ready = rl.imu_ready = true;
    rl.inference_active = state_ == 6;
    rl.active_model = motion_name(active_);
    rl.model_type = "onnx";
    rl.ankle_in_series = active_ == Motion::recovery;
    rl.inference_frequency_hz = 50;
    rl_pub_->publish(rl);
    std_msgs::msg::UInt8MultiArray recovery;
    const bool recovering = active_ == Motion::recovery;
    recovery.data = {uint8_t(recovering ? 3 : has_fallen_ ? 2 : fallen_since_ >= 0 ? 1 : 0),
                     1, uint8_t(!recovering && has_fallen_ ? 1 : 8)};
    recovery_pub_->publish(recovery);
    active_intent_.header.stamp = now();
    intent_pub_->publish(active_intent_);
}
void Z01Bridge::receive(const Perceptions &p, bool accept_localization) {
    if (!p.has_time || !p.has_quat || !p.has_gyro)
        throw std::runtime_error("missing time/IMU feedback");
    sample_.time = p.time;
    if (first_time_ < 0)
        first_time_ = p.time;
    std::map<std::string, size_t> index;
    for (size_t i = 0; i < p.joint_names.size(); ++i)
        index[p.joint_names[i]] = i;
    robot_interfaces::msg::JointStates js;
    js.header.stamp = now();
    for (size_t i = 0; i < 29; ++i) {
        auto it = index.find("q_" + z01_joints[i]);
        if (it == index.end())
            throw std::runtime_error("missing Z01 joint: " + z01_joints[i]);
        sample_.q[i] = p.joint_ax.at(it->second) * rad;
        sample_.dq[i] = p.joint_vx.at(it->second) * rad;
        robot_interfaces::msg::JointState j;
        j.joint_name = z01_joints[i];
        j.position = sample_.q[i];
        j.velocity = sample_.dq[i];
        j.enabled = true;
        js.states.push_back(j);
    }
    joints_pub_->publish(js);
    Eigen::Quaterniond q(p.torso_quat[0], p.torso_quat[1], p.torso_quat[2], p.torso_quat[3]);
    if (!std::isfinite(q.norm()) || q.norm() < .9 || q.norm() > 1.1)
        throw std::runtime_error("invalid IMU quaternion");
    q.normalize();
    rotation_ = q.toRotationMatrix();
    sample_.quat = {q.w(), q.x(), q.y(), q.z()};
    sample_.euler = {std::atan2(rotation_(2, 1), rotation_(2, 2)),
                     std::asin(std::clamp(-rotation_(2, 0), -1., 1.)),
                     std::atan2(rotation_(1, 0), rotation_(0, 0))};
    yesense_interface::msg::NavAll imu;
    imu.quat.q0 = q.w();
    imu.quat.q1 = q.x();
    imu.quat.q2 = q.y();
    imu.quat.q3 = q.z();
    imu.euler.roll = sample_.euler[0] / rad;
    imu.euler.pitch = sample_.euler[1] / rad;
    imu.euler.yaw = sample_.euler[2] / rad;
    for (int i = 0; i < 3; ++i)
        sample_.gyro[i] = p.gyro[i] * rad;
    imu.gyro.x = p.gyro[0];
    imu.gyro.y = p.gyro[1];
    imu.gyro.z = p.gyro[2];
    imu.acc.x = p.acc[0];
    imu.acc.y = p.acc[1];
    imu.acc.z = p.acc[2];
    imu_pub_->publish(imu);
    const auto tilt = (rz(-sample_.euler[2]) * rotation_).eval();
    optical_to_base_ = camera_.optical_to_base(sample_.q[27], sample_.q[28], tilt);
    geometry_msgs::msg::PoseStamped hp;
    hp.header.stamp = now();
    hp.header.frame_id = "base_link";
    hp.pose.position.x = optical_to_base_.translation().x();
    hp.pose.position.y = optical_to_base_.translation().y();
    hp.pose.position.z = optical_to_base_.translation().z();
    const Eigen::Quaterniond cq(optical_to_base_.linear());
    hp.pose.orientation.w = cq.w();
    hp.pose.orientation.x = cq.x();
    hp.pose.orientation.y = cq.y();
    hp.pose.orientation.z = cq.z();
    if (config_.rgbd) {
        if (accept_localization) camera_history_.push_back({p.time, hp});
        while (!camera_history_.empty() && p.time - camera_history_.front().server_time > 5.0)
            camera_history_.pop_front();
    } else {
        head_pose_pub_->publish(hp);
        if (!published_calibration_.width) {
            auto header = hp.header;
            header.frame_id = "camera_optical_frame";
            publish_camera_info(camera_.intrinsics, header);
        }
    }
    if (p.has_gs)
        publish_game(p);
    if (p.has_see && accept_localization && !config_.rgbd)
        publish_vision(p);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now();
    odom.header.frame_id = "odom";
    odom.child_frame_id = "torso";
    bool publish_odom = false;
    if (!accept_localization) {
        // The first INITIAL response will beam; do not capture its pre-beam yaw origin.
    } else if (config_.localization == "truth") {
        if (!p.has_pos)
            throw std::runtime_error("truth localization requires existing torso_pos sensor");
        if (!truth_origin_) {
            truth_origin_ = true;
            truth_x0_ = p.torso_pos[0];
            truth_y0_ = p.torso_pos[1];
            yaw_origin_ = sample_.euler[2];
        }
        double dx = p.torso_pos[0] - truth_x0_, dy = p.torso_pos[1] - truth_y0_;
        odom.pose.pose.position.x = std::cos(yaw_origin_) * dx + std::sin(yaw_origin_) * dy;
        odom.pose.pose.position.y = -std::sin(yaw_origin_) * dx + std::cos(yaw_origin_) * dy;
        double yaw = wrap(sample_.euler[2] - yaw_origin_);
        odom.pose.pose.orientation.w = std::cos(yaw / 2);
        odom.pose.pose.orientation.z = std::sin(yaw / 2);
        publish_odom = true;

    } else {
        // No use of p.torso_pos, including initialization and beam recovery.
        odometry_ = motion_.odometry(active_, sample_, state_ == 6);
        odom.pose.pose.position.x = odometry_.position[0];
        odom.pose.pose.position.y = odometry_.position[1];
        odom.pose.pose.orientation.x = odometry_.orientation[0];
        odom.pose.pose.orientation.y = odometry_.orientation[1];
        odom.pose.pose.orientation.z = odometry_.orientation[2];
        odom.pose.pose.orientation.w = odometry_.orientation[3];
        publish_odom = odometry_.status == "OK" || odometry_.status == "INITIALIZING";
    }
    if (publish_odom)
        odom_pub_->publish(odom);
    // Calibrate against this frame's odometry, not the previous queued callback.
    if (config_.localization == "truth" && accept_localization) {
        geometry_msgs::msg::Pose2D pose;
        pose.x = p.torso_pos[0];
        pose.y = p.torso_pos[1];
        pose.theta = sample_.euler[2];
        truth_pub_->publish(pose);
    }
    // Expose the simulated driver state and wait for the normal Brain recovery intent.
    bool fallen = rotation_(2, 2) < .6 || std::abs(sample_.euler[0]) > M_PI / 4 ||
                  std::abs(sample_.euler[1]) > M_PI / 4;
    if (fallen) {
        if (fallen_since_ < 0)
            fallen_since_ = p.time;
    } else
        fallen_since_ = -1;
    if (active_ != Motion::recovery && fallen_since_ >= 0 && p.time - fallen_since_ >= .06 &&
        p.time - first_time_ > 1 && !has_fallen_) {
        has_fallen_ = true;
        state_ = 11;
        switch_policy(Motion::walk);
    }
    if (active_ == Motion::recovery) {
        if (rotation_(2, 2) > .8) {
            if (recovered_since_ < 0)
                recovered_since_ = p.time;
        } else
            recovered_since_ = -1;
        if (p.time - recovery_start_ > 1 && recovered_since_ >= 0 &&
            p.time - recovered_since_ >= .3) {
            switch_policy(Motion::walk);
            fallen_since_ = -1;
            has_fallen_ = false;
        }
    }
    publish_status();
}
void Z01Bridge::publish_camera_info(const CameraIntrinsics &k, const std_msgs::msg::Header &header)
{
    sensor_msgs::msg::CameraInfo info;
    info.header = header;
    info.width = k.width;
    info.height = k.height;
    info.distortion_model = "plumb_bob";
    info.k = {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {k.fx, 0, k.cx, 0, 0, k.fy, k.cy, 0, 0, 0, 1, 0};
    color_info_pub_->publish(info);
    if (depth_info_pub_) depth_info_pub_->publish(info);
    published_calibration_ = k;
}

bool Z01Bridge::publish_rgbd(const RgbdFrame &frame)
{
    if (camera_history_.empty()) return false;
    const auto pose = std::min_element(camera_history_.begin(), camera_history_.end(),
        [&](const CameraPose &a, const CameraPose &b) {
            return std::abs(a.server_time - frame.capture_time) <
                   std::abs(b.server_time - frame.capture_time);
        });
    // The text clock is truncated to centiseconds, unlike the binary image time.
    if (std::abs(pose->server_time - frame.capture_time) > .011) return false;

    head_pose_pub_->publish(pose->pose);
    auto header = pose->pose.header;
    header.frame_id = "camera_optical_frame";
    const auto &v = frame.intrinsics;
    const auto &k = published_calibration_;
    if (k.width != frame.width || k.height != frame.height ||
        k.fx != v[0] || k.fy != v[1] || k.cx != v[2] || k.cy != v[3])
        publish_camera_info({frame.width, frame.height, v[0], v[1], v[2], v[3]}, header);

    sensor_msgs::msg::Image depth;
    depth.header = header;
    depth.width = frame.width;
    depth.height = frame.height;
    depth.encoding = "16UC1";
    depth.step = frame.width * 2;
    depth.data.assign(frame.depth.begin(), frame.depth.end());
    if (std::abs(frame.depth_scale - .001) > 1e-8) {
        for (size_t i = 0; i < depth.data.size(); i += 2) {
            const unsigned raw = depth.data[i] | (unsigned(depth.data[i + 1]) << 8);
            const unsigned mm = std::lround(std::clamp(raw * frame.depth_scale * 1000., 0., 65535.));
            depth.data[i] = mm & 255;
            depth.data[i + 1] = mm >> 8;
        }
    }
    depth_pub_->publish(std::make_unique<sensor_msgs::msg::Image>(std::move(depth)));

    sensor_msgs::msg::Image color;
    color.header = header;
    color.width = frame.width;
    color.height = frame.height;
    color.encoding = "rgb8";
    color.step = frame.width * 3;
    color.data.assign(frame.rgb.begin(), frame.rgb.end());
    color_pub_->publish(std::make_unique<sensor_msgs::msg::Image>(std::move(color)));
    return true;
}

void Z01Bridge::publish_vision(const Perceptions &p) {
    vision_interface::msg::Detections det;
    det.header.stamp = now();
    const SeenObject *ball = nullptr;
    for (const auto &object : p.objects)
        if ((object.name == "B" || object.name == "ball") && object.distance > 0 &&
            (!ball || object.distance < ball->distance))
            ball = &object;
    auto add = [&](const SeenObject &o, const std::string &label, double confidence = 100.) {
        const Eigen::Vector3d optical = o.distance * optical_ray(o.azimuth, o.elevation);
        if (optical.z() <= 0) return;
        const auto v = optical_to_base_ * optical;
        vision_interface::msg::DetectedObject d;
        d.label = label;
        d.confidence = confidence;
        d.position_projection = {float(v.x()), float(v.y())};
        d.position = {float(v.x()), float(v.y()), float(v.z())};
        const auto pixel = camera_.intrinsics.project(optical);
        if (!pixel.allFinite() || pixel.x() < -.5 || pixel.x() >= camera_.intrinsics.width - .5 ||
            pixel.y() < -.5 || pixel.y() >= camera_.intrinsics.height - .5) return;
        d.xmin = std::max(0L, std::lround(pixel.x() - 5));
        d.xmax = std::min(long(camera_.intrinsics.width - 1), std::lround(pixel.x() + 5));
        d.ymin = std::max(0L, std::lround(pixel.y() - 5));
        d.ymax = std::min(long(camera_.intrinsics.height - 1), std::lround(pixel.y() + 5));
        det.detected_objects.push_back(d);
    };
    vision_interface::msg::Ball ball_message;
    ball_message.header = det.header;
    if (ball) {
        add(*ball, "Ball");
        if (!det.detected_objects.empty()) {
            const auto &position = det.detected_objects.back().position_projection;
            ball_message.x = position[0];
            ball_message.y = position[1];
            ball_message.confidence = 100;
        }
    }
    ball_pub_->publish(ball_message);
    for (auto &o : p.objects) {
        std::string label;
        if (o.name == "G")
            label = "Goalpost";
        else if (o.name == "L")
            label = "LCross";
        else if (o.name == "T")
            label = "TCross";
        else if (o.name == "X")
            label = "XCross";
        else if (o.name == "P")
            label = "PenaltyPoint";
        else
            continue;
        add(o, label);
    }
    for (auto &pl : p.players)
        if (!pl.parts.empty()) {
            const auto &o =
                *std::min_element(pl.parts.begin(), pl.parts.end(),
                                  [](auto &a, auto &b) { return a.distance < b.distance; });
            add(o, "Opponent");
        }
    // Same pixel order and ground-plane intersection as VisionNode.
    const auto &k = camera_.intrinsics;
    const auto &origin = optical_to_base_.translation();
    const double camera_height = brain_->config->get_base_height_m() + origin.z();
    for (const auto &uv : std::array<Eigen::Vector2d, 5>{
             {{0, 0}, {k.width - 1., 0}, {k.width - 1., k.height - 1.},
              {0, k.height - 1.}, {k.width / 2., k.height / 2.}}}) {
        const Eigen::Vector3d ray = optical_to_base_.linear() *
            Eigen::Vector3d((uv.x() - k.cx) / k.fx, (uv.y() - k.cy) / k.fy, 1.);
        const double dz = std::copysign(std::max(std::abs(ray.z()), 1e-6), ray.z());
        const double t = -camera_height / dz;
        det.corner_pos.push_back(origin.x() + t * ray.x());
        det.corner_pos.push_back(origin.y() + t * ray.y());
    }
    vision_pub_->publish(det);
}
void Z01Bridge::publish_game(const Perceptions &p) {
    const auto msg = game_control_message(p, config_.team, config_.team_id, config_.players,
                                         config_.field == "large");
    if (!msg) return;
    brain_->gameControlCallback(*msg);
}
std::string Z01Bridge::action() {
    sample_.command = command_;
    const bool run_policy = sample_.time - first_time_ >= .12 && state_ == 6;
    Targets targets;
    if (!run_policy)
        targets = motion_.reference();
    else if (active_ == Motion::recovery) {
        auto serial = sample_;
        using Leg = Eigen::Vector<double, 6>;
        for (int side = 0; side < 2; ++side) {
            int start = 15 + side * 6;
            Leg pos, vel, tor = Leg::Zero();
            for (int i = 0; i < 6; ++i) {
                pos[i] = sample_.q[start + i];
                vel[i] = sample_.dq[start + i];
            }
            robot_common::ankle_transform::parallelToSeries(pos, vel, tor, side == 1);
            for (int i = 0; i < 6; ++i) {
                serial.q[start + i] = pos[i];
                serial.dq[start + i] = vel[i];
            }
        }
        targets = motion_.step(active_, serial, reset_policy_);
        for (int side = 0; side < 2; ++side) {
            int start = 15 + side * 6;
            Leg pos, vel = Leg::Zero(), tor = Leg::Zero(), kp, kd;
            for (int i = 0; i < 6; ++i) {
                pos[i] = targets[start + i].q;
                kp[i] = targets[start + i].kp;
                kd[i] = targets[start + i].kd;
            }
            robot_common::ankle_transform::seriesToParallel(pos, vel, tor, kp, kd, side == 1);
            for (int i = 0; i < 6; ++i) {
                targets[start + i] = {pos[i], kp[i], kd[i]};
            }
        }
    } else
        targets = motion_.step(active_, sample_, reset_policy_);
    if (run_policy) reset_policy_ = false;
    if (active_ != Motion::kick && active_ != Motion::recovery)
        for (int i = 0; i < 2; ++i) {
            head_[i] += std::clamp(head_target_[i] - head_[i], -.08, .08);
            targets[27 + i].q = head_[i];
        }
    if (state_ == 11)
        for (auto &t : targets) {
            t.kp = 0;
            t.kd = 2;
        }
    std::ostringstream out;
    out << std::fixed << std::setprecision(7);
    for (const auto &t : targets)
        if (!std::isfinite(t.q) || !std::isfinite(t.kp) || !std::isfinite(t.kd) ||
            std::abs(t.q) > 10 || t.kp < 0 || t.kp > 10000 || t.kd < 0 || t.kd > 500)
            throw std::runtime_error("invalid motor target after ankle conversion");
    for (size_t i = 0; i < 29; ++i)
        out << '(' << z01_joints[i] << ' ' << targets[i].q / rad << " 0 " << targets[i].kp << ' '
            << targets[i].kd << " 0)";
    out << "(syn)";
    if (run_policy && active_ == Motion::kick && motion_.ended())
        switch_policy(Motion::walk);
    return out.str();
}
} // namespace sim
