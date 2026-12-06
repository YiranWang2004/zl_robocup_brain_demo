// Smoke test for the in-process rclcpp shim.
// Verifies: node creation, all three subscription callback styles, publish
// delivery via the executor thread, transient_local latching, parameters, time.
#include <cassert>
#include <cstdio>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <yaml-cpp/yaml.h>
#include <fstream>

static std::atomic<int> g_cref{0};
static std::atomic<int> g_sptr{0};
static std::atomic<int> g_cptr{0};

int main() {
    rclcpp::init(0, nullptr);

    // --- params from a temp yaml (ROS2-style wrapper) ---
    {
        std::ofstream f("/tmp/shim_smoke_params.yaml");
        f << "brain_node:\n  ros__parameters:\n    robot:\n      robot_height: 0.9\n"
             "      odom_factor: 1.2\n    game:\n      player_id: 3\n"
             "    strategy:\n      limit_near_ball_speed: true\n";
    }
    rclcpp::ParameterStore::instance().load_yaml_file("/tmp/shim_smoke_params.yaml");

    auto node = std::make_shared<rclcpp::Node>("brain_node");
    assert(node->declare_parameter<double>("robot.robot_height", 0.0) == 0.9);
    assert(node->get_parameter_or<double>("robot.odom_factor", 0.0) == 1.2);
    assert(node->get_parameter_or<int>("game.player_id", 0) == 3);
    assert(node->get_parameter_or<bool>("strategy.limit_near_ball_speed", false) == true);
    assert(node->get_parameter_or<std::string>("game.player_role", "striker") == "striker");  // default
    std::printf("[ok] parameters\n");

    // --- time ---
    auto t0 = node->now();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto t1 = node->now();
    assert((t1 - t0).seconds() > 0.0);
    assert((t0 + rclcpp::Duration::from_seconds(1.0)) > t0);
    std::printf("[ok] time\n");

    // --- subscriptions: three callback styles on three topics ---
    auto s1 = node->create_subscription<std_msgs::msg::String>(
        "cref", 10, [](const std_msgs::msg::String& m) { if (m.data == "hi") g_cref++; });
    auto s2 = node->create_subscription<std_msgs::msg::String>(
        "sptr", 10, [](std_msgs::msg::String::SharedPtr m) { if (m->data == "hi") g_sptr++; });
    auto s3 = node->create_subscription<std_msgs::msg::String>(
        "cptr", 10, [](const std_msgs::msg::String::ConstSharedPtr& m) { if (m->data == "hi") g_cptr++; });

    auto p1 = node->create_publisher<std_msgs::msg::String>("cref", 10);
    auto p2 = node->create_publisher<std_msgs::msg::String>("sptr", 10);
    auto p3 = node->create_publisher<std_msgs::msg::String>("cptr", 10);

    // --- transient_local latch: publish BEFORE subscribing ---
    auto pl = node->create_publisher<std_msgs::msg::String>("latched", rclcpp::QoS(1).transient_local());
    std_msgs::msg::String lm; lm.data = "hi";
    pl->publish(lm);
    std::atomic<int> latched_got{0};
    auto sl = node->create_subscription<std_msgs::msg::String>(
        "latched", rclcpp::QoS(1).transient_local(),
        [&](const std_msgs::msg::String& m) { if (m.data == "hi") latched_got++; });

    // executor thread
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    std::thread spin_thread([&] { exec.spin(); });

    std_msgs::msg::String msg; msg.data = "hi";
    for (int i = 0; i < 5; ++i) { p1->publish(msg); p2->publish(msg); p3->publish(msg); }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    rclcpp::shutdown();
    spin_thread.join();

    std::printf("[dbg] cref=%d sptr=%d cptr=%d latched=%d\n",
                g_cref.load(), g_sptr.load(), g_cptr.load(), latched_got.load());
    assert(g_cref == 5);
    assert(g_sptr == 5);
    assert(g_cptr == 5);
    assert(latched_got == 1);
    std::printf("[ok] pub/sub (const&, SharedPtr, ConstSharedPtr) + transient_local latch\n");

    std::printf("SMOKE TEST PASSED\n");
    return 0;
}
