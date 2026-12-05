#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <thread>
#include <system_error>

#include "brain.h"
#include "game_controller_v20.h"

#define HZ 100

using namespace std;

int main(int argc, char **argv)
{

    rclcpp::init(argc, argv);

    std::shared_ptr<Brain> brain = std::make_shared<Brain>();

    // initialize operations: read parameters, construct BehaviorTree, etc.
    brain->init();

    std::unique_ptr<gc20::Receiver> referee;
    rclcpp::Publisher<gc20::Message>::SharedPtr referee_status;
    try {
        if (!brain->get_parameter(GAME_AGENT_MODE_PARAM).as_bool()) {
            referee = std::make_unique<gc20::Receiver>(
                brain->get_parameter("game_control_port").as_int());
            referee_status = brain->create_publisher<gc20::Message>("/soccer/game_controller", 10);
            brain->communication->startGameControllerStatus();
        }
    } catch (const std::exception &e) {
        RCLCPP_FATAL(brain->get_logger(), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    // Start a separate thread to run the tick function of Brain at a fixed frequency (HZ). The main thread will handle ROS2 callbacks.
    thread t([&brain, &referee, &referee_status]() {
        while (rclcpp::ok()) {
            auto start_time = brain->get_clock()->now();
            if (referee) {
                try {
                    if (auto msg = referee->receive_latest(brain->config->get_team_id())) {
                        brain->gameControlCallback(*msg);
                        referee_status->publish(*msg);
                    }
                } catch (const std::system_error &e) {
                    RCLCPP_ERROR_THROTTLE(brain->get_logger(), *brain->get_clock(), 1000,
                                          "%s", e.what());
                }
            }
            brain->tick();
            if (referee) brain->communication->updateGameControllerStatus();
            auto end_time = brain->get_clock()->now();
            auto duration = (end_time - start_time).nanoseconds() / 1000000.0; // Convert to milliseconds
            brain->log->log_scalar("performance", "brain_tick_duration_ms", duration);
            this_thread::sleep_for(chrono::milliseconds(static_cast<int>(1000 / HZ)));
        } 
    });

    // Handle external agent-mode commands in their own ROS context.
    auto context = rclcpp::Context::make_shared();
    context->init(argc, argv);
    thread t1([&brain, context]() {
        rclcpp::NodeOptions opt;
        opt.context(context);
        auto node = rclcpp::Node::make_shared("brain_node_ext", opt);
        // 手柄（/remote_controller_state）为原厂机型接口；zl_robot 无对应发布者，
        // 已随原厂接口包依赖一并移除。
        auto sub3 = node->create_subscription<std_msgs::msg::String>("/soccer/agent_game_control", 1, bind(&Brain::agentCommandCallback, brain, std::placeholders::_1));
    
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.spin(); 
    });

    // Use a single-threaded executor
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(brain);
    executor.spin();

    rclcpp::shutdown();
    context->shutdown("Brain executor stopped");
    t.join();
    t1.join();
    return 0;
}
