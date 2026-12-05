#include "soccer_vision/vision_node.h"
#include "soccer_vision/base/vision_run_log.h"

#include <exception>

#include <iostream>
#include <streambuf>

namespace {

// Silence the verbose stdout/stderr output produced by the vision pipeline and
// its inference backends. The one intentionally retained runtime message (the
// detected ball position in camera_optical_frame) is written to std::clog.
class NullStreamBuffer : public std::streambuf {
protected:
    int_type overflow(int_type character) override {
        return traits_type::not_eof(character);
    }
};

} // namespace

int main(int argc, char **argv) {
    soccer_vision::VisionRunLog run_log;
    using Level = soccer_vision::VisionRunLog::Level;
    run_log.Write(Level::Info, "算法启动");

    static NullStreamBuffer null_stream_buffer;
    std::cout.rdbuf(&null_stream_buffer);
    std::cerr.rdbuf(&null_stream_buffer);

    if (argc < 2) {
        run_log.Write(Level::Error, "功能包初始化=失败 原因=缺少视觉配置文件参数");
        return -1;
    }

    bool initialized = false;
    try {
        rclcpp::init(argc, argv);
        rclcpp::NodeOptions options;
        options.use_intra_process_comms(true);
        auto node = std::make_shared<soccer_vision::VisionNode>("vision_node", run_log, options);
        node->Init(argv[1], argc > 2 ? argv[2] : "");

        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
        executor.add_node(node);
        initialized = true;
        run_log.Write(Level::Info, "功能包初始化=成功");
        executor.spin();
    } catch (const std::exception &error) {
        const std::string message = std::string(initialized ? "算法运行=失败 原因=" : "功能包初始化=失败 原因=")
            + error.what();
        run_log.Write(Level::Error, message);
        std::clog << message << std::endl;
        return 1;
    }

    return 0;
}
