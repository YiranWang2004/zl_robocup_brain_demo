#include "soccer_vision/base/vision_run_log.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace soccer_vision {
namespace {

using WallClock = std::chrono::system_clock;

std::string FormatLocalTime(WallClock::time_point time, const char *format) {
    const auto seconds = std::chrono::floor<std::chrono::seconds>(time);
    const std::time_t wall_time = WallClock::to_time_t(seconds);
    std::tm local_time{};
#ifdef _WIN32
    localtime_s(&local_time, &wall_time);
#else
    localtime_r(&wall_time, &local_time);
#endif
    std::ostringstream formatted;
    formatted << std::put_time(&local_time, format);
    return formatted.str();
}

} // namespace

VisionRunLog::VisionRunLog() {
    try {
        const char *home = std::getenv("HOME");
#ifdef _WIN32
        if (!home || !*home) home = std::getenv("USERPROFILE");
#endif
        if (!home || !*home) throw std::runtime_error("HOME is unset");

        const auto root = std::filesystem::path(home) / "vision_logs";
        std::filesystem::create_directories(root);
        auto start = WallClock::now();
        std::filesystem::path run_dir;
        // Reserve a unique directory even when two processes start in the same second.
        do {
            run_dir = root / FormatLocalTime(start, "%Y%m%d_%H%M%S");
            start += std::chrono::seconds(1);
        } while (!std::filesystem::create_directory(run_dir));

        output_.open(run_dir / "vision.log", std::ios::out);
        if (!output_) throw std::runtime_error("could not open " + (run_dir / "vision.log").string());
    } catch (const std::exception &error) {
        std::clog << "[vision.log] " << error.what() << std::endl;
    }
    writer_ = std::thread(&VisionRunLog::WritePending, this);
}

VisionRunLog::~VisionRunLog() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    updated_.notify_one();
    writer_.join();
}

void VisionRunLog::Write(Level level, const std::string &message) {
    const auto now = WallClock::now();
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - std::chrono::floor<std::chrono::seconds>(now)).count();
    const char *label = level == Level::Warning ? "WARN" : level == Level::Error ? "ERROR" : "INFO";
    auto one_line = message;
    std::replace(one_line.begin(), one_line.end(), '\n', ' ');
    std::replace(one_line.begin(), one_line.end(), '\r', ' ');

    std::ostringstream line;
    line << '[' << FormatLocalTime(now, "%Y-%m-%d %H:%M:%S") << '.'
         << std::setfill('0') << std::setw(3) << milliseconds << "] [" << label << "] " << one_line;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.push(line.str());
    }
    updated_.notify_one();
}

void VisionRunLog::WritePending() {
    for (;;) {
        std::string line;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            updated_.wait(lock, [this] { return stopping_ || !pending_.empty(); });
            if (pending_.empty()) return;
            line = std::move(pending_.front());
            pending_.pop();
        }
        if (output_.is_open() && output_) {
            output_ << line << std::endl;
            if (output_) continue;
            std::clog << "[vision.log] Failed to write the runtime log" << std::endl;
        }
        std::clog << line << std::endl;
    }
}

} // namespace soccer_vision
