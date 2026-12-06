#pragma once

#include <condition_variable>
#include <fstream>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

namespace soccer_vision {

class VisionRunLog {
public:
    enum class Level { Info, Warning, Error };

    VisionRunLog();
    ~VisionRunLog();
    void Write(Level level, const std::string &message);

private:
    void WritePending();

    std::ofstream output_;
    std::mutex mutex_;
    std::condition_variable updated_;
    std::queue<std::string> pending_;
    bool stopping_ = false;
    std::thread writer_;
};

} // namespace soccer_vision
