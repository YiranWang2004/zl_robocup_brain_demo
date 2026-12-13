#pragma once
#include "native.h"
#include <cstdio>
#include <sys/types.h>

namespace rcss {
struct MotionResult {
    Motors motors;
    std::string active;
    int recovery{};
    bool damped{}, preparing{};
    double sampleTime{};
    std::optional<geometry_msgs::msg::Pose> odometry;
};

class Motion {
public:
    explicit Motion(const std::string& root);
    ~Motion();
    Motion(const Motion&)=delete;
    Motion& operator=(const Motion&)=delete;
    MotionResult step(const Body&,const Command&,bool prepare,bool reset);
private:
    int input=-1, output=-1;
    pid_t pid=-1;
    std::string readLine();
    void stop();
};
} // namespace rcss
