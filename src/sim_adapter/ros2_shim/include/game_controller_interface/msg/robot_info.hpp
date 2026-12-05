#pragma once
#include <array>
#include <cstdint>
#include <memory>

namespace game_controller_interface::msg {
struct RobotInfo {
    uint8_t penalty = 0, secs_till_unpenalised = 0, cautions = 0;
    using SharedPtr = std::shared_ptr<RobotInfo>;
    using ConstSharedPtr = std::shared_ptr<const RobotInfo>;
};
}
