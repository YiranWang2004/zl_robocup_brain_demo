#pragma once

#include "sim/sexpr.h"
#include <array>
#include <cstdint>
#include <string_view>

namespace sim {

struct RgbdFrame {
    int width, height;
    std::array<double, 4> intrinsics;
    double capture_time, depth_scale;
    std::string_view rgb, depth;
};

uint32_t rgbd_frame_number(const SExpr &announcement);
RgbdFrame decode_rgbd(std::string_view bytes, uint32_t announced_frame);

} // namespace sim
