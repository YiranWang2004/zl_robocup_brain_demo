#pragma once
#include "types.h"
#include <stdexcept>
#include <string>
#include <vector>

namespace sim {
// Static field geometry from rcssservermj's hsl_m_26 / hsl_l_26 definitions.
// This is a known field map, not player or ball truth.
struct FieldLayout {
    FieldDimensions dimensions;
    double line_half_width;
    double corner_radius;
};
inline FieldLayout field_layout(const std::string &name) {
    if (name == "middle")
        return {{14, 9, 2, 2.5, 1.5, 3, 6, 1, 4}, .025, .5};
    if (name == "large")
        return {{22, 14, 2.5, 2.85, 2, 3.5, 7, 1, 5}, .06, 1};
    throw std::invalid_argument("unknown field: " + name);
}
inline std::vector<FieldMarker> field_markers(const FieldLayout &layout) {
    const auto &fd = layout.dimensions;
    const double x = fd.length / 2, y = fd.width / 2, h = layout.line_half_width,
                 c = layout.corner_radius;
    std::vector<FieldMarker> result;
    auto add = [&](char t, double px, double py) { result.push_back({t, px, py, 100}); };
    for (int sx : {-1, 1})
        for (int sy : {-1, 1}) {
            add('L', sx * (x - h), sy * (y - h));
            add('T', sx * (x - h), sy * (y + h - c));
            add('T', sx * (x + h - c), sy * (y - h));
            add('L', sx * (x - fd.goalAreaLength + h), sy * (fd.goalAreaWidth / 2 - h));
            add('T', sx * (x - h), sy * (fd.goalAreaWidth / 2 - h));
            add('L', sx * (x - fd.penaltyAreaLength + h), sy * (fd.penaltyAreaWidth / 2 - h));
            add('T', sx * (x - h), sy * (fd.penaltyAreaWidth / 2 - h));
        }
    for (int sign : {-1, 1}) {
        add('T', 0, sign * (y - h));
        add('X', 0, sign * (fd.circleRadius - h));
        add('P', sign * (x - fd.penaltyDist), 0);
    }
    return result;
}
} // namespace sim
