#include "sim/field.h"
#include <cassert>
#include <iostream>
int main() {
    for (const std::string name : {"middle", "large"}) {
        auto l = sim::field_layout(name);
        auto markers = sim::field_markers(l);
        assert(markers.size() == 34);
        int corners = 0;
        for (auto m : markers)
            if (m.type == 'T' && std::abs(m.x) > l.dimensions.length / 2 - 1.1 &&
                std::abs(m.y) > l.dimensions.width / 2 - 1.1)
                ++corners;
        assert(corners == 8);
        // Emit geometry for independent comparison against the real server.
        for (auto m : markers)
            std::cout << name << ' ' << m.type << ' ' << m.x << ' ' << m.y << '\n';
    }
}
