#include "sim/timing.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace {

bool near(double a, double b, double eps = 1e-12) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
    {
        sim::SimulationClock clock;
        assert(clock.now_ns() == sim::SimulationClock::kEpochNs);
        assert(clock.frame_time(12345.67) == sim::SimulationClock::kEpochNs);
        const std::int64_t second = clock.frame_time(12345.69);
        assert(second == sim::SimulationClock::kEpochNs + 20000000);
        clock.set(second);
        assert(clock.now_ns() == second);

        bool rejected_backwards = false;
        try {
            clock.frame_time(12345.68);
        } catch (const std::runtime_error&) {
            rejected_backwards = true;
        }
        assert(rejected_backwards);
    }

    {
        sim::BrainTickScheduler scheduler(100.0);
        std::int64_t frame = sim::SimulationClock::kEpochNs;
        std::int64_t total_ticks = 0;
        for (int i = 0; i < 50; ++i) {
            const auto ticks = scheduler.ticks_for_frame(frame, 0.02);
            assert(ticks.size() == 2);
            assert(ticks[0] == frame);
            assert(ticks[1] == frame + 10000000);
            total_ticks += static_cast<std::int64_t>(ticks.size());
            frame += 20000000;
        }
        assert(total_ticks == 100);  // 100 Hz for exactly one simulated second
    }

    {
        // Fractional frame periods preserve count and phase across frames.
        sim::BrainTickScheduler scheduler(100.0);
        std::int64_t frame = sim::SimulationClock::kEpochNs;
        std::int64_t total_ticks = 0;
        const std::int64_t expected_offsets[][2] = {
            {0, 10000000}, {7500000, -1}, {5000000, -1}, {2500000, -1},
            {0, 10000000}, {7500000, -1}, {5000000, -1}, {2500000, -1},
        };
        for (int i = 0; i < 8; ++i) {
            const auto ticks = scheduler.ticks_for_frame(frame, 0.0125);
            assert(!ticks.empty());
            assert(ticks[0] == frame + expected_offsets[i][0]);
            if (expected_offsets[i][1] >= 0) {
                assert(ticks.size() == 2);
                assert(ticks[1] == frame + expected_offsets[i][1]);
            } else {
                assert(ticks.size() == 1);
            }
            total_ticks += static_cast<std::int64_t>(ticks.size());
            frame += 12500000;
        }
        assert(total_ticks == 10);
    }

    {
        sim::SimulationPacer normal(1.0);
        sim::SimulationPacer fast(5.0);
        sim::SimulationPacer slow(0.25);
        assert(near(normal.wall_seconds_for(10.0), 10.0));
        assert(near(fast.wall_seconds_for(10.0), 2.0));
        assert(near(slow.wall_seconds_for(10.0), 40.0));

        bool rejected_zero = false;
        try {
            sim::SimulationPacer invalid(0.0);
        } catch (const std::invalid_argument&) {
            rejected_zero = true;
        }
        assert(rejected_zero);
    }

    return 0;
}
