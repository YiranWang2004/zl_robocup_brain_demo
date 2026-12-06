#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace sim {

// A fixed, positive epoch avoids colliding with the many zero-time sentinels in
// the shared brain code. Server time is rebased at the first received frame, so
// a no-realtime server that ran ahead before the first agent connected does not
// make freshly initialized brain timers appear stale.
class SimulationClock {
public:
    static constexpr std::int64_t kEpochNs = 946684800000000000LL;  // 2000-01-01 UTC

    std::int64_t anchor(double server_time) {
        require_finite(server_time, "server time");
        server_anchor_ = server_time;
        last_server_time_ = server_time;
        anchored_ = true;
        now_ns_.store(kEpochNs, std::memory_order_release);
        return kEpochNs;
    }

    std::int64_t frame_time(double server_time) {
        require_finite(server_time, "server time");
        if (!anchored_) return anchor(server_time);
        if (server_time + 1e-9 < last_server_time_) {
            throw std::runtime_error("simulator time moved backwards");
        }
        last_server_time_ = server_time;
        const double elapsed = server_time - server_anchor_;
        const auto elapsed_ns = static_cast<std::int64_t>(std::llround(elapsed * 1e9));
        return kEpochNs + elapsed_ns;
    }

    void set(std::int64_t logical_time_ns) {
        const std::int64_t previous = now_ns_.load(std::memory_order_acquire);
        if (logical_time_ns < previous) {
            throw std::runtime_error("logical simulation clock moved backwards");
        }
        now_ns_.store(logical_time_ns, std::memory_order_release);
    }

    std::int64_t now_ns() const {
        return now_ns_.load(std::memory_order_acquire);
    }

private:
    static void require_finite(double value, const char* what) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument(std::string(what) + " must be finite");
        }
    }

    std::atomic<std::int64_t> now_ns_{kEpochNs};
    double server_anchor_ = 0.0;
    double last_server_time_ = 0.0;
    bool anchored_ = false;
};

// Generates the 100 Hz brain ticks that belong to one simulator control frame.
// The time until the next tick is carried between frames, preserving both count
// and phase if a future server uses a control interval other than 20 ms.
class BrainTickScheduler {
public:
    explicit BrainTickScheduler(double frequency_hz = 100.0) {
        if (!std::isfinite(frequency_hz) || frequency_hz <= 0.0) {
            throw std::invalid_argument("brain tick frequency must be positive and finite");
        }
        period_ns_ = static_cast<std::int64_t>(std::llround(1e9 / frequency_hz));
        if (period_ns_ <= 0) {
            throw std::invalid_argument("brain tick period is below one nanosecond");
        }
    }

    std::vector<std::int64_t> ticks_for_frame(
        std::int64_t frame_start_ns,
        double frame_duration_seconds) {
        if (!std::isfinite(frame_duration_seconds) || frame_duration_seconds <= 0.0) {
            throw std::invalid_argument("simulator frame duration must be positive and finite");
        }

        const auto frame_ns =
            static_cast<std::int64_t>(std::llround(frame_duration_seconds * 1e9));
        std::vector<std::int64_t> ticks;
        for (std::int64_t offset = until_next_tick_ns_; offset < frame_ns;
             offset += period_ns_) {
            ticks.push_back(frame_start_ns + offset);
            // A huge count indicates a corrupt/missing perception stream.
            // Silently running thousands of behavior ticks on one sensor frame
            // would violate the equivalence contract more severely than stopping.
            if (ticks.size() > 1000) {
                throw std::runtime_error(
                    "simulator frame would require more than 1000 brain ticks");
            }
        }
        const std::int64_t covered_ns =
            until_next_tick_ns_ +
            static_cast<std::int64_t>(ticks.size()) * period_ns_;
        until_next_tick_ns_ = covered_ns - frame_ns;
        return ticks;
    }

private:
    std::int64_t period_ns_ = 10000000;
    std::int64_t until_next_tick_ns_ = 0;
};

// Limits a lockstep simulator by delaying each response until the wall-clock
// deadline corresponding to that frame. No physics frame is skipped when the
// process misses a deadline: the achieved factor simply falls below the target.
class SimulationPacer {
public:
    explicit SimulationPacer(double speed) : speed_(speed) {
        if (!std::isfinite(speed_) || speed_ <= 0.0) {
            throw std::invalid_argument("simulation speed must be positive and finite");
        }
    }

    double speed() const { return speed_; }
    double wall_seconds_for(double simulation_seconds) const {
        return simulation_seconds / speed_;
    }

    double achieved_speed(double server_time) const {
        if (!anchored_) return 0.0;
        const double simulation_elapsed = server_time - server_anchor_;
        const std::chrono::duration<double> wall_elapsed = Clock::now() - wall_anchor_;
        if (simulation_elapsed <= 0.0 || wall_elapsed.count() <= 0.0) return 0.0;
        return simulation_elapsed / wall_elapsed.count();
    }

    void wait_for_frame(double server_time) {
        if (!std::isfinite(server_time)) {
            throw std::invalid_argument("server time must be finite");
        }
        const auto now = Clock::now();
        if (!anchored_) {
            anchored_ = true;
            server_anchor_ = server_time;
            wall_anchor_ = now;
            last_server_time_ = server_time;
            return;
        }
        if (server_time + 1e-9 < last_server_time_) {
            throw std::runtime_error("simulator time moved backwards while pacing");
        }
        last_server_time_ = server_time;

        const std::chrono::duration<double> wall_offset(
            wall_seconds_for(server_time - server_anchor_));
        const auto deadline =
            wall_anchor_ + std::chrono::duration_cast<Clock::duration>(wall_offset);
        std::this_thread::sleep_until(deadline);
    }

private:
    using Clock = std::chrono::steady_clock;

    double speed_;
    bool anchored_ = false;
    double server_anchor_ = 0.0;
    double last_server_time_ = 0.0;
    Clock::time_point wall_anchor_{};
};

}  // namespace sim
