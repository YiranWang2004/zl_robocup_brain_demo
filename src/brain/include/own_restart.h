#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include <Eigen/Core>

// The referee clears the set play as soon as the first kick is taken. Keep
// the taker's restriction separately until there is evidence of another touch.
class OwnRestart
{
public:
    using Position = Eigen::Vector2d;

    void reset() { *this = OwnRestart{}; }

    void award(int kind, bool stopped, int taker)
    {
        if (!awarded_ || kind != kind_ || (stopped && !stopped_ && touched_)) {
            reset();
            kind_ = kind;
        }
        awarded_ = true;
        stopped_ = stopped;
        if (!touched_ && taker_ != taker) {
            taker_ = taker;
            attempt_.reset();
        }
    }

    void release(int64_t now)
    {
        if (awarded_ && !touched_ && (attempt_ || nearBallPlayer_ != 0)) {
            // A robot that reached the ball during setup may have taken
            // the restart before the kicking model took over.
            if (!attempt_) taker_ = nearBallPlayer_;
            confirmTouch(now);
        }
        awarded_ = false;
    }

    void notePlayerRange(int player, double range) { nearBallPlayer_ = range < .50 ? player : 0; }

    bool awarded() const { return awarded_; }
    int taker() const { return taker_; }
    bool touched() const { return touched_; }
    bool hasAttempt() const { return attempt_.has_value(); }
    bool settling(int64_t now) const { return touched_ && now - touchedAt_ < 420'000'000; }

    bool waitsForAnotherPlayer(int player, int activePlayers) const
    {
        return touched_ && player == taker_ && activePlayers >= 3;
    }

    bool controls(int player, int activePlayers, bool indirect) const
    {
        return awarded_ || (touched_ && player == taker_ &&
                            (activePlayers >= 3 || indirect));
    }

    int kind() const { return kind_; }

    void beginAttempt(const Position &ball, const Position &forward, int64_t stamp, int64_t now)
    {
        if (!attempt_) attempt_ = Attempt{ball, forward, now, stamp, 0};
    }

    bool attemptTimedOut(int64_t now) const
    {
        return attempt_ && now - attempt_->start >= 3'800'000'000;
    }

    // A fresh position in odom coordinates rules out camera-only motion
    // and field localization jumps while the robot is stepping.
    void observeAttempt(const Position &ball, int64_t stamp, int64_t now)
    {
        if (!attempt_ || stamp <= attempt_->lastObservation) return;
        attempt_->lastObservation = stamp;
        const Position movement = ball - attempt_->ball;
        if (movement.dot(attempt_->forward) >= .12) {
            if (++attempt_->forwardObservations >= 2) confirmTouch(now);
        } else {
            attempt_->forwardObservations = 0;
            if (now - attempt_->start >= 4'200'000'000 && movement.norm() < .08) {
                // Retry only when the ball is still at the attempt location.
                attempt_.reset();
            }
        }
    }

    void observeOtherTouch(int64_t stamp, const Position &velocity, bool nearOtherRobot,
                           double ownRange)
    {
        if (!touched_ || awarded_ || (previous_ && stamp <= previous_->stamp)) return;
        if (previous_ && stamp - previous_->stamp <= 200'000'000 &&
            previous_->nearOtherRobot && previous_->ownRange >= .85 &&
            nearOtherRobot && ownRange >= .85 &&
            (velocity - previous_->velocity).norm() >= .60) {
            touched_ = false;
            kind_ = 0;
        }
        previous_ = Velocity{velocity, stamp, nearOtherRobot, ownRange};
    }

    void invalidateVelocity() { previous_.reset(); }

private:
    struct Attempt {
        Position ball;
        Position forward;
        int64_t start;
        int64_t lastObservation;
        int forwardObservations;
    };
    struct Velocity {
        Position velocity;
        int64_t stamp;
        bool nearOtherRobot;
        double ownRange;
    };

    void confirmTouch(int64_t now)
    {
        touched_ = true;
        touchedAt_ = now;
        attempt_.reset();
        previous_.reset();
    }

    int kind_ = 0;
    int taker_ = 0;
    bool awarded_ = false;
    bool stopped_ = false;
    int nearBallPlayer_ = 0;
    bool touched_ = false;
    int64_t touchedAt_ = 0;
    std::optional<Attempt> attempt_;
    std::optional<Velocity> previous_;
};

inline OwnRestart::Position restartPassTarget(const OwnRestart::Position &ball,
                                              double halfLength, double halfWidth,
                                              double halfGoalWidth, bool indirect)
{
    const double lateral = std::clamp(1.2 - .8 * ball.y(), -1.4, 1.4);
    OwnRestart::Position target{
        std::clamp(ball.x() + 1.8, -halfLength + .8, halfLength - .8),
        std::clamp(ball.y() + lateral, -halfWidth + .8, halfWidth - .8)
    };
    const auto direction = target - ball;
    if ((indirect || direction.x() < 0.) && std::abs(direction.x()) > 1e-6) {
        const double goalLine = std::copysign(halfLength, direction.x());
        const double t = (goalLine - ball.x()) / direction.x();
        if (t >= 0. && std::abs(ball.y() + t * direction.y()) < halfGoalWidth + .45) {
            target.x() = ball.x();
            if (std::abs(direction.y()) < .5)
                target.y() = ball.y() + (ball.y() > 0. ? -1. : 1.);
        }
    }
    return target;
}
