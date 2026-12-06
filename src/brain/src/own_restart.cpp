#include "brain.h"
#include "game_controller_v20.h"
#include "robot_client.h"

namespace {
using Position = OwnRestart::Position;
constexpr double pi = 3.14159265358979323846;
constexpr double setupDistance = .42;
constexpr double clearance = 1.15;

Position vectorToPoint(double angle)
{
    return {std::cos(angle), std::sin(angle)};
}

double angleOf(const Position &vector)
{
    return std::atan2(vector.y(), vector.x());
}

double wrap(double angle)
{
    return std::remainder(angle, 2. * pi);
}

bool freshBall(Brain &brain)
{
    const auto &ball = brain.data->ball;
    const auto &pose = brain.data->robotPoseToField;
    return brain.data->ballDetected && brain.msecsSince(ball.timePoint) <= 250. &&
        brain.tree->getEntry<bool>("odom_calibrated") &&
        !brain.tree->getEntry<bool>("ball_src_guard") &&
        Position(ball.posToRobot.x, ball.posToRobot.y).allFinite() &&
        Position(ball.posToField.x, ball.posToField.y).allFinite() &&
        Position(pose.x, pose.y).allFinite() && std::isfinite(pose.theta);
}

bool anotherRobotNearBall(Brain &brain, Position ball)
{
    const auto &data = *brain.data;
    const int self = brain.config->get_player_id();
    for (int id = 1; id <= MAX_NUM_PLAYERS; ++id) {
        const auto &teammate = data.tmStatus[id - 1];
        if (id != self && teammate.isAlive && brain.msecsSince(teammate.timeLastCom) <= 300. &&
            (Position(teammate.robotPoseToField.x, teammate.robotPoseToField.y) - ball).norm() < .60)
            return true;
    }
    for (const auto &robot : data.getRobots()) {
        if (brain.msecsSince(robot.timePoint) <= 300. &&
            (Position(robot.posToField.x, robot.posToField.y) - ball).norm() < .60)
            return true;
    }
    return false;
}
}

void Brain::observeRestartTouch()
{
    auto &restart = data->ownRestart;
    if (!restart.touched() || restart.awarded() || restart.taker() != config->get_player_id())
        return;
    if (!freshBall(*this) || !tree->getEntry<bool>("ball_est_valid")) {
        restart.invalidateVelocity();
        return;
    }
    const auto &ball = data->ball;
    restart.observeOtherTouch(ball.timePoint.nanoseconds(),
        Position(tree->getEntry<double>("ball_vel_x"), tree->getEntry<double>("ball_vel_y")),
        anotherRobotNearBall(*this, Position(ball.posToField.x, ball.posToField.y)),
        std::hypot(ball.posToRobot.x, ball.posToRobot.y));
    if (!restart.touched())
        RCLCPP_INFO(get_logger(), "[restart] probable touch by another robot");
}

NodeStatus PlayOwnRestart::onStart()
{
    return step();
}

NodeStatus PlayOwnRestart::onRunning()
{
    return step();
}

void PlayOwnRestart::onHalted()
{
    if (aimSince_ || kicked_) brain_->client->stopMotion();
    aimSince_.reset();
    kicked_ = false;
}

NodeStatus PlayOwnRestart::step()
{
    auto &data = *brain_->data;
    auto &restart = data.ownRestart;
    auto &client = *brain_->client;
    const auto now = brain_->now().nanoseconds();
    const int player = brain_->config->get_player_id();
    const bool indirect = restart.kind() == gc20::indirect || restart.kind() == gc20::throw_in;
    const auto &pose = data.robotPoseToField;
    const Position robot(pose.x, pose.y);
    const bool fresh = freshBall(*brain_);
    const Position ball = fresh ? Position(data.ball.posToField.x, data.ball.posToField.y) : Position(0., 0.);
    const Position relative = fresh ? Position(data.ball.posToRobot.x, data.ball.posToRobot.y) : Position(0., 0.);

    std::optional<Position> odomBall;
    if (fresh) {
        const auto &odom = data.robotPoseToOdom;
        const Position position = Position(odom.x, odom.y) +
            relative.x() * vectorToPoint(odom.theta) +
            relative.y() * vectorToPoint(odom.theta + pi / 2.);
        if (position.allFinite()) odomBall = position;
    }

    const auto ballStamp = data.ball.timePoint.nanoseconds();
    if (odomBall) restart.observeAttempt(*odomBall, ballStamp, now);

    const bool taker = restart.taker() == player;
    if (fresh && restart.awarded()) restart.notePlayerRange(player, relative.norm());

    if (restart.touched() && taker && (restart.awarded() || data.liveCount >= 3)) {
        // Give the receiver the ball. With the ball occluded, stop the
        // previous forward command rather than search towards it blindly.
        if (kicked_) {
            client.stopMotion();
            kicked_ = false;
        } else if (!restart.settling(now) && fresh &&
            relative.norm() < clearance && relative.norm() > .03)
            client.crabWalk(wrap(angleOf(relative) + pi), .28);
        else
            client.stopMotion();
        return NodeStatus::RUNNING;
    }

    if (!restart.controls(player, data.liveCount, indirect)) {
        onHalted();
        return NodeStatus::SUCCESS;
    }

    if (taker && restart.hasAttempt()) {
        if (restart.attemptTimedOut(now) || !client.kickActive() || data.shouldExitRLVisionKick) {
            client.stopMotion();
            kicked_ = false;
        }
        return NodeStatus::RUNNING;
    }

    if (kicked_) {
        client.stopMotion();
        kicked_ = false;
    }

    if (!fresh || !odomBall) {
        if (aimSince_ && now - *aimSince_ < 1'000'000'000 &&
            !brain_->tree->getEntry<bool>("ball_src_guard") &&
            brain_->msecsSince(data.ball.timePoint) <= 250.) {
            client.setVelocity(0., 0., 0.);
            return NodeStatus::RUNNING;
        }
        client.stopMotion();
        aimSince_.reset();
        return NodeStatus::RUNNING;
    }

    const auto &field = brain_->config->fieldDimensions;
    const Position target = restartPassTarget(ball, field.length / 2., field.width / 2.,
                                              field.goalWidth / 2., indirect);
    if (!taker) {
        onHalted();
        const Position fromBall = robot - ball;
        const double range = fromBall.norm();
        if (range < .78 && range > .03) {
            client.crabWalk(wrap(angleOf(relative) + pi), .32);
        } else if (player == data.restartReceiver) {
            // Do not cross the stationary ball on the way to the receiving point.
            Position receiving = target;
            const Position route = target - robot;
            if (route.squaredNorm() > .01) {
                const double t = std::clamp(-fromBall.dot(route) / route.squaredNorm(), 0., 1.);
                if ((fromBall + t * route).norm() < .78) {
                    const double bearing = angleOf(fromBall);
                    const double turn = wrap(angleOf(target - ball) - bearing);
                    receiving = ball + .95 * vectorToPoint(bearing + std::clamp(turn, -.65, .65));
                }
            }
            client.moveToPoseOnField2(receiving.x(), receiving.y(), angleOf(ball - robot),
                                      1., .5, .9, .5, .8, .12, .12, .25, true);
        } else {
            client.stopMotion();
        }
        return NodeStatus::RUNNING;
    }

    const Position pass = target - ball;
    if (pass.norm() < .30 ||
        (brain_->tree->getEntry<bool>("ball_est_valid") &&
         brain_->tree->getEntry<double>("ball_speed") > .30)) {
        client.stopMotion();
        aimSince_.reset();
        return NodeStatus::RUNNING;
    }

    const double heading = angleOf(pass);
    const double behind = wrap(heading + pi);
    const Position ballToRobot = robot - ball;
    const double offset = wrap(behind - angleOf(ballToRobot));
    const double range = ballToRobot.norm();
    const double headingError = wrap(heading - pose.theta);
    // After stopping, allow detector jitter without walking and resetting the
    // settling timer. The latest observation still has to be safe for handoff.
    const bool preparing = aimSince_.has_value();
    if (std::abs(range - setupDistance) < (preparing ? .13 : .08) &&
        std::abs(offset) < (preparing ? .36 : .23) &&
        std::abs(headingError) < (preparing ? .40 : .24) && relative.x() > .20 &&
        std::abs(relative.y()) < (preparing ? .15 : .09)) {
        client.setVelocity(0., 0., 0.);
        if (!aimSince_ && client.prepareKick({target.x(), target.y(), heading})) aimSince_ = now;
        if (aimSince_ && now - *aimSince_ >= 500'000'000 && client.startKick(true)) {
            restart.beginAttempt(*odomBall, vectorToPoint(data.robotPoseToOdom.theta + headingError),
                                 ballStamp, now);
            RCLCPP_INFO(brain_->get_logger(), "[restart] P%d kicks towards (%.2f, %.2f), direction %.2f rad",
                        player, target.x(), target.y(), heading);
            aimSince_.reset();
            kicked_ = true;
        }
        return NodeStatus::RUNNING;
    }

    if (aimSince_) {
        client.stopMotion();
        aimSince_.reset();
    }
    Position setup = ball + setupDistance * vectorToPoint(behind);
    if (range < 1. && std::abs(offset) > .25) {
        // Move around the stationary ball to the back of the passing lane.
        const double bearing = angleOf(ballToRobot) + std::clamp(offset, -.62, .62);
        setup = ball + .62 * vectorToPoint(bearing);
    }
    client.moveToPoseOnField2(setup.x(), setup.y(), heading, 1., .5, .66, .43, .8,
                              .04, .04, .15, true);
    return NodeStatus::RUNNING;
}
