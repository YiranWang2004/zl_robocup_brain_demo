#include <cmath>
#include <cstdlib>
#include "brain_tree.h"
#include "locator.h"
#include "brain.h"
#include "utils/math.h"
#include "utils/print.h"
#include "utils/misc.h"
#include "locator.h"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <fstream>
#include <ios>

/**
 * Here we use a macro definition to reduce the code for RegisterBuilder. The effect of REGISTER_BUILDER(Test) after expansion is
 * factory.registerBuilder<Test>(  \
 *      "Test",                    \
 *     [this](const string& name, const NodeConfig& config) { return make_unique<Test>(name, config, brain); });
 */
#define REGISTER_BUILDER(Name)     \
    factory.registerBuilder<Name>( \
        #Name,                     \
        [this](const string &name, const NodeConfig &config) { return make_unique<Name>(name, config, brain); });

// 球方位 → 角速度的跟踪增益（可配）：3588 取消速度折半后本体按下发值 1:1 执行，等效增益
// 翻倍，|yaw|>0.3 rad 就顶到 vtheta_limit 满幅反向转。死区内直接归零，避免 min_vtheta 抬升放大。
static double yawTrackVtheta(Brain *brain, double yawToBall)
{
    if (!std::isfinite(yawToBall)) return 0.0;
    if (fabs(yawToBall) < brain->config->get_yaw_track_deadband()) return 0.0;
    return yawToBall * brain->config->get_yaw_track_gain();
}

// 纯 P 转向在步态 + 板端平滑（100~200 ms）滞后下会贴着极限环：球静止时机器人绕球来回摆。
// 补 D 项作用在 odom 实测角速度上（非误差差分），目标量跳变不产生微分尖峰；
// damping=0 时整条通道退化为原纯 P 行为（回退开关）。
struct YawCtrlState
{
    double lastTheta = 0.0;
    double lastTimeSec = 0.0;
    double rateFiltered = 0.0;
    bool init = false;
};

static double yawRateFromOdom(Brain *brain, YawCtrlState &st)
{
    const double theta = brain->data->robotPoseToOdom.theta;
    const double nowSec = brain->get_clock()->now().seconds();
    if (!st.init || nowSec <= st.lastTimeSec)
    {
        st.lastTheta = theta;
        st.lastTimeSec = nowSec;
        st.init = true;
        return st.rateFiltered;
    }
    const double dt = nowSec - st.lastTimeSec;
    const double dTheta = toPInPI(theta - st.lastTheta);
    st.lastTheta = theta;
    st.lastTimeSec = nowSec;
    // odom 断流/卡顿时不更新差分（dt 极小会把量化噪声放大成尖峰），沿用上次滤波值
    if (dt < 1e-3 || dt > 0.2) return st.rateFiltered;
    double raw = cap(dTheta / dt, 3.0, -3.0); // 打滑/被撞时实测角速度失真，先限幅
    const double lpfHz = brain->config->get_yaw_rate_lpf_hz();
    const double lpfSafe = lpfHz > 1e-3 ? lpfHz : 1e-3;
    const double alpha = 1.0 - std::exp(-2.0 * M_PI * lpfSafe * dt);
    st.rateFiltered += alpha * (raw - st.rateFiltered);
    return st.rateFiltered;
}

// kp 由调用方给出（Adjust 用 XML 的 vtheta_factor，其余节点用 yaw_track_gain），
// 避免把不同节点的增益口径混在一起。deadband 同样由调用方决定。
static double yawControl(Brain *brain, double err, YawCtrlState &st,
                         double limit, double kp, double deadband)
{
    if (!std::isfinite(err)) return 0.0;
    if (fabs(err) < deadband) return 0.0;
    const double kd = brain->config->get_yaw_track_damping();
    if (kd <= 1e-6) return cap(kp * err, limit, -limit); // 回退：纯 P
    return cap(kp * err - kd * yawRateFromOdom(brain, st), limit, -limit);
}

void BrainTree::init()
{
    BehaviorTreeFactory factory;

    // Action Nodes
    REGISTER_BUILDER(RobotFindBall)
    REGISTER_BUILDER(Chase)
    REGISTER_BUILDER(SimpleChase)
    REGISTER_BUILDER(Adjust)
    REGISTER_BUILDER(StandStill)
    REGISTER_BUILDER(CalcKickDir)
    REGISTER_BUILDER(PlayOwnRestart)
    REGISTER_BUILDER(StrikerDecide)
    REGISTER_BUILDER(CamTrackBall)
    REGISTER_BUILDER(CamFindBall)
    REGISTER_BUILDER(CamFastScan)
    REGISTER_BUILDER(CamScanField)
    REGISTER_BUILDER(SetVelocity)
    REGISTER_BUILDER(StepOnSpot)
    REGISTER_BUILDER(GoToFreekickPosition)
    REGISTER_BUILDER(GoToReadyPosition)
    REGISTER_BUILDER(GoToGoalBlockingPosition)
    REGISTER_BUILDER(TurnOnSpot)
    REGISTER_BUILDER(MoveToPoseOnField)
    REGISTER_BUILDER(GoBackInField)
    REGISTER_BUILDER(GoalieDecide)
    REGISTER_BUILDER(WaveHand)
    REGISTER_BUILDER(MoveHead)
    REGISTER_BUILDER(CheckAndStandUp)
    REGISTER_BUILDER(RLVisionKick)
    REGISTER_BUILDER(Assist)

    // Register Locator related nodes
    brain->registerLocatorNodes(factory);

    // Action Nodes for debug
    REGISTER_BUILDER(CalibrateOdom)
    REGISTER_BUILDER(PrintMsg)

    factory.registerBehaviorTreeFromFile(brain->config->get_tree_file_path());
    tree = factory.createTree("MainTree");

    // 挂 tick 监视器（必须在首次 tick 之前；节点集合此后不再变化）
    attachTickMonitors();

    // After construction, initialize blackboard entries
    initEntry();
}

void BrainTree::initEntry()
{
    setEntry<string>("player_role", brain->config->get_player_role());
    setEntry<bool>("ball_location_known", false);
    setEntry<bool>("tm_ball_pos_reliable", false);
    // 球位置共享（2026-11-10）：hint 只给转头用；guard 在 LOCAL/TM 来源切换后的短窗内置真
    setEntry<bool>("tm_ball_pos_hint", false);
    setEntry<bool>("ball_src_guard", false);
    setEntry<bool>("ball_self_suspect", false);
    setEntry<bool>("ball_out", false);
    setEntry<bool>("track_ball", true);
    // 当 ground_truth 启用时直接标定为已校准，SelfLocate 粒子滤波变为无害空操作
    setEntry<bool>("odom_calibrated", brain->config->get_gt_pose_enabled());
    setEntry<string>("decision", "");
    setEntry<string>("defend_decision", "chase");
    setEntry<double>("ball_range", 0);
    // 球速估计（Brain::updateBallEstimate 每拍覆写）：门将用 vel 预判过线点、用 age 判陈旧
    setEntry<double>("ball_vel_x", 0.0);
    setEntry<double>("ball_vel_y", 0.0);
    setEntry<double>("ball_speed", 0.0);
    setEntry<double>("ball_age_ms", 1e9);
    setEntry<bool>("ball_est_valid", false);

    setEntry<bool>("gamecontroller_isKickOff", true);
    setEntry<string>("gc_game_state", "");
    setEntry<string>("gc_game_sub_state_type", "NONE");
    setEntry<string>("gc_game_sub_state", "");
    setEntry<bool>("gc_is_kickoff_side", false);
    setEntry<bool>("gc_is_sub_state_kickoff_side", false);
    setEntry<bool>("gc_is_under_penalty", false);
    setEntry<bool>("gc_play_stopped", false);
    setEntry<int>("gc_set_play", 0);
    setEntry<bool>("own_restart_active", false);
    setEntry<bool>("penalty_kick_active", false);
    setEntry<bool>("penalty_kick_defending", false);

    setEntry<bool>("need_check_behind", false);

    setEntry<bool>("is_lead", true); 
    setEntry<string>("goalie_mode", "attack"); 

    setEntry<int>("test_choice", 0);
    setEntry<int>("control_state", 0);
    setEntry<bool>("assist_chase", false);
    setEntry<bool>("assist_kick", false);
    setEntry<bool>("go_manual", false);

    setEntry<bool>("we_just_scored", false);
    setEntry<bool>("wait_for_opponent_kickoff", false);

    // Automatic vision calibration related
    setEntry<string>("calibrate_state", "pitch");
    setEntry<double>("calibrate_pitch_center", 0.0);
    setEntry<double>("calibrate_pitch_step", 1.0);
    setEntry<double>("calibrate_yaw_center", 0.0);
    setEntry<double>("calibrate_yaw_step", 1.0);
    setEntry<double>("calibrate_z_center", 0.0);
    setEntry<double>("calibrate_z_step", 0.01);
}

void BrainTree::tick()
{
    _lastStatus.clear();
    const bool splitEnabled = brain->get_parameter("locator.split_schedule").as_bool();
    if (splitEnabled != localizationSplitWasEnabled) localizationSchedule.clear();
    localizationSplitWasEnabled = splitEnabled;
    if (splitEnabled) {
        localizationTickNs = brain->get_clock()->now().nanoseconds();
        if (!getEntry<bool>("odom_calibrated") || brain->config->get_gt_pose_enabled()) {
            localizationSchedule.clear();
        } else if (localizationSchedule.beginTick(localizationTickNs)) {
            RCLCPP_WARN(brain->get_logger(), "[LOC_SPLIT] ROS时间回退，重新设置调度参考");
        }
    }
    tree.tickOnce();
    if (brain->get_parameter("locator.diagnostics").as_bool()) {
        const auto now = brain->get_clock()->now().nanoseconds();
        if (lastLocalizationDiagNs < 0 || now < lastLocalizationDiagNs || now - lastLocalizationDiagNs >= 5000000000LL) {
            lastLocalizationDiagNs = now;
            RCLCPP_INFO(brain->get_logger(), "[LOC_SCHED] method=TRUSTDIR skipped=%llu attempts=%llu success=%llu last=%s elapsed_ms=%.1f split=%d",
                (unsigned long long)locTrustSkipped, (unsigned long long)locTrustAttempts, (unsigned long long)locTrustSuccess,
                localizationLastMode.c_str(), brain->msecsSince(brain->data->lastSuccessfulLocalizeTime),
                int(brain->get_parameter("locator.split_schedule").as_bool()));
            static const char *names[] = {"1M", "2T", "PT", "LT", "2X", "Border"};
            for (size_t i = 0; i < locGeomAttempts.size(); ++i)
                RCLCPP_INFO(brain->get_logger(), "[LOC_SCHED] method=%s skipped=%llu attempts=%llu success=%llu",
                    names[i], (unsigned long long)locGeomSkipped[i], (unsigned long long)locGeomAttempts[i], (unsigned long long)locGeomSuccess[i]);
        }
    }
    // 在同一次行为树 tick 后读取定位状态；仅诊断，不改变定位结果。
    if (brain->get_parameter("locator.trace_enabled").as_bool()) {
        const auto now = brain->get_clock()->now().nanoseconds();
        const double interval = brain->get_parameter("locator.trace_interval_sec").as_double();
        if (std::isfinite(interval) && interval > 0.0 && interval <= 3600.0 &&
            (lastLocalizationTraceNs < 0 || now < lastLocalizationTraceNs ||
             (now - lastLocalizationTraceNs) * 1e-9 >= interval)) {
            lastLocalizationTraceNs = now;
            const auto &odom = brain->data->robotPoseToOdom;
            const auto &field = brain->data->robotPoseToField;
            const auto &otf = brain->data->odomToField;
            RCLCPP_INFO(brain->get_logger(),
                "[BRAIN_TRACE] t_ns=%lld odom=(%.6f,%.6f,%.6f) field=(%.6f,%.6f,%.6f) otf=(%.6f,%.6f,%.6f) calib=%d",
                (long long)now, odom.x, odom.y, odom.theta, field.x, field.y, field.theta,
                otf.x, otf.y, otf.theta, int(getEntry<bool>("odom_calibrated")));
        }
    }
    buildStrategyPath();
}

void BrainTree::attachTickMonitors()
{
    // tree.subtrees 覆盖含 MainTree 在内的全部子树；回调在第 n 节点 tick 结束后触发，
    // 记录其返回状态。以 this 捕获：监视器生命周期与 BrainTree 一致。
    for (auto &subtree : tree.subtrees)
        for (auto &node : subtree->nodes)
            node->setTickMonitorCallback([this](TreeNode &n, NodeStatus status, std::chrono::microseconds)
                                         { _lastStatus.emplace(&n, status); });
}

void BrainTree::buildStrategyPath()
{
    // 展示过滤：XML 里显式命名（name != registrationName）或动作/条件叶子，
    // 跳过未命名的组合/装饰节点（它们只是结构，不表达策略）。
    auto keep = [](const TreeNode *n) {
        const string &nm = n->name();
        return !nm.empty() && (nm != n->registrationName() ||
                               n->type() == NodeType::ACTION ||
                               n->type() == NodeType::CONDITION);
    };

    // 主链：从根出发，每层跟随本次实际执行的分支；多个候选时优先 RUNNING
    // （正在推进的分支），否则取最后一个被执行者（序列语义下即最深推进的分支）。
    _strategyPath.clear();
    const TreeNode *node = tree.rootNode();
    while (node != nullptr && _lastStatus.count(node) > 0)
    {
        if (node != tree.rootNode() && keep(node))
            _strategyPath.push_back(node->name());

        if (node->type() == NodeType::CONTROL)
        {
            const TreeNode *follow = nullptr;
            for (auto *child : dynamic_cast<const ControlNode *>(node)->children())
            {
                auto it = _lastStatus.find(child);
                if (it == _lastStatus.end()) continue;
                follow = child;
                if (it->second == NodeStatus::RUNNING) break;
            }
            node = follow;
        }
        else if (node->type() == NodeType::DECORATOR || node->type() == NodeType::SUBTREE)
        {
            auto *dec = dynamic_cast<const DecoratorNode *>(node);
            node = dec ? dec->child() : nullptr;
        }
        else
        {
            node = nullptr;
        }
    }

    // 本轮执行过的全部具名/动作节点（按子树/节点声明序，按名字去重）
    _strategyActive.clear();
    unordered_set<string> seen;
    for (auto &subtree : tree.subtrees)
        for (auto &n : subtree->nodes)
            if (keep(n.get()) && _lastStatus.count(n.get()) > 0 && seen.insert(n->name()).second)
                _strategyActive.push_back(n->name());
}

NodeStatus SetVelocity::tick()
{
    double x, y, theta;
    vector<double> targetVec;
    getInput("x", x);
    getInput("y", y);
    getInput("theta", theta);

    auto res = brain->client->setVelocity(x, y, theta);
    return NodeStatus::SUCCESS;
}

NodeStatus StepOnSpot::tick()
{
    std::srand(std::time(0));
    double vx = (std::rand() / (RAND_MAX / 0.02)) - 0.01;

    auto res = brain->client->setVelocity(vx, 0, 0);
    return NodeStatus::SUCCESS;
}

NodeStatus CamTrackBall::tick()
{
    double pitch, yaw, ballX, ballY, deltaX, deltaY;
    // 2026-10-30: 死区 30% → 15%。原值下球在画面中心 60%×60% 区域内时完全
    // 不下发指令，实机观感是“球快出画面了头才动”。15% 让球稍偏即开始跟。
    const double pixToleranceX = brain->config->cameraImageWidth * 15 / 100.;
    const double pixToleranceY = brain->config->cameraImageHeight * 15 / 100.;
    const double xCenter = brain->config->cameraImageWidth / 2;
    const double yCenter = brain->config->cameraImageHeight / 2; 


    // “看见球”= 本帧有检测且位置未过期。只看 ballDetected 会把“刚丢失一帧”
    // 也当成可见；只看 ball_location_known 则会在记忆期内一直信任旧位置。
    const double ballAgeMs = brain->msecsSince(brain->data->ball.timePoint);
    // GT 球没有视觉 boundingBox，走图像框分支会用未初始化的框把 yaw/pitch 推到限位，
    // 故单走相对角度分支（updateBallMemory 已维护 pitchToRobot/yawToRobot）。实机行为不变。
    const bool gtBall = brain->config->get_gt_ball_enabled();
    bool iSeeBall = !gtBall && brain->data->ballDetected && ballAgeMs <= Brain::kBallFreshMs;
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    // 贴身 hint（2026-11-10）：队友报的球位离我 <2 m 或队友自己也在用记忆时只能算“提示”，
    // 不置 ball_location_known、不驱动追球/踢球；唯一用途是把头转向该位置，
    // 让机器人尽快自己看到球，恢复真实检测。
    bool tmBallPosHint = brain->tree->getEntry<bool>("tm_ball_pos_hint");
    if (!(iKnowBallPos || tmBallPosReliable || tmBallPosHint))
        return NodeStatus::SUCCESS;

    // 丢球宽限期按距离分段：近距 <0.6 m 只留 300 ms（range 小时 pitchToRobot 被 asin 限幅
    // 到最低头）；远距放宽到 1500 ms，球短暂出框/被腿挡住时继续朝最后方向找，不立刻切 6 点扫描。
    const double rangeForGrace = iKnowBallPos ? brain->data->ball.range : brain->data->tmBall.range;
    const double lostGraceMs = (rangeForGrace < 0.6) ? 300.0 : 1500.0;
    if (!iSeeBall && ballAgeMs > lostGraceMs)
    {
        // 超过宽限期：保持当前头位，交给 CamFindBall 扫场
        return NodeStatus::SUCCESS;
    }

    // 2026-10-30: 指令节流。本体头部平滑节点每条指令 ~0.5 s 收敛，原来每 tick
    // （~25 ms）就发新目标，平滑被反复重置、越跟越慢；这里限制最小下发间隔。
    static constexpr double kSendIntervalMs = 100.0;
    static rclcpp::Time lastSendTime(0, 0, RCL_ROS_TIME);
    if (lastSendTime.nanoseconds() > 0 && brain->msecsSince(lastSendTime) < kSendIntervalMs)
        return NodeStatus::SUCCESS;

    if (!iSeeBall)
    { 
        // 宽限期内看不见球：朝最后已知位置收敛。节流后每 100 ms 才发一次，
        // 收敛系数 0.01 → 0.15（时间常数 ~0.6 s），否则跟不上。
        const GameObject &trackedBall = iKnowBallPos ? brain->data->ball : brain->data->tmBall;
        if (!std::isfinite(trackedBall.pitchToRobot) || !std::isfinite(trackedBall.yawToRobot))
            return NodeStatus::SUCCESS;
        pitch = brain->data->headPitch + (trackedBall.pitchToRobot - brain->data->headPitch) * 0.15;
        yaw = brain->data->headYaw + (trackedBall.yawToRobot - brain->data->headYaw) * 0.15;
    }
    else {      
        ballX = mean(brain->data->ball.boundingBox.xmax, brain->data->ball.boundingBox.xmin);
        ballY = mean(brain->data->ball.boundingBox.ymax, brain->data->ball.boundingBox.ymin);
        deltaX = ballX - xCenter;
        deltaY = ballY - yCenter; 
        
        if (std::fabs(deltaX) < pixToleranceX && std::fabs(deltaY) < pixToleranceY)
        {
            return NodeStatus::SUCCESS;
        }

        // 2026-10-30: 增益 3.5 → 2.0，跟得更快一些。
        double smoother = 2.0;
        double deltaYaw = deltaX / brain->config->cameraImageWidth * brain->config->depthCameraFovX / smoother;
        double deltaPitch = deltaY / brain->config->cameraImageHeight * brain->config->depthCameraFovY / smoother;

        pitch = brain->data->headPitch + deltaPitch;
        yaw = brain->data->headYaw - deltaYaw;
    }

    // 跟球是连续量（每 100 ms 节流后一帧），minHold 传 0：一旦球有了新观测就该立即可跟。
    brain->client->requestHead(HeadSource::TrackBall, pitch, yaw, 0.0);
    lastSendTime = brain->get_clock()->now();
    return NodeStatus::SUCCESS;
}

CamFindBall::CamFindBall(const string &name, const NodeConfig &config, Brain *_brain) : SyncActionNode(name, config), brain(_brain)
{
    // 2026-11-17: 6 点序列/节拍已搬到 Brain::findSweepTarget()（与 CamFastScan 共用同一相位），
    // 否则两者同拍各发一套目标，头部在两套满行程端点间被反复反向拉扯（实机剧烈晃头）。
}

NodeStatus CamFindBall::tick()
{
    if (brain->data->ballDetected)
    {
        return NodeStatus::SUCCESS;
    } // Currently, all nodes return Success. Returning Failure would affect the execution of subsequent nodes.

    // 目标由 Brain::findSweepTarget 统一给出（与 CamFastScan 同源同相位）。
    // minHold 传一个点位驻留时长：驻留期内同级/更低优先级（含另一套扫描）抢不走出口。
    double pitch, yaw;
    brain->findSweepTarget(pitch, yaw);
    brain->client->requestHead(HeadSource::FindBall, pitch, yaw, brain->findSweepIntervalMs());
    return NodeStatus::SUCCESS;
}

NodeStatus CamScanField::tick()
{
    auto sec = brain->get_clock()->now().seconds();
    auto msec = static_cast<unsigned long long>(sec * 1000);
    double lowPitch, highPitch, leftYaw, rightYaw;
    getInput("low_pitch", lowPitch);
    getInput("high_pitch", highPitch);
    getInput("left_yaw", leftYaw);
    getInput("right_yaw", rightYaw);
    int msecCycle;
    getInput("msec_cycle", msecCycle);
    int sendIntervalMsec = 0;
    getInput("send_interval_msec", sendIntervalMsec);

    int cycleTime = msec % msecCycle;
    double pitch = cycleTime > (msecCycle / 2.0) ? lowPitch : highPitch;
    double yaw = cycleTime < (msecCycle / 2.0) ? (leftYaw - rightYaw) * (2.0 * cycleTime / msecCycle) + rightYaw : (leftYaw - rightYaw) * (2.0 * (msecCycle - cycleTime) / msecCycle) + rightYaw;

    // 降频节流：本体 head 平滑节点每条指令需 ~0.5s 收敛，90Hz 连发会被反复重置导致
    // 幅度衰减。目标值仍按绝对时间连续计算，只按 send_interval_msec 节拍下发采样点，
    // 使本体侧每个航点都能收敛到位（0 表示不节流，每 tick 下发）。
    if (sendIntervalMsec > 0 && sec - _lastScanSendSec < sendIntervalMsec / 1000.0)
    {
        return NodeStatus::SUCCESS;
    }
    _lastScanSendSec = sec;

    // 优先级最低：一旦有球/需要找球，会被立刻抢走（不需要等驻留期）。
    brain->client->requestHead(HeadSource::ScanField, pitch, yaw, sendIntervalMsec);
    return NodeStatus::SUCCESS;
}

NodeStatus Chase::tick()
{
    auto log = [=](string msg) {
        brain->log->debug("Chase4", msg);
    };
    log("ticked");
    
    double vxLimit, vyLimit, vthetaLimit, dist, safeDist;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("dist", dist);
    getInput("safe_dist", safeDist);

    bool avoidObstacle = brain->config->get_avoid_during_chase();
    double oaSafeDist = brain->config->get_chase_ao_safe_dist();

    if (
        brain->config->get_limit_near_ball_speed()
        && brain->data->ball.range < brain->config->get_near_ball_range()
    ) {
        vxLimit = min(brain->config->get_near_ball_speed_limit(), vxLimit);
    }

    double ballRange = brain->data->ball.range;
    double ballYaw = brain->data->ball.yawToRobot;
    double kickDir = brain->data->kickDir;
    double theta_br = atan2(
        brain->data->robotPoseToField.y - brain->data->ball.posToField.y,
        brain->data->robotPoseToField.x - brain->data->ball.posToField.x
    );
    double theta_rb = brain->data->robotBallAngleToField;
    auto ballPos = brain->data->ball.posToField;


    double vx, vy, vtheta;
    Pose2D target_f, target_r; 
    static string targetType = "direct"; 
    static double circleBackDir = 1.0; 
    double dirThreshold = M_PI / 2;
    if (targetType == "direct") dirThreshold *= 1.2;


    // Calculate target point
    if (fabs(toPInPI(kickDir - theta_rb)) < dirThreshold) {
        log("targetType = direct");
        targetType = "direct";
        target_f.x = ballPos.x - dist * cos(kickDir);
        target_f.y = ballPos.y - dist * sin(kickDir);
    } else {
        targetType = "circle_back";
        double cbDirThreshold = 0.0; 
        cbDirThreshold -= 0.2 * circleBackDir; 
        circleBackDir = toPInPI(theta_br - kickDir) > cbDirThreshold ? 1.0 : -1.0;
        log(format("targetType = circle_back, circleBackDir = %.1f", circleBackDir));
        double tanTheta = theta_br + circleBackDir * acos(min(1.0, safeDist/max(ballRange, 1e-5))); 
        target_f.x = ballPos.x + safeDist * cos(tanTheta);
        target_f.y = ballPos.y + safeDist * sin(tanTheta);
    }
    target_r = brain->data->field2robot(target_f);
            
    double targetDir = atan2(target_r.y, target_r.x);
    double distToObstacle = brain->distToObstacle(targetDir);
    // 避障决策的 INFO 观测（1 Hz 限频）。Chase 原有的 "avoid obstacle" 是 debug 级，
    // 默认不进 /tmp/brain.log，实机上无法区分"未触发"与"未打印"。
    // 判据字段：trig=1 已进绕行分支；ok=1 表示限幅后方向可用；ok=0 为减速/停车。
    static rclcpp::Time lastAvoidLog = brain->get_clock()->now();
    const bool avoidLogNow = brain->msecsSince(lastAvoidLog) > 1000;
    if (avoidObstacle && distToObstacle < oaSafeDist) {
        log("avoid obstacle");
        // 只允许在相机 FOV 内偏转：FOV 外栅格恒返回“安全”(1e9)，直接采用
        // calcAvoidDir 会得到指向盲区的绕行角；限幅后仍受阻则减速直行。
        // 绕行速度已参数化（obstacle_avoidance.avoid_speed）：原为硬编码 0.5，
        // 它不随 vx_limit/XML 限速变化，提速时须单独调这一项。
        const double speed = brain->config->get_avoid_speed();
        const double maxOffset = deg2rad(brain->config->get_avoid_max_offset_deg());
        double avoidDir = 0;
        const bool dirOk = brain->calcSafeAvoidDir(targetDir, oaSafeDist, maxOffset, avoidDir);
        bool quantized = false;
        if (dirOk) {
            vx = speed * cos(avoidDir);
            vy = speed * sin(avoidDir);
            // setVelocity 会把 <min_vy 的分量抬到 min_vy，实际转向角远大于决策角
            // （实测 9.2°→31.5°、-2.9°→-31°），会造成方向振荡。
            // 表达不出来的微偏转直接归零，用略低的 vx 表示“减速直行”。
            if (fabs(vy) < brain->config->get_min_vy()) {
                vy = 0.0;
                vx = speed * 0.7;
                quantized = true;
            }
            vtheta = ballYaw;
        } else {
            // 贴身区或 FOV 内绕不开：贴近时停车，稍远时半速减速。
            // 不能只半速直行——以 0.25 m/s 逼近 1.3 m 的目标只需 5 s 就会撞上。
            vx = (distToObstacle < brain->config->get_avoid_min_clearance_m()) ? 0.0 : speed * 0.5;
            vy = 0.0;
            vtheta = ballYaw;
        }
        if (avoidLogNow) {
            lastAvoidLog = brain->get_clock()->now();
            brain->log->log("chase/avoid", format("trig=1 targetDir=%.2f dist=%.2f safe=%.2f dir=%.2f ok=%d quant=%d vx=%.2f vy=%.2f",
                targetDir, distToObstacle, oaSafeDist, avoidDir, dirOk ? 1 : 0, quantized ? 1 : 0, vx, vy));
        }
    } else {
        // 接球段速度：用刹车模型按“到目标点的剩余距离”限速。旧写法 min(vxLimit, ball.range)
        // 相当于 1 m/s per meter，在 2 m/s 档位最后 1 m 只有 1.0 的上限、制动距离不够，
        // 实测会冲过球/冲过头。圆弧绕后另受“可跟踪角速度”约束，否则 ω=v/r 超限绕不回来。
        const double toTarget = max(0.0, ballRange - dist);
        double approachCap = brain->brakeSpeed(toTarget);
        if (targetType == "circle_back") {
            approachCap = min(approachCap, brain->config->get_vtheta_limit() * max(0.3, safeDist));
        }
        vx = min(vxLimit, approachCap);
        vy = 0;
        vtheta = targetDir;
        if (fabs(targetDir) < 0.1 && ballRange > 2.0) vtheta = 0.0;
        vx *= sigmoid((fabs(vtheta)), 1, 3); 
    }

    vx = cap(vx, vxLimit, -vxLimit);
    vy = cap(vy, vyLimit, -vyLimit);
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);

    // 速度包络（2026-11-17）：节点限速只是“上限”，真正的行进速度还要看清距。
    // 放在让位之前：让位速度是脱离纠缠用的，不参与包络。vx 是机体系前向量（vy 恒 0），
    // 故障碍清距取机体系前向 0。
    {
        const double envCap = brain->speedEnvelopeCap(0.0, "chase");
        if (vx > envCap) vx = envCap;
    }

    // 队友贴身单侧让位：Chase 只看深度栅格（不含队友坐标），双 lead 瞬态下没有去冲突。
    // 由 (cost, id) 仲裁 + 0.5 m 硬门限决定谁退，退出时侧向切出；提前量 1.2 m（接近速度可达
    // 1.2 m/s，0.7 m 触发只留 0.5 s 来不及）。球已进 0.8 m 踢球窗时不干预。
    {
        double yieldVx, yieldVy, yieldVtheta;
        // heading 传“我到追球目标点”的方向：只对挡在这条路线上的队友让位
        const double chaseHeading = atan2(
            target_f.y - brain->data->robotPoseToField.y,
            target_f.x - brain->data->robotPoseToField.x);
        if (brain->calcChaseYieldVelocity(yieldVx, yieldVy, yieldVtheta, 1.0, 2.0, 1.2, chaseHeading)) {
            brain->client->setVelocity(yieldVx, yieldVy, yieldVtheta);
            return NodeStatus::SUCCESS;
        }
    }

    static double smoothVx = 0.0;
    static double smoothVy = 0.0;
    static double smoothVtheta = 0.0;
    smoothVx = smoothVx * 0.7 + vx * 0.3;
    smoothVy = smoothVy * 0.7 + vy * 0.3;
    smoothVtheta = smoothVtheta * 0.7 + vtheta * 0.3;

    brain->client->setVelocity(vx, vy, vtheta);
    return NodeStatus::SUCCESS;
}

NodeStatus SimpleChase::tick()
{
    double stopDist, stopAngle, vyLimit, vxLimit;
    getInput("stop_dist", stopDist);
    getInput("stop_angle", stopAngle);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);

    if (!brain->tree->getEntry<bool>("ball_location_known"))
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vx = brain->data->ball.posToRobot.x;
    double vy = brain->data->ball.posToRobot.y;
    double vtheta = yawTrackVtheta(brain, brain->data->ball.yawToRobot);

    double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
    vx *= linearFactor;
    vy *= linearFactor;

    vx = cap(vx, vxLimit, -1.0);    
    vy = cap(vy, vyLimit, -vyLimit); 

    if (brain->data->ball.range < stopDist)
    {
        vx = 0;
        vy = 0;
    }

    brain->client->setVelocity(vx, vy, vtheta);
    return NodeStatus::SUCCESS;
}


NodeStatus GoToFreekickPosition::onStart() {
    _isInFinalAdjust = false;
    return NodeStatus::RUNNING;
}

NodeStatus GoToFreekickPosition::onRunning() {

    string side;
    getInput("side", side);
    if (side !="attack" && side != "defense") return NodeStatus::SUCCESS;
    
    Pose2D targetPose;
    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;

    double kickDir = brain->data->kickDir;
    double defenseDir = atan2(ballPos.y, ballPos.x + fd.length / 2);
    bool stanceAligned = false;   // 主罚者站位是否已按“沿 kickDir 收缩”重解（见下）
    if (side == "attack") {
       double dist;
       getInput("attack_dist", dist);
        
       if (brain->data->myStrikerIDRank == 0) {
        // 判罚点贴底线/边线时球后站位点会落到场外；硬夹 x/y 会让站位滑到球的斜前方，对齐角
        // 丢失后 reachedKickDir 永不满足。改为沿“球→站位”射线收缩距离——机器人→球方位仍严格
        // 等于 kickDir，只把距离收进场内可达范围（留 0.05 m 边距）。
        double ux = cos(kickDir), uy = sin(kickDir);
        double dMax = dist;
        if (ux > 1e-9)       dMax = min(dMax, (ballPos.x + fd.length / 2.0 - 0.05) / ux);
        else if (ux < -1e-9) dMax = min(dMax, (fd.length / 2.0 - 0.05 - ballPos.x) / (-ux));
        if (uy > 1e-9)       dMax = min(dMax, (ballPos.y + fd.width / 2.0 - 0.05) / uy);
        else if (uy < -1e-9) dMax = min(dMax, (fd.width / 2.0 - 0.05 - ballPos.y) / (-uy));
        if (dMax > 0.15) {   // 收缩后仍留得出起码站位距离才用重解，否则退回统一 clamp 兜底
            dist = dMax;
            stanceAligned = true;
        }
        targetPose.x = ballPos.x - dist * cos(kickDir);
        targetPose.y = ballPos.y - dist * sin(kickDir);
        targetPose.theta = kickDir;
       } else if (brain->data->myStrikerIDRank == 1) {
        targetPose.x = ballPos.x - 2.0 * cos(defenseDir);
        targetPose.y = ballPos.y - 2.0 * sin(defenseDir);
        targetPose.theta = defenseDir;
        } else if (brain->data->myStrikerIDRank == 2) {
            targetPose.x = - fd.length / 2.0 + fd.penaltyDist;
            targetPose.y = fd.goalAreaWidth / 2.0;
        } else if (brain->data->myStrikerIDRank == 3) {
            targetPose.x = - fd.length / 2.0 + fd.penaltyDist;
            targetPose.y = - fd.goalAreaWidth / 2.0;
        }
    } else if (side == "defense") {
        if (brain->data->myStrikerIDRank == 0) {
            targetPose.x = ballPos.x - 3.0 * cos(defenseDir);  // Changed from 2 to 3, defensive player is farther from the ball
            targetPose.y = ballPos.y - 2.5 * sin(defenseDir);
            targetPose.theta = defenseDir;
           } else if (brain->data->myStrikerIDRank == 1) {
            targetPose.x = ballPos.x - 3.5 * cos(defenseDir);
            targetPose.y = ballPos.y - 4.0 * sin(defenseDir);
            targetPose.theta = defenseDir;
            } else if (brain->data->myStrikerIDRank == 2) {
                targetPose.x = - fd.length / 2.0 + fd.penaltyDist;
                targetPose.y = fd.goalAreaWidth / 2.0;
            } else if (brain->data->myStrikerIDRank == 3) {
                targetPose.x = - fd.length / 2.0 + fd.penaltyDist;
                targetPose.y = - fd.goalAreaWidth / 2.0;
            }
    }

    // 判罚点靠近底线/边线时，“站到球后/挡在球与球门之间”的几何解会落到场外，统一收进场内
    // 并留 0.3 m 边距；主罚者站位已沿 kickDir 重解，跳过 clamp 以免再次破坏起脚对齐。
    if (!stanceAligned) {
        targetPose.x = cap(targetPose.x, fd.length / 2.0 - 0.3, - fd.length / 2.0 + 0.3);
        targetPose.y = cap(targetPose.y, fd.width / 2.0 - 0.3, - fd.width / 2.0 + 0.3);
    }

    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    double deltaDir = toPInPI(targetPose.theta - robotPose.theta);


    if ( // Considered to have reached the target position
        dist < 0.2 
        && fabs(deltaDir) < 0.1
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }
    
    if (!brain->config->get_enable_obstacle_avoidance() || dist < 1.0 || _isInFinalAdjust) {
        _isInFinalAdjust = true; // Entering the final adjustment phase
        auto targetPose_r = brain->data->field2robot(targetPose);

        double vx = targetPose_r.x;
        double vy = targetPose_r.y;
        double vtheta = brain->data->ball.yawToRobot * 2.0; // The larger the multiplier, the faster the rotation

        double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); // When the distance is far, prioritize turning
        vx *= linearFactor;
        vy *= linearFactor;

        // Prevent collision with the ball
        Line path = {robotPose.x, robotPose.y, targetPose.x, targetPose.y};
        if (
            pointMinDistToLine(Point2D({ballPos.x, ballPos.y}), path) < 0.5
            && brain->data->ball.range < 1.0
        ) {
            vx = min(0.0, vx);
            vy = vy >= 0 ? vy + 0.1: vy - 0.1;
        }

        double vxLimit, vyLimit;
        getInput("vx_limit", vxLimit);
        getInput("vy_limit", vyLimit);
        vx = cap(vx, vxLimit, -0.4);     // Further limit speed
        vy = cap(vy, vyLimit, -vyLimit);     // Further limit speed
        

        brain->client->setVelocity(vx, vy, vtheta);
        return NodeStatus::RUNNING;
    }

    double longRangeThreshold = 1.4;
    double turnThreshold = 0.4;
    double vxLimit = 0.6;
    double vyLimit = 0.5;
    double vthetaLimit = 1.5;
    bool avoidObstacle = true;
    brain->client->moveToPoseOnField3(targetPose.x, targetPose.y, targetPose.theta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, 0.2, 0.2, 0.1, avoidObstacle);

    return NodeStatus::RUNNING;
}
void GoToFreekickPosition::onHalted() {
}

NodeStatus GoToGoalBlockingPosition::tick() {
    
    double distTolerance = getInput<double>("dist_tolerance").value();
    double thetaTolerance = getInput<double>("theta_tolerance").value();
    double distToGoalline = getInput<double>("dist_to_goalline").value();

    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;

    string curRole = brain->tree->getEntry<string>("player_role");
    const bool isGk = curRole != "striker";

    // ---- 球速预测（2026-11-16，门将拦截第 1 档）----
    // data->ball 是最近一次检测的位置，本身没有速度：先把球位按估计速度外推到“现在”，
    // 再据此求“过拦截线点”，替掉纯几何投影（静止球两者等价，滚动的球投影永远慢半拍）。
    // 陈旧保护：超过 gk_ball_stale_ms 没有新检测就不再追旧球位（球位记忆里保留的是 1.2 s
    // 前的点），冻结上次目标原地守门。
    const double ballAgeMs = brain->msecsSince(brain->data->ball.timePoint);
    const double staleMs = brain->get_parameter_or("strategy.gk_ball_stale_ms", 500.0);
    const double predMaxAgeMs = brain->get_parameter_or("strategy.gk_ball_pred_max_age_ms", 400.0);
    // 预判门限（2026-11-17）：原硬编码 0.35 m/s / TTI<2 s 会漏掉慢速地滚球。
    // 50 号机日志：t=276 s 球以 1.9 m/s 滚向门，2.44 s 后过线 y=+1.41，门将原地不动 4 s。
    const double predMinSpeed = brain->get_parameter_or("strategy.gk_pred_min_speed", 0.25);
    const double predMaxTTI = brain->get_parameter_or("strategy.gk_pred_max_tti_s", 3.5);
    const bool ballStale = ballAgeMs > staleMs;
    const bool estValid = brain->tree->getEntry<bool>("ball_est_valid") && ballAgeMs <= predMaxAgeMs;
    double bvx = 0.0, bvy = 0.0;
    if (isGk && estValid) {
        bvx = brain->tree->getEntry<double>("ball_vel_x");
        bvy = brain->tree->getEntry<double>("ball_vel_y");
    }

    // 目标时间基准：冻结分支与正常分支都要“消费”本拍，否则解冻后 dt 过大、限幅直接失效。
    const auto nowTarget = brain->get_clock()->now();
    double dtTarget = hasLastTarget_ ? (nowTarget - lastTargetTime_).seconds() : 0.0;
    if (!(dtTarget > 0.0 && dtTarget < 0.3)) dtTarget = 0.0;
    lastTargetTime_ = nowTarget;

    Pose2D targetPose;
    targetPose.x = isGk ? (- fd.length / 2.0 + distToGoalline)
            : (std::max(- fd.length / 2.0 + distToGoalline, ballPos.x - 1.5));

    if (isGk && ballStale && hasLastTarget_) {
        // 球位已过期：拿旧位置重算会把门将一路拽向 2~3 s 前的球，改为冻结上次目标。
        targetPose.x = lastTargetX_;
        targetPose.y = lastTargetY_;
    } else {
        // 球位外推到当前时刻（age 已在上面用 pred_max_age_ms 卡住）；前锋分支保持原样。
        double bx = ballPos.x, by = ballPos.y;
        if (isGk) {
            bx += bvx * (ballAgeMs / 1000.0);
            by += bvy * (ballAgeMs / 1000.0);
        }

        const double xLine = - fd.length / 2.0 + distToGoalline;
        const double ballSpeed = std::hypot(bvx, bvy);
        bool crossValid = false;
        double yCross = 0.0;
        if (isGk && ballSpeed > predMinSpeed && bvx < -0.2 && bx > xLine) {
            const double tCross = (xLine - bx) / bvx;
            if (tCross > 0.0 && tCross < predMaxTTI) {
                yCross = by + bvy * tCross;
                crossValid = true;
            }
        }

        if (isGk) {
            // 站位点 = 球到两门柱射线的角平分线与拦截线 x=xLine 的交点（2026-11-17）。
            // 原“球→门心”射线在侧翼会让近柱一侧空出更多（50 号机实测最坏偏差 1.55 m）；
            // 平分线对两柱是对称的最小最大偏差站位。
            const double pX = -fd.length / 2.0 - bx;   // 球→门线的 x 分量（本方门在 -x）
            const double pLy = fd.goalWidth / 2.0 - by;  // 球→左门柱(+y)
            const double pRy = -fd.goalWidth / 2.0 - by; // 球→右门柱(-y)
            const double nL = std::hypot(pX, pLy);
            const double nR = std::hypot(pX, pRy);
            bool bisectorOk = false;
            double yBisector = 0.0;
            if (bx > xLine && nL > 1e-6 && nR > 1e-6) {
                const double ux = pX / nL + pX / nR;
                const double uy = pLy / nL + pRy / nR;
                const double un = std::hypot(ux, uy);
                if (un > 1e-6 && ux < 0.0) {  // 平分线必须指向本方门
                    const double s = (xLine - bx) / (ux / un);
                    yBisector = by + (uy / un) * s;
                    bisectorOk = std::isfinite(yBisector);
                }
            }
            targetPose.y = bisectorOk ? yBisector
                : (by > 0 ? fd.goalWidth / 4.0 : -fd.goalWidth / 4.0);
            targetPose.y = cap(targetPose.y, fd.penaltyAreaWidth / 2.0, -fd.penaltyAreaWidth / 2.0);
        } else {
            if (bx + fd.length / 2.0 < distToGoalline) {
                targetPose.y = by > 0 ? fd.goalWidth / 2.0 : -fd.goalWidth / 2.0;
            } else {
                targetPose.y = by * distToGoalline / (bx + fd.length / 2.0);
                targetPose.y = cap(targetPose.y, fd.goalWidth / 2.0, -fd.goalWidth / 2.0);
            }
        }
        if (crossValid) {
            // 交点只夹到“门宽 + 0.4 m”：射向门柱外侧的球不追出场；x 锁在拦截线
            targetPose.y = cap(yCross, fd.goalWidth / 2.0 + 0.4, -(fd.goalWidth / 2.0 + 0.4));
            targetPose.x = xLine;
        }
        if (isGk) {
            // 目标点速率限幅（2026-11-17）：定位（odom→field）实测每 10 s 跳一次 >0.3 m
            // （最大 5.38 m），会把目标点整体平移，指令随之反向/空转（实测 cmd vy=-0.40
            // 只走 -0.02，下一拍又 vx=+0.60 回位）。把目标点变化摊成 ≤ gk_target_track_mps
            // 的平滑跟随；它同时限制了“预判过线点”的跳变幅度，与门将横移能力同量级。
            const double trackMps = brain->get_parameter_or("strategy.gk_target_track_mps", 0.6);
            if (hasLastTarget_ && dtTarget > 1e-3 && trackMps > 0.0) {
                const double dMax = trackMps * dtTarget;
                targetPose.y = lastTargetY_ + cap(targetPose.y - lastTargetY_, dMax, -dMax);
            }
            lastTargetX_ = targetPose.x;
            lastTargetY_ = targetPose.y;
            hasLastTarget_ = true;
        }
    }

    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    bool atTarget = dist < distTolerance;
    if ( // Considered to have reached the target position
        atTarget
        && fabs(brain->data->ball.yawToRobot) < thetaTolerance
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    auto targetPose_r = brain->data->field2robot(targetPose);
    double vx = targetPose_r.x;
    double vy = targetPose_r.y;
    double vtheta = yawTrackVtheta(brain, brain->data->ball.yawToRobot);

    if (atTarget) {
        // 位置已到位但尚未面向球：原地转向对准（平移清零，
        // 避免 min_vx/vy 下限把小偏差放大成横向乱飘）
        vx = 0.0;
        vy = 0.0;
    }


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    vx = cap(vx, vxLimit, -vxLimit);    
    vy = cap(vy, vyLimit, -vyLimit);    

    // 定位跳变门（2026-11-17）：odom→field 每 10 s 跳一次 >0.3 m（最大 5.38 m），跳变会让
    // “机体系目标误差”单拍突变 0.3~0.9 m，而走路每拍只走 <0.02 m。判为跳变时本拍沿用
    // 上拍指令，不把跳变变成一次反向/空转（50 号机实测 cmd vy=-0.40 实测只走 -0.02，
    // 下一拍又 vx=+0.60 回位）。持续跳变超 0.35 s 视为真校正，正常采纳。
    if (isGk) {
        const double errJump = std::hypot(targetPose_r.x - lastErrX_, targetPose_r.y - lastErrY_);
        // 只在“上一拍刚跑过”时判跳变：节点刚被重新激活（decision 切换）时误差本来就大，
        // 那不是定位跳变，不能沿用旧指令。
        const bool recentCmd = hasLastCmd_ && brain->msecsSince(lastCmdTime_) < 150.0;
        const bool jumpDetected = recentCmd && errJump > 0.25;
        if (jumpDetected) {
            if (!jumping_) {
                jumping_ = true;
                jumpStart_ = brain->get_clock()->now();
            }
            const bool holdExpired = brain->msecsSince(jumpStart_) > 350.0;
            if (!holdExpired) {
                vx = lastCmdVx_;
                vy = lastCmdVy_;
                vtheta = lastCmdVtheta_;
            } else {
                lastErrX_ = targetPose_r.x;
                lastErrY_ = targetPose_r.y;
                lastCmdVx_ = vx;
                lastCmdVy_ = vy;
                lastCmdVtheta_ = vtheta;
                lastCmdTime_ = brain->get_clock()->now();
                jumping_ = false;
            }
        } else {
            jumping_ = false;
            lastErrX_ = targetPose_r.x;
            lastErrY_ = targetPose_r.y;
            lastCmdVx_ = vx;
            lastCmdVy_ = vy;
            lastCmdVtheta_ = vtheta;
            lastCmdTime_ = brain->get_clock()->now();
            hasLastCmd_ = true;
        }
    }
    
    // 门将站位是唯一需要更宽横移的节点：把 XML 的 vy_limit 透传给 setVelocity 覆盖全局
    // robot.vy_limit（0.4），前锋分支仍走全局上限，不影响其他角色。
    // accel 同理：全局 1.2 m/s² 从 0 到 0.6 要 0.5 s，门将改走 gk_accel_vy（默认 2.5）。
    const double gkAccelVy = brain->get_parameter_or("strategy.gk_accel_vy", 2.5);
    brain->client->setVelocity(vx, vy, vtheta, isGk ? vyLimit : -1.0, isGk ? gkAccelVy : -1.0);
    return NodeStatus::SUCCESS;
}

NodeStatus Assist::tick() {
    auto log = [=](string msg) {
        brain->log->debug("Assist", msg);
    };
    log("ticked");

    double distTolerance = getInput<double>("dist_tolerance").value();
    double thetaTolerance = getInput<double>("theta_tolerance").value();
    double distToGoalline = getInput<double>("dist_to_goalline").value();

    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;
    string curRole = brain->tree->getEntry<string>("player_role");

    bool isSecondary = false; 
    bool has2Assists = false;
    int selfIdx = brain->config->get_player_id() - 1;
    for (int i = 0; i < MAX_NUM_PLAYERS; i++) {
        if (i == selfIdx) continue; 

        auto tmStatus = brain->data->tmStatus[i];
        if (!tmStatus.isAlive) continue; 
        if (tmStatus.isLead) continue; 
        if (tmStatus.role != "striker") continue; 

        has2Assists = true;
        log("2 assists found");
        if (tmStatus.robotPoseToField.x > robotPose.x) {
            log("i am secondary");
            isSecondary = true; 
        }
    }
    log(format("has2Assists: %d, isSecondary: %d", has2Assists, isSecondary));


    Pose2D targetPose;
    // GK 管辖区（球 x < -L/2+penaltyAreaLength+1.0）：球进自家后场后由 GK 清球，两台前锋
    // 就近分工——离本方门更近的退守门线前补门，另一台退中场接应位等反击，避免门前只留 GK。
    // 原“球前 2m/4m”公式经 floor 后会在球进后场时塌到 GK 站位点，前锋全挤在门前。
    bool gkZone = ballPos.x < -fd.length / 2.0 + fd.penaltyAreaLength + 1.0;
    if (gkZone) {
        // 门将状态仲裁（2026-11-16）：门将在禁区里贴球时门前已有人，前锋不再穿过去“补位”
        bool gkAlive = false, gkHandling = false;
        double gkX = 0.0, gkY = 0.0, gkBall = 1e9;
        for (int i = 0; i < MAX_NUM_PLAYERS; i++) {
            if (i == selfIdx) continue;
            auto &tm = brain->data->tmStatus[i];
            if (tm.role != "goal_keeper" || !tm.isAlive) continue;
            if (brain->msecsSince(tm.timeLastCom) > 1000) continue;
            gkAlive = true;
            gkX = tm.robotPoseToField.x;
            gkY = tm.robotPoseToField.y;
            gkBall = tm.ballRange;
            gkHandling = gkBall < 1.5 && gkX < -fd.length / 2.0 + fd.penaltyAreaLength + 0.5;
            break;
        }
        // 门前协防分配（去中心化，两台独立计算须互斥且一致）：
        // 到本方门中心距离最近的前锋守门前；队友明显更近（>0.5m）或距离接近（<0.5m 死区）
        // 但 player_id 更小时让位——死区按 id 裁决，保证两机算出同一结果（恰有一台去门前）。
        bool goFront = true;
        double myGoalDist = norm(robotPose.x + fd.length / 2.0, robotPose.y);
        for (int i = 0; i < MAX_NUM_PLAYERS; i++) {
            if (i == selfIdx) continue;
            auto &tm = brain->data->tmStatus[i];
            if (tm.role != "striker" || !tm.isAlive) continue;
            if (brain->msecsSince(tm.timeLastCom) > 1000) continue; // 失联队友不作为分配依据
            double tmGoalDist = norm(tm.robotPoseToField.x + fd.length / 2.0, tm.robotPoseToField.y);
            if (tmGoalDist < myGoalDist - 0.5) {
                goFront = false; // 队友明显更近，门前让给他
                break;
            }
            if (tmGoalDist <= myGoalDist + 0.5 && i + 1 < brain->config->get_player_id()) {
                goFront = false; // 距离接近时按 player_id 小者优先（两机视角一致）
                break;
            }
        }
        if (gkHandling) {
            targetPose.x = -1.2;
            targetPose.y = (brain->config->get_player_id() % 2 == 0) ? 1.5 : -1.5;
        } else if (goFront) {
            // 门前补位：门将在场时退到禁区线内 0.6 m 并偏侧，避开原门线点穿过门将的路线
            targetPose.x = gkAlive ? (-fd.length / 2.0 + fd.penaltyAreaLength - 0.6)
                                   : (-fd.length / 2.0 + 0.6);
            double frontDenom = max(ballPos.x + fd.length / 2.0, 0.5);
            double baseY = ballPos.y * (targetPose.x + fd.length / 2.0) / frontDenom;
            if (gkAlive) {
                const double yA = baseY + 1.0, yB = baseY - 1.0;
                baseY = fabs(yA - gkY) >= fabs(yB - gkY) ? yA : yB;
            }
            targetPose.y = cap(baseY, fd.goalWidth / 2.0 - 0.2, -fd.goalWidth / 2.0 + 0.2);
        } else {
            targetPose.x = -1.2;
            targetPose.y = (brain->config->get_player_id() % 2 == 0) ? 1.5 : -1.5;
        }
        static rclcpp::Time lastGkLog = brain->get_clock()->now();
        if (brain->msecsSince(lastGkLog) > 1000) {
            lastGkLog = brain->get_clock()->now();
            RCLCPP_INFO(brain->get_logger(),
                "[assist_gk] branch=%s gkAlive=%d gkBall=%.2f gk=(%.2f,%.2f) target=(%.2f,%.2f) ball=(%.2f,%.2f)",
                gkHandling ? "mid" : (goFront ? "cover" : "mid2"), gkAlive ? 1 : 0, gkBall, gkX, gkY,
                targetPose.x, targetPose.y, ballPos.x, ballPos.y);
        }
    } else {
        targetPose.x = isSecondary ? ballPos.x - 4.0 : ballPos.x - 2.0;
    targetPose.x = max(targetPose.x, - fd.length / 2.0 + distToGoalline); 
    // 球贴在我方底线附近时（球心未过出界判定线，会长时间停在门线上），
    // 球门中心→球的投影线近乎竖直、分母趋零，接应点 y 会被甩到无穷把机器人带出场边，
    // 这里给分母设下限，并统一把接应点限制在场内（留 0.3 m 边距）
    double assistDenom = max(ballPos.x + fd.length / 2.0, 0.5);
    targetPose.y = ballPos.y * (targetPose.x + fd.length / 2.0) / assistDenom;
    if (has2Assists) { 
        targetPose.y += isSecondary ? - 0.5 : 0.5;
    }
    }
    targetPose.y = cap(targetPose.y, fd.width / 2.0 - 0.3, - fd.width / 2.0 + 0.3);


    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);

    // 队友贴身单侧让位：贴近最近队友时侧向切出，让位期间不判定到位，避免互相顶住
    // （实现在 Brain::calcTeammateSeparationVelocity）。提前量 1.2 m + 0.6 m/s：0.7 m/0.3 m/s
    // 只能在机身重叠后“维持不死锁”，挡不住 assist 全速走向接应点。
    double sepVx, sepVy, sepVtheta;
    const double assistHeading = atan2(targetPose.y - robotPose.y, targetPose.x - robotPose.x);
    if (brain->calcTeammateSeparationVelocity(sepVx, sepVy, sepVtheta, 2.0, 1.0, assistHeading)) {
        brain->client->setVelocity(sepVx, sepVy, sepVtheta);
        return NodeStatus::SUCCESS;
    }
    if ( 
        dist < distTolerance
        && fabs(brain->data->ball.yawToRobot) < thetaTolerance
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vx, vy, vtheta;
    auto targetPose_r = brain->data->field2robot(targetPose);
    double targetDir = atan2(targetPose_r.y, targetPose_r.x);

    // 走廊前瞻避让（2026-11-16）：队友在“我→目标”走廊内时先偏转绕行，不等贴身再切出
    {
        constexpr double CORRIDOR_LEN = 3.0;
        constexpr double CORRIDOR_HALF_W = 0.9;
        constexpr double DODGE_DEG = 60.0;
        const double headingF = atan2(targetPose.y - robotPose.y, targetPose.x - robotPose.x);
        const double ch = cos(headingF), sh = sin(headingF);
        double nearAlong = 1e9, nearLateral = 0.0;
        for (int i = 0; i < MAX_NUM_PLAYERS; i++) {
            if (i == selfIdx) continue;
            auto &tm = brain->data->tmStatus[i];
            if (!tm.isAlive || brain->msecsSince(tm.timeLastCom) > 1000) continue;
            const double dx = tm.robotPoseToField.x - robotPose.x;
            const double dy = tm.robotPoseToField.y - robotPose.y;
            const double along = dx * ch + dy * sh;
            const double lateral = -dx * sh + dy * ch;
            if (along <= 0.3 || along > CORRIDOR_LEN || fabs(lateral) > CORRIDOR_HALF_W) continue;
            if (along < nearAlong) { nearAlong = along; nearLateral = lateral; }
        }
        if (nearAlong < 1e8) {
            // 往队友另一侧绕；若那一侧更贴边则换侧
            double side = (nearLateral > 0) ? -1.0 : 1.0;
            auto sideClearance = [&](double s) {
                const double a = headingF + s * deg2rad(DODGE_DEG);
                return min(fd.length / 2.0 - fabs(robotPose.x + 1.5 * cos(a)),
                           fd.width / 2.0 - fabs(robotPose.y + 1.5 * sin(a)));
            };
            if (sideClearance(side) < sideClearance(-side)) side = -side;
            const double ang = side * deg2rad(DODGE_DEG);
            const double rx = targetPose_r.x, ry = targetPose_r.y;
            targetPose_r.x = rx * cos(ang) - ry * sin(ang);
            targetPose_r.y = rx * sin(ang) + ry * cos(ang);
            targetDir = toPInPI(targetDir + ang);
            static rclcpp::Time lastDodgeLog = brain->get_clock()->now();
            if (brain->msecsSince(lastDodgeLog) > 1000) {
                lastDodgeLog = brain->get_clock()->now();
                RCLCPP_INFO(brain->get_logger(), "[assist_dodge] tmAlong=%.2f tmLat=%.2f side=%+.0f target=(%.2f,%.2f)",
                            nearAlong, nearLateral, side, targetPose.x, targetPose.y);
            }
        }
    }

    double distToObstacle = brain->distToObstacle(targetDir);

    bool avoidObstacle = brain->config->get_avoid_during_chase();
    double oaSafeDist = brain->config->get_chase_ao_safe_dist();

    static rclcpp::Time lastAvoidLogAssist = brain->get_clock()->now();
    const bool avoidLogNowAssist = brain->msecsSince(lastAvoidLogAssist) > 1000;
    if (avoidObstacle && distToObstacle < oaSafeDist) {
        log("avoid obstacle");
        // 同 Chase：绕行角夹在相机 FOV 内，否则会被栅格外的 1e9 “安全”值引入盲区
        const double speed = brain->config->get_avoid_speed();
        const double maxOffset = deg2rad(brain->config->get_avoid_max_offset_deg());
        double avoidDir = 0;
        const bool dirOk = brain->calcSafeAvoidDir(targetDir, oaSafeDist, maxOffset, avoidDir);
        bool quantized = false;
        if (dirOk) {
            vx = speed * cos(avoidDir);
            vy = speed * sin(avoidDir);
            // 同 Chase：微偏转被 min_vy 放大后会变成急转，表达不出来就归零
            if (fabs(vy) < brain->config->get_min_vy()) {
                vy = 0.0;
                vx = speed * 0.7;
                quantized = true;
            }
            vtheta = brain->data->ball.yawToRobot;
        } else {
            // 同 Chase：贴身区停车，稍远半速
            vx = (distToObstacle < brain->config->get_avoid_min_clearance_m()) ? 0.0 : speed * 0.5;
            vy = 0.0;
            vtheta = brain->data->ball.yawToRobot;
        }
        if (avoidLogNowAssist) {
            lastAvoidLogAssist = brain->get_clock()->now();
            brain->log->log("assist/avoid", format("trig=1 targetDir=%.2f dist=%.2f safe=%.2f dir=%.2f ok=%d quant=%d vx=%.2f vy=%.2f",
                targetDir, distToObstacle, oaSafeDist, avoidDir, dirOk ? 1 : 0, quantized ? 1 : 0, vx, vy));
        }
    } else {
        vx = targetPose_r.x;
        vy = targetPose_r.y;
        vtheta = yawTrackVtheta(brain, brain->data->ball.yawToRobot);
    }


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    vx = cap(vx, vxLimit, -vxLimit);     
    vy = cap(vy, vyLimit, -vyLimit);     
    
    // 速度包络（2026-11-17）：Assist 是矢量平移（vx/vy 同时非零），按合速度等比例收缩，
    // 方向不变；行进方向用本拍实际指令方向，而不是 targetDir。
    {
        const double mag = norm(vx, vy);
        double capMag = brain->speedEnvelopeCap(atan2(vy, vx), "assist");
        // 到位缓冲：按到站位点的剩余距离再夹一道刹车上限（否则 1.0 m/s 会冲过站位点）
        capMag = min(capMag, brain->brakeSpeed(norm(targetPose_r.x, targetPose_r.y)));
        if (mag > capMag && mag > 1e-6) {
            const double s = capMag / mag;
            vx *= s;
            vy *= s;
        }
    }
    
    brain->client->setVelocity(vx, vy, vtheta);
    return NodeStatus::SUCCESS;
}

NodeStatus Adjust::tick()
{
    auto log = [=](string msg) { 
        brain->log->debug("adjust5", msg); 
    };
    log("enter");
    if (!brain->tree->getEntry<bool>("ball_location_known"))
    {
        return NodeStatus::SUCCESS;
    }

    double turnThreshold, vxLimit, vyLimit, vthetaLimit, range, st_far, st_near, vtheta_factor, NEAR_THRESHOLD;
    getInput("near_threshold", NEAR_THRESHOLD);
    getInput("tangential_speed_far", st_far);
    getInput("tangential_speed_near", st_near);
    getInput("vtheta_factor", vtheta_factor);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("range", range);
    double backoffMargin, backoffSpeed;
    getInput("backoff_margin", backoffMargin);
    getInput("backoff_speed", backoffSpeed);
    log(format("ballX: %.1f ballY: %.1f ballYaw: %.1f", brain->data->ball.posToRobot.x, brain->data->ball.posToRobot.y, brain->data->ball.yawToRobot));
    double NO_TURN_THRESHOLD, TURN_FIRST_THRESHOLD;
    getInput("no_turn_threshold", NO_TURN_THRESHOLD);
    getInput("turn_first_threshold", TURN_FIRST_THRESHOLD);


    double vx = 0, vy = 0, vtheta = 0;
    double kickDir = brain->data->kickDir;
    double dir_rb_f = brain->data->robotBallAngleToField; 
    double deltaDir = toPInPI(kickDir - dir_rb_f);
    double ballRange = brain->data->ball.range;
    double ballYaw = brain->data->ball.yawToRobot;
    double st = st_far; 
    double R = ballRange; 
    double r = range;
    // 球位单拍会跳（实测 0.35→0.60 m/0.3 s，远超本体能力），R 与 δ 取 3 拍中值：
    // 对真实运动无感，但能剔掉单拍离群，切断「球位跳变 → sr/st 跳变」的链路。
    {
        static double R1 = -1.0, R2 = -1.0, D1 = 1e9, D2 = 1e9;
        auto med3 = [](double a, double b, double c) {
            return std::max(std::min(a, b), std::min(std::max(a, b), c));
        };
        if (R1 < 0.0) { R1 = R2 = R; D1 = D2 = deltaDir; }
        const double Rf = med3(R, R1, R2);
        const double Df = med3(deltaDir, D1, D2);
        R2 = R1; R1 = R;
        D2 = D1; D1 = deltaDir;
        R = Rf;
        deltaDir = Df;
    }
    // 绕球防蹭：未对准时目标半径抬到 range + backoff_margin，让机器人绕在球外一圈
    // （range=0.38 时腿尖距球仅约 3 cm，沿内圈切向绕行会把球蹭走）；对准后前压到起脚距离。
    // 取值与实测依据：docs/03_design/adjust_align_tuning.md#adjust-align
    constexpr double ALIGN_CONE = 0.24;   // ≈13.7°
    // 半径随 |δ| 连续抬升（替掉硬切换）再一阶低通：δ 穿门限时半径阶跃会把 sr 打反，
    // 表现为“球没动、机器人在球前后来回走”。
    constexpr double RTARGET_TAU = 0.10;  // s，仅作噪声滤器；过大会把半径平均在 0.44 卡住前压
    const double alignFrac = cap(fabs(deltaDir) / ALIGN_CONE, 1.0, 0.0);
    const double rTargetRaw = r + backoffMargin * alignFrac;
    static double rTargetSmoothed = -1.0;
    static rclcpp::Time lastRTargetTick{0, 0, RCL_ROS_TIME};
    const auto rTargetNow = brain->get_clock()->now();
    const double rTargetDt = (lastRTargetTick.nanoseconds() > 0)
                                 ? (rTargetNow - lastRTargetTick).seconds() : 0.0;
    lastRTargetTick = rTargetNow;
    if (rTargetSmoothed < 0.0 || rTargetDt < 1e-3 || rTargetDt > 0.5) {
        rTargetSmoothed = rTargetRaw; // 首拍 / 断流 / 长间隔：直接对齐，不做平滑
    } else {
        const double alpha = 1.0 - std::exp(-rTargetDt / RTARGET_TAU);
        rTargetSmoothed += alpha * (rTargetRaw - rTargetSmoothed);
    }
    double srCap = max(0.5, min(1.2, brain->brakeSpeed(max(0.0, R - rTargetSmoothed))));
    double sr = cap(R - rTargetSmoothed, srCap, -backoffSpeed); 
    // 在起脚半径内停住，等策略接管，避免用走路动作把球顶出脚下。
    if (fabs(R - rTargetSmoothed) < 0.05) sr = 0.0;
    log(format("R: %.2f, r: %.2f, rT: %.2f/%.2f, sr: %.2f", R, r, rTargetRaw, rTargetSmoothed, sr));

    // 贴线球保护：沿“机器人→球”推球 1.5 m 内会出线时取消径向靠近，只保留切向绕行，
    // 绕到 kickDir 对齐后交给决策层起脚，避免把摆好的贴线球顶出界。
    {
        auto fd = brain->config->fieldDimensions;
        auto bPos = brain->data->ball.posToField;
        double ux = cos(dir_rb_f), uy = sin(dir_rb_f);
        double tExit = 1e9;
        if (ux > 1e-9)       tExit = min(tExit, (fd.length / 2.0 - bPos.x) / ux);
        else if (ux < -1e-9) tExit = min(tExit, (-fd.length / 2.0 - bPos.x) / ux);
        if (uy > 1e-9)       tExit = min(tExit, (fd.width / 2.0 - bPos.y) / uy);
        else if (uy < -1e-9) tExit = min(tExit, (-fd.width / 2.0 - bPos.y) / uy);
        if (tExit < 1.5) {
            sr = min(sr, R > 0.6 ? 0.3 : 0.0);
            log(format("boundary ball: tExit %.2f -> sr %.2f", tExit, sr));
        }
    }

    log(format("deltaDir = %.1f", deltaDir));
    // 切向速度按「弧长 / 期望绕行时间」给：大偏差自然快，小偏差降到 st_near，
    // 不再只看球距（旧法对上 140° 起手要 4.7 s）。
    // near_threshold 已不参与计算，保留声明仅为 XML 兼容。
    {
        constexpr double ST_ARC_TIME = 1.2;    // s，绕完当前弧长的期望时间
        // 近球上限 0.45：0.50 侧向过多且会蹭球，0.30 太慢（140° 起手要 4.7 s）。
        constexpr double ST_MAX_NEAR = 0.45;   // m/s
        const double arcLen = fabs(deltaDir) * R;
        const double nearFar01 = cap((R - 0.60) / 0.60, 1.0, 0.0);
        const double stCap = ST_MAX_NEAR + (st_far - ST_MAX_NEAR) * nearFar01;
        st = cap(arcLen / ST_ARC_TIME, stCap, st_near);
        // 切向死区：δ 穿零时方向翻转，配合下限会形成 ±0.3 rad 极限环；进死区就停止绕行，
        // 交给径向项把 R 压到 0.38（XML 的 tangential_speed_near 已同步降到 0.08）。
        if (fabs(deltaDir) < 0.08) st = 0.0;
        log(format("st: %.2f (arcLen=%.2f R=%.2f cap=%.2f)", st, arcLen, R, stCap));
    }

    double theta_robot_f = brain->data->robotPoseToField.theta; 
    double thetat_r = dir_rb_f + M_PI / 2 * (deltaDir > 0 ? -1.0 : 1.0) - theta_robot_f; 
    double thetar_r = dir_rb_f - theta_robot_f; 

    vx = st * cos(thetat_r) + sr * cos(thetar_r); 
    vy = st * sin(thetat_r) + sr * sin(thetar_r); 
    {
        // 球方位跟踪：纯 P -> PD（D 作用在 odom 实测角速度上），抑制球静止时的来回摆。
        // kp 仍用 XML 的 vtheta_factor，保持与原纯 P 增益口径一致，只加阻尼不改增益。
        static YawCtrlState stAdjustBall;
        vtheta = yawControl(brain, ballYaw, stAdjustBall, vthetaLimit, vtheta_factor, NO_TURN_THRESHOLD);
    }

    // 球已在正前但机身未对准出球方向时继续转向 kickDir：否则 StrikerDecide 的
    // 机身朝向门限永远不满足（Adjust 只跟球，球正前时 vtheta=0 会卡死在 adjust）。
    // 与跟球分支目标量不同（球方位 vs kickDir），必须用独立状态，否则微分项互相污染。
    {
        static YawCtrlState stAdjustKickDir;
        const double bodyErrAdjust = toPInPI(kickDir - theta_robot_f);
        if (fabs(ballYaw) < 0.35 && fabs(bodyErrAdjust) > 0.15) {
            vtheta = yawControl(brain, bodyErrAdjust, stAdjustKickDir, vthetaLimit, vtheta_factor, 0.0);
        }
    } 
    // 「先转身再平移」只在球明显在侧方且 δ 未对准时驻停：机身转向不改变「机器人→球」
    // 方位，δ 只能靠平移收敛；已对准时冻结平移只是干等（实测白掉 1~2 s）。
    if (
        fabs(ballYaw) > TURN_FIRST_THRESHOLD 
        && fabs(deltaDir) > M_PI / 4
    ) { 
        vx = 0;
        vy = 0;
    }

    // 缓冲（2026-11-17）：按“径向剩余 + 剩余弧长”的总路径限速，防止 1 m/s 档位冲过
    // 0.38 m 的收口点后又要倒车（旧行为只在径向用固定 0.5 上限，提速后不够用）。
    {
        const double pathLen = max(0.0, R - rTargetSmoothed) + fabs(deltaDir) * max(0.0, R);
        const double capMag = brain->brakeSpeed(pathLen);
        const double mag = norm(vx, vy);
        if (mag > capMag && mag > 1e-6) {
            const double s = capMag / mag;
            vx *= s;
            vy *= s;
        }
    }

    vx = cap(vx, vxLimit, -backoffSpeed);   // 下限放开：允许负向径向后退（防蹭不可少）
    vy = cap(vy, vyLimit, -vyLimit);
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);

    // 队友贴身单侧让位（同 Chase）：只让较差的一台侧向切出。提前量 0.9 m（小于 Chase 的
    // 1.2）：绕球本就要贴到球后 0.4~0.6 m，太早退会让两台都对不准 kickDir。
    {
        double yieldVx, yieldVy, yieldVtheta;
        // heading 用本拍绕球速度方向（机体系 vx/vy + 机身朝角）换算到场系：
        // 绕球是切向运动，只有队友挡在切向弧线上才让，避免“队友在球另一侧”的无谓让位
        const double adjustHeading = brain->data->robotPoseToField.theta + atan2(vy, vx);
        if (brain->calcChaseYieldVelocity(yieldVx, yieldVy, yieldVtheta, 0.8, 1.4, 1.0, adjustHeading)) {
            log(format("yield to teammate, vx: %.2f vy: %.2f", yieldVx, yieldVy));
            brain->client->setVelocity(yieldVx, yieldVy, yieldVtheta);
            return NodeStatus::SUCCESS;
        }
    }
    
    log(format("vx: %.1f vy: %.1f vtheta: %.1f", vx, vy, vtheta));
    brain->client->setVelocity(vx, vy, vtheta);
    return NodeStatus::SUCCESS;
}

NodeStatus CalcKickDir::tick()
{
    double crossThreshold;
    getInput("cross_threshold", crossThreshold);

    string lastKickType = brain->data->kickType;
    if (lastKickType == "cross") crossThreshold += 0.1;

    auto gpAngles = brain->getGoalPostAngles(0.0);
    auto thetal = gpAngles[0]; auto thetar = gpAngles[1];
    auto bPos = brain->data->ball.posToField;
    auto fd = brain->config->fieldDimensions;

    if (thetal - thetar < crossThreshold && brain->data->ball.posToField.x > fd.circleRadius) {
        brain->data->kickType = "cross";
        brain->data->kickTarget = {fd.length / 2 - fd.penaltyDist / 2, 0.0};
        brain->data->kickDir = atan2(-bPos.y, brain->data->kickTarget.x - bPos.x);
    }
    else if (brain->isDefensing()) {
        brain->data->kickType = "block";
        const double direction = atan2(bPos.y, bPos.x + fd.length / 2);
        brain->data->kickDir = direction;
        brain->data->kickTarget = {bPos.x + 2.0 * cos(direction), bPos.y + 2.0 * sin(direction)};

    } else { 
        brain->data->kickType = "shoot";
        brain->data->kickTarget = {fd.length / 2, 0.0};
        brain->data->kickDir = atan2(-bPos.y, brain->data->kickTarget.x - bPos.x);
        if (bPos.x > fd.length / 2) {
            brain->data->kickDir = 0.0;
            brain->data->kickTarget = {bPos.x + 2.0, bPos.y};
        }
    }

    brain->log->log(
        "field/kick_dir",
        format("Kick direction: %.2f rad at ball position (%.2f, %.2f)", 
               brain->data->kickDir, brain->data->ball.posToField.x, brain->data->ball.posToField.y)
    );

    return NodeStatus::SUCCESS;
}

static bool kickInRange(Brain &brain)
{
    const double range = brain.data->ball.range;
    return range > brain.config->get_auto_visual_kick_enable_dist_min() &&
           range < brain.config->get_auto_visual_kick_enable_dist_max();
}

NodeStatus StrikerDecide::tick()
{
    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);

    double handoffBallSpeedMax, handoffBallStillTimeoutMs, handoffBallSpeedRelaxMax;
    getInput("handoff_ball_speed_max", handoffBallSpeedMax);
    getInput("handoff_ball_still_timeout_ms", handoffBallStillTimeoutMs);
    getInput("handoff_ball_speed_relax_max", handoffBallSpeedRelaxMax);
    double visualBallFront, visualGoalFront;
    getInput("visual_kick_ball_front", visualBallFront);
    getInput("visual_kick_goal_front", visualGoalFront);
    string lastDecision;
    getInput("decision_in", lastDecision);

    if (brain->data->tmImInVisualKick) {
        setOutput("decision_out", "auto_visual_kick");
        return NodeStatus::SUCCESS;
    }

    const auto lastKickExit = RLVisionKick::lastExitTime();
    const bool visualKickCooling =
        lastKickExit.nanoseconds() > 0 && brain->msecsSince(lastKickExit) < 5000.0;

    // 交棒前置：球必须“刚被检测到”，不能用跟踪预测的保持值——实机有 3/4 回合交棒后 adapter
    // 可见拍只有 3%~26%，模型拿零阶保持的旧球位原地迈步 3~5 s（角速度冲到 4.4 rad/s，踢完要摔）。
    // 要求最近 200 ms 内每拍都有新鲜检测，否则不交棒。
    constexpr double BALL_FRESH_MS = 200.0;
    static bool ballStaleInit = false;
    static rclcpp::Time lastBallStale;
    if (!ballStaleInit) {
        lastBallStale = brain->get_clock()->now();
        ballStaleInit = true;
    }
    const double ballAgeMs = brain->msecsSince(brain->data->ball.timePoint);
    if (!brain->data->ballDetected || ballAgeMs > BALL_FRESH_MS) {
        lastBallStale = brain->get_clock()->now();
    }
    const bool ballFreshForHandoff =
        brain->msecsSince(lastBallStale) >= BALL_FRESH_MS;

    // 球速估计：交棒要求球已基本静止。用 200 ms 窗口的“端点位移 / 时长”，不用相邻帧差分
    // （dt≈20 ms 会把 ±3 cm 检测噪声放大成 1.5 m/s 假速度）。>5 m/s 窗口跳过（检测跳变），
    // 丢球 >0.5 s 重置，零阶保持帧不入窗口。
    static bool ballPosInit = false;
    static double ballRefStampSec = 0.0;
    static double ballRefX = 0.0, ballRefY = 0.0;
    static double ballSpeedEst = 0.0;
    {
        const double stampSec = brain->data->ball.timePoint.seconds();
        // 球丢失超过 0.5 s 时重新初始化，避免拿上回合的陈旧球速去卡本轮交棒。
        if (!brain->data->ballDetected || ballAgeMs > 500.0) {
            ballPosInit = false;
            ballSpeedEst = 0.0;
        }
        if (brain->data->ballDetected) {
            if (!ballPosInit) {
                ballPosInit = true;
                ballRefStampSec = stampSec;
                ballRefX = brain->data->ball.posToField.x;
                ballRefY = brain->data->ball.posToField.y;
                ballSpeedEst = 0.0;
            } else {
                const double dts = stampSec - ballRefStampSec;
                if (dts >= 0.2 && dts < 1.0) {
                    const double disp = hypot(brain->data->ball.posToField.x - ballRefX,
                                              brain->data->ball.posToField.y - ballRefY);
                    const double rawSpeed = disp / dts;
                    if (rawSpeed < 5.0) {   // 剔除检测跳变
                        ballSpeedEst = rawSpeed;
                    }
                    ballRefStampSec = stampSec;
                    ballRefX = brain->data->ball.posToField.x;
                    ballRefY = brain->data->ball.posToField.y;
                }
            }
        }
    }

    const auto &ball = brain->data->ball;
    const double ballRange = ball.range;
    const double ballYaw = ball.yawToRobot;
    const double kickDir = brain->data->kickDir;
    const double dir_rb_f = brain->data->robotBallAngleToField;
    const double deltaDir = toPInPI(kickDir - dir_rb_f);
    const bool angleGoodForKick = brain->isAngleGood(0.3, "kick");
    const bool ballInFrontCone = fabs(ballYaw) < visualBallFront;
    const bool goalInFrontCone =
        fabs(toPInPI(kickDir - brain->data->robotPoseToField.theta)) < visualGoalFront;
    const bool avoidKick = brain->config->get_avoid_during_kick() &&
        brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 -
            brain->config->fieldDimensions.goalAreaLength &&
        brain->distToObstacle(ballYaw) < brain->config->get_kick_ao_safe_dist();
    const auto now = brain->now();

    // 球静止判定：超时（handoff_ball_still_timeout_ms）的目的是“球被对手推着走时不要永远
    // 不交棒”，但无条件放行会交出快速滚动的球（实测 6 次轻踢里 3 次是超时放行的 1~3.3 m/s），
    // 故超时后仍要求 ballSpeed < handoff_ball_speed_relax_max——超时是“放宽”不是“取消”。
    static bool ballStillWaiting = false;
    static rclcpp::Time ballStillStart;
    const bool ballStill = ballSpeedEst < handoffBallSpeedMax;
    const bool ballSlowEnoughRelaxed = ballSpeedEst < handoffBallSpeedRelaxMax;
    if (!ballStill) {
        if (!ballStillWaiting) {
            ballStillWaiting = true;
            ballStillStart = now;
        }
    } else {
        ballStillWaiting = false;
    }
    const bool ballStillTimedOut =
        ballStillWaiting && brain->msecsSince(ballStillStart) > handoffBallStillTimeoutMs;
    const bool ballStillReady = ballStill || (ballStillTimedOut && ballSlowEnoughRelaxed);

    const bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    const bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const bool ballSrcGuard = brain->tree->getEntry<bool>("ball_src_guard");
    // 起脚前队友门：最近队友挡在出球方向上时继续绕球。
    // 门限 0.8 m / ±60°（偏角大说明队友不在出球线上，不必拦）；拦超过 TM_KICK_BLOCK_MAX_MS
    // 放行，避免队友倒地卡在出球线上时整轮球权作废。
    int blockTmIdx = -1;
    double blockTmDist = 0.0;
    const bool teammateBlockingKick = brain->isTeammateBlockingKick(0.8, 1.05, &blockTmIdx, &blockTmDist);
    constexpr double TM_KICK_BLOCK_MAX_MS = 2500.0;
    static bool wasKickBlocked = false;
    static rclcpp::Time kickBlockStart = brain->get_clock()->now();
    if (teammateBlockingKick && !wasKickBlocked) kickBlockStart = brain->get_clock()->now();
    wasKickBlocked = teammateBlockingKick;
    const bool kickBlockExpired = teammateBlockingKick &&
        brain->msecsSince(kickBlockStart) > TM_KICK_BLOCK_MAX_MS;
    const bool kickHeldByTeammate = teammateBlockingKick && !kickBlockExpired;
    static rclcpp::Time lastKickBlockLog = brain->get_clock()->now();
    if (teammateBlockingKick && brain->msecsSince(lastKickBlockLog) > 1000) {
        lastKickBlockLog = brain->get_clock()->now();
        brain->log->log("striker_decide", format("kick blocked by teammate: P%d at %.2f m in kickDir cone, hold=%d blockedMs=%.0f",
            blockTmIdx + 1, blockTmDist, kickHeldByTeammate ? 1 : 0, brain->msecsSince(kickBlockStart)));
    }
    const auto &field = brain->config->fieldDimensions;
    const bool ballInGkZone =
        ball.posToField.x < -field.length / 2.0 + field.penaltyAreaLength + 1.0;
    bool gkOnBall = false;
    if (ballInGkZone) {
        for (const auto &teammate : brain->data->tmStatus) {
            if (teammate.role == "goal_keeper" && teammate.isAlive && teammate.ballDetected &&
                brain->msecsSince(teammate.timeLastCom) <= 1000 &&
                teammate.ballRange < ballRange - 0.3) {
                gkOnBall = true;
                break;
            }
        }
    }

    const bool canKick = brain->config->get_enable_auto_visual_kick() &&
        brain->data->tmMyCostRank == 0 && brain->data->tmMyCost < 7.0 &&
        !brain->tree->getEntry<bool>("ball_out") && !brain->data->lose_ball &&
        !ballSrcGuard && !kickHeldByTeammate && !visualKickCooling && !avoidKick &&
        ballInFrontCone && goalInFrontCone && brain->client->kickTargetsActive() &&
        ballFreshForHandoff && ballStillReady && kickInRange(*brain);

    string newDecision;
    if (!(iKnowBallPos || tmBallPosReliable)) {
        newDecision = "find";
    } else if (!brain->data->tmImLead || (ballInGkZone && (gkOnBall || ballRange >= 1.0))) {
        newDecision = "assist";
    } else if (canKick) {
        newDecision = "auto_visual_kick";
        brain->data->isFreekickKickingOff = false;
    } else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0)) {
        newDecision = "chase";
    } else {
        newDecision = "adjust";
    }
    setOutput("decision_out", newDecision);

    // P4：交棒瞬间打一行 INFO（每次交棒一行）。debug 全关时 striker_decide 看不到，
    // 这行专门用来定位“brain 与 adapter 球源不一致”（实测出现过 brain 侧≤1 m、
    // adapter 侧首帧 3.7~4.7 m，导致模型走很远去追假目标）。
    if (newDecision == "auto_visual_kick" && lastDecision != "auto_visual_kick") {
        brain->log->log(
            "striker_decide",
            format("visual kick handoff: ballRange=%.2f ballAge=%.0fms deltaDir=%.2f ballYaw=%.2f ballFront=%d goalFront=%d fresh=%d ballSpeed=%.2f still=%d stillReady=%d relaxOK=%d cooling=%d cost=%.1f window=[%.2f,%.2f]",
                   ballRange, ballAgeMs, deltaDir, ballYaw, ballInFrontCone, goalInFrontCone,
                   ballFreshForHandoff, ballSpeedEst, ballStill, ballStillReady,
                   ballSlowEnoughRelaxed, visualKickCooling,
                   brain->data->tmMyCost,
                   brain->config->get_auto_visual_kick_enable_dist_min(),
                   brain->config->get_auto_visual_kick_enable_dist_max()));
    }

    // Publish player_decide message
    brain->visualizer->publishPlayerDecision(format("striker-%s", newDecision.c_str()));
    
    // Publish decision information through visualization_publisher
    auto decision_marker = brain->visualizer->createDecisionInfoMarker(
        "striker",
        newDecision,
        ballRange,
        ballYaw,
        kickDir,
        dir_rb_f,
        angleGoodForKick,
        brain->data->tmImLead,
        "map"
    );
    visualization_msgs::msg::MarkerArray marker_array;
    marker_array.markers.push_back(decision_marker);
    brain->visualizer->publishMarkers(marker_array);
    
    return NodeStatus::SUCCESS;
}

NodeStatus GoalieDecide::tick()
{

    if (brain->data->tmImInVisualKick) {
        setOutput("decision_out", "kick");
        return NodeStatus::SUCCESS;
    }

    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);
    double closeThreshold;
    getInput("close_threshold", closeThreshold);
    string lastDecision, position;
    getInput("decision_in", lastDecision);

    double kickDir = atan2(brain->data->ball.posToField.y, brain->data->ball.posToField.x + brain->config->fieldDimensions.length / 2);
    const auto &ball = brain->data->ball;
    brain->data->kickDir = kickDir;
    brain->data->kickTarget = {ball.posToField.x + 2.0 * cos(kickDir),
                              ball.posToField.y + 2.0 * sin(kickDir)};
    const double dir_rb_f = brain->data->robotBallAngleToField;
    const bool angleIsGood = fabs(dir_rb_f) < M_PI / 2;
    const double ballRange = ball.range;
    const double ballYaw = ball.yawToRobot;
    const bool facingKick = fabs(ballYaw) < 1.0 &&
        fabs(toPInPI(kickDir - brain->data->robotPoseToField.theta)) < 1.40;

    string newDecision;
    // 出击范围：只有球进入己方罚球区纵深（x < -L/2 + penaltyAreaLength）时才允许离开站位点出击，
    // 其余时段一律 hold 回位。原判据只看“球离我多近”，球停在中场/边路也能把距离压进 3m
    // 把守门员勾出去，形成守门员远离球门追球、球门空门、前锋被压成看戏的问题。
    auto fd = brain->config->fieldDimensions;
    bool ballInDefenseZone = brain->data->ball.posToField.x < -fd.length / 2.0 + fd.penaltyAreaLength;
    // 近距触发门限 close_threshold：球逼到身边时无论防区判据如何都要动（hold 态 0.9 倍滞回）。
    // 取 2.6 m：站位容差 0.4 + 球在禁区线外沿时最坏球距 2.05 m，取 2.0 的 hold 门限会卡十几秒。
    // 还必须要求球在己方后场，否则 GK 被球领出去后距离恒 <2.6 m，会一路追到中线。
    double closeThr = closeThreshold * (lastDecision == "hold" ? 0.9 : 1.0);
    bool ballInCloseZone = brain->data->ball.posToField.x < -fd.length / 2.0 + fd.penaltyAreaLength + 1.0;
    bool ballClose = ballRange <= closeThr && ballInCloseZone;
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    // 与前锋的球权仲裁（解决“门将和前锋都去抢球”）：取本队最靠近球且消息新鲜的前锋通信球距。
    // 前锋“贴身清球”阈值是自身 ball.range<1.0（StrikerDecide GK 区分支），这里留 0.2m 通信
    // 滞后余量；前锋在处理球（<1.2m）时 GK 让位守门，只有明显更近（0.3m 以上）才接手清球。
    double strikerBallRange = 1e9;
    for (int i = 0; i < MAX_NUM_PLAYERS; i++) {
        if (i == brain->config->get_player_id() - 1) continue;
        auto &tm = brain->data->tmStatus[i];
        if (tm.role != "striker" || !tm.isAlive || !tm.ballDetected) continue;
        if (brain->msecsSince(tm.timeLastCom) > 1000) continue; // 消息过期视为失联，不为其让位
        strikerBallRange = min(strikerBallRange, tm.ballRange);
    }
    bool strikerOnBall = strikerBallRange < 1.2;
    bool gkCloserThanStriker = ballRange < strikerBallRange - 0.3;
    // 球位新鲜度门（2026-11-16，拦截第 1 档）：视觉 30 Hz，球被踢走/滚出视野后 data->ball
    // 仍保留最后一次检测位置（记忆期 1.2 s），拿它进 kick 就是对着旧位置起脚。
    // 超过 gk_ball_stale_ms 没有新检测时一律回 hold 守门，不做 kick / adjust。
    const double ballAgeMs = brain->msecsSince(brain->data->ball.timePoint);
    const double staleMs = brain->get_parameter_or("strategy.gk_ball_stale_ms", 500.0);
    // 只用球龄判新鲜，不看 data->ballDetected：30 Hz 视觉的单帧掉帧不应让门将掉回 hold。
    const bool ballFreshEnough = ballAgeMs <= staleMs;
    const double ballVelX = brain->tree->getEntry<double>("ball_vel_x");
    const double ballVelY = brain->tree->getEntry<double>("ball_vel_y");
    const bool ballVelValid = brain->tree->getEntry<bool>("ball_est_valid");
    if (!(iKnowBallPos || tmBallPosReliable))
    {
        newDecision = "find";
    }
    else if (!ballFreshEnough)
    {
        newDecision = "hold";
    }
    else if (brain->data->ball.posToField.x > 0 - static_cast<double>(lastDecision == "retreat"))
    {
        newDecision = "retreat";
    }
    // 两级出击触发：① 球进罚球区纵深且 ballRange ≤ chase_threshold；② ballRange ≤
    // close_threshold（防区外也出击清球）。滞回与 chase 一致：进 hold 后用 0.9 倍门限退出。
    else if (
        (
            !ballInDefenseZone
            || ballRange > chaseRangeThreshold * (lastDecision == "hold" ? 0.9 : 1.0)
        )
        && !ballClose
    )
    {
        newDecision = "hold";
    }
    else if (strikerOnBall && !gkCloserThanStriker)
    {
        // 前锋正在贴身处理球（其通信球距 < 1.2m）：GK 不出去抢，回站位点守门防打空门，
        // 等前锋把球清出后由中场接应位接手；GK 明显更近（近 0.3m 以上）时才接手清球
        newDecision = "hold";
    }
    else if (angleIsGood && facingKick && kickInRange(*brain) &&
             brain->config->get_enable_auto_visual_kick() && brain->client->kickTargetsActive() &&
             brain->data->ballDetected && ballAgeMs <= 200.0 &&
             !brain->tree->getEntry<bool>("ball_src_guard") &&
             (!ballVelValid || std::hypot(ballVelX, ballVelY) < 0.35) &&
             !brain->isTeammateBlockingKick(0.8, 1.05) &&
             (RLVisionKick::lastExitTime().nanoseconds() == 0 ||
              brain->msecsSince(RLVisionKick::lastExitTime()) >= 5000.0))
    {
        newDecision = "kick";
    }
    else
    {
        newDecision = "adjust";
    }

    setOutput("decision_out", newDecision);

    // 1 Hz INFO：门将决策不落盘就无法区分“该 hold 却出击”与“正常清球”（2026-11-16）；
    // 2026-11-16 补 age/vel：现场要能分开“没看到球（age 大）”与“看到了但速度上限不够”。
    static rclcpp::Time lastDecideLog = brain->get_clock()->now();
    if (brain->msecsSince(lastDecideLog) > 1000) {
        lastDecideLog = brain->get_clock()->now();
        RCLCPP_INFO(brain->get_logger(),
            "[gk_decide] decision=%s last=%s ball=(%.2f,%.2f) range=%.2f age=%.0fms vel=(%.2f,%.2f) velOK=%d fresh=%d close=%d defZone=%d strikerRange=%.2f iKnow=%d tmReliable=%d",
            newDecision.c_str(), lastDecision.c_str(), brain->data->ball.posToField.x, brain->data->ball.posToField.y,
            ballRange, ballAgeMs, ballVelX, ballVelY, ballVelValid ? 1 : 0, ballFreshEnough ? 1 : 0,
            ballClose ? 1 : 0, ballInDefenseZone ? 1 : 0, strikerBallRange > 1e8 ? -1.0 : strikerBallRange,
            iKnowBallPos ? 1 : 0, tmBallPosReliable ? 1 : 0);
    }

    // Publish player_decide message
    brain->visualizer->publishPlayerDecision(format("goalie-%s", newDecision.c_str()));
    
    // Publish decision information through visualization_publisher
    auto decision_marker = brain->visualizer->createDecisionInfoMarker(
        "goalie",
        newDecision,
        ballRange,
        ballYaw,
        kickDir,
        dir_rb_f,
        angleIsGood,
        false,  // goalie does not need is_lead information
        "map"
    );
    visualization_msgs::msg::MarkerArray marker_array;
    marker_array.markers.push_back(decision_marker);
    brain->visualizer->publishMarkers(marker_array);
    
    return NodeStatus::SUCCESS;
}

rclcpp::Time RLVisionKick::lastExitTime_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

NodeStatus RLVisionKick::onStart()
{
    startTime_ = brain_->now();
    started_ = false;
    const auto &target = brain_->data->kickTarget;
    if (!brain_->client->prepareKick({target.x, target.y, brain_->data->kickDir})) {
        return NodeStatus::FAILURE;
    }
    brain_->data->tmImInVisualKick = true;
    brain_->client->setVelocity(0.0, 0.0, 0.0);
    return NodeStatus::RUNNING;
}

NodeStatus RLVisionKick::onRunning()
{
    const auto &data = *brain_->data;
    if (data.shouldExitRLVisionKick || brain_->tree->getEntry<bool>("ball_out") ||
        brain_->tree->getEntry<bool>("gc_play_stopped") || brain_->tree->getEntry<bool>("gc_is_under_penalty")) {
        finish();
        return NodeStatus::SUCCESS;
    }
    if (!started_) {
        brain_->client->setVelocity(0.0, 0.0, 0.0);
        if (brain_->msecsSince(startTime_) < 500.0) return NodeStatus::RUNNING;
        const bool fresh = data.ballDetected && brain_->msecsSince(data.ball.timePoint) <= 200.0;
        if (!fresh || !kickInRange(*brain_) || brain_->tree->getEntry<bool>("ball_src_guard") ||
            !brain_->client->startKick()) {
            finish();
            return NodeStatus::FAILURE;
        }
        modelStart_ = brain_->now();
        started_ = true;
        return NodeStatus::RUNNING;
    }

    const double elapsed = brain_->msecsSince(modelStart_);
    if (!brain_->client->kickActive() || elapsed >= 3800.0 ||
        (data.ballDetected && data.ball.range > 2.0 && elapsed > 1000.0)) {
        finish();
        return NodeStatus::SUCCESS;
    }
    if (elapsed < 300.0) {
        brain_->client->requestHead(HeadSource::VisionKick, 0.4, 0.0, 300.0);
    } else if (elapsed < 550.0) {
        brain_->client->requestHead(HeadSource::VisionKick, 0.7, 0.0, 250.0);
    }
    return NodeStatus::RUNNING;
}

void RLVisionKick::onHalted()
{
    finish();
}

void RLVisionKick::finish()
{
    brain_->data->shouldExitRLVisionKick = false;
    brain_->data->tmImInVisualKick = false;
    brain_->client->stopMotion();
    // A rejected handoff did not use the model and may be tried again.
    if (started_) lastExitTime_ = brain_->now();
    started_ = false;
}

NodeStatus StandStill::onStart()
{

    _startTime = brain->get_clock()->now();


    brain->client->setVelocity(0, 0, 0);
    return NodeStatus::RUNNING;
}

NodeStatus StandStill::onRunning()
{
    double msecs;
    getInput("msecs", msecs);
    if (brain->msecsSince(_startTime) < msecs) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::RUNNING;
    }


    return NodeStatus::SUCCESS;
}

void StandStill::onHalted()
{
    double msecs;
    getInput("msecs", msecs);
    _startTime -= rclcpp::Duration(- 2 * msecs, 0);
}


NodeStatus RobotFindBall::onStart()
{
    if (brain->data->ballDetected)
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }
    _turnDir = brain->data->ball.yawToRobot > 0 ? 1.0 : -1.0;

    return NodeStatus::RUNNING;
}

NodeStatus RobotFindBall::onRunning()
{
    if (brain->data->ballDetected)
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vyawLimit;
    getInput("vyaw_limit", vyawLimit);

    brain->client->setVelocity(0, 0, vyawLimit * _turnDir);
    return NodeStatus::RUNNING;
}

void RobotFindBall::onHalted()
{
    _turnDir = 1.0;
}

NodeStatus CamFastScan::onStart()
{
    _startTime = brain->get_clock()->now();
    // 首拍即请求（目标来自 Brain::findSweepTarget，与 CamFindBall 同相位）
    double pitch, yaw;
    brain->findSweepTarget(pitch, yaw);
    brain->client->requestHead(HeadSource::FindBall, pitch, yaw, brain->findSweepIntervalMs());
    return NodeStatus::RUNNING;
}

NodeStatus CamFastScan::onRunning()
{
    // 一轮 = 6 个点位，扫完把控制权交回 FindBall 序列（TurnOnSpot / GoToReadyPosition）
    if (brain->msecsSince(_startTime) >= Brain::kFindSweepCount * brain->findSweepIntervalMs())
        return NodeStatus::SUCCESS;

    double pitch, yaw;
    brain->findSweepTarget(pitch, yaw);
    brain->client->requestHead(HeadSource::FindBall, pitch, yaw, brain->findSweepIntervalMs());
    return NodeStatus::RUNNING;
}

NodeStatus TurnOnSpot::onStart()
{
    _timeStart = brain->get_clock()->now();
    _lastAngle = brain->data->robotPoseToOdom.theta;
    _cumAngle = 0.0;

    bool towardsBall = false;
    _angle = getInput<double>("rad").value();
    getInput("towards_ball", towardsBall);
    if (towardsBall) {
        // 原来用 bbox 中心判方向，失球时框被清零 → ballPixX=0 → 永远朝同一侧转（原地反复打转）。
        // 改为：5 s 内见过球→朝最后方位；本帧有框→用框中心；完全未知→左右交替。
        double turnSign = 1.0;
        const double ballAgeSec = brain->msecsSince(brain->data->ball.timePoint) / 1000.0;
        if (ballAgeSec <= 5.0 && std::isfinite(brain->data->ball.yawToRobot)
            && fabs(brain->data->ball.yawToRobot) > 0.15) {
            turnSign = brain->data->ball.yawToRobot > 0 ? 1.0 : -1.0;
        } else if (brain->data->ballDetected) {
            double ballPixX = (brain->data->ball.boundingBox.xmin + brain->data->ball.boundingBox.xmax) / 2;
            turnSign = ballPixX < brain->config->cameraImageWidth / 2 ? 1.0 : -1.0;
        } else {
            static int flip = 0;
            turnSign = (flip++ % 2 == 0) ? 1.0 : -1.0;
        }
        _angle = fabs(_angle) * turnSign;
    }

    brain->client->setVelocity(0, 0, _angle);
    return NodeStatus::RUNNING;
}

NodeStatus TurnOnSpot::onRunning()
{
    double curAngle = brain->data->robotPoseToOdom.theta;
    double deltaAngle = toPInPI(curAngle - _lastAngle);
    _lastAngle = curAngle;
    _cumAngle += deltaAngle;
    double turnTime = brain->msecsSince(_timeStart);
    if (
        fabs(_cumAngle) - fabs(_angle) > -0.1
        || turnTime > _msecLimit
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    // else 
    brain->client->setVelocity(0, 0, (_angle - _cumAngle)*2);
    return NodeStatus::RUNNING;
}

NodeStatus MoveToPoseOnField::tick()
{

    double tx, ty, ttheta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance;
    getInput("x", tx);
    getInput("y", ty);
    getInput("theta", ttheta);
    getInput("long_range_threshold", longRangeThreshold);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("x_tolerance", xTolerance);
    getInput("y_tolerance", yTolerance);
    getInput("theta_tolerance", thetaTolerance);
    bool avoidObstacle;
    getInput("avoid_obstacle", avoidObstacle);

    brain->client->moveToPoseOnField2(tx, ty, ttheta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance, avoidObstacle);
    return NodeStatus::SUCCESS;
}

NodeStatus GoToReadyPosition::tick()
{
    double distTolerance, thetaTolerance;
    getInput("dist_tolerance", distTolerance);
    getInput("theta_tolerance", thetaTolerance);
    string role = brain->tree->getEntry<string>("player_role");
    bool isKickoff = brain->tree->getEntry<bool>("gc_is_kickoff_side");
    auto fd = brain->config->fieldDimensions;

    // default values, override with different conditions
    double tx = 0, ty = 0, ttheta = 0; 
    double longRangeThreshold = 1.0;
    double turnThreshold = 0.4;
    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    if (brain->distToBorder() > - 1.0) { // near border
        vxLimit = 0.6;
        vyLimit = 0.4;
    }
    double vthetaLimit = 0.6; // READY 掉头不再满幅（原 1.5 被全局 1.2 截断）
    bool avoidObstacle = true;

    if (role == "striker") {
        if (brain->data->myStrikerIDRank == 0) {
            tx = isKickoff ? - fd.circleRadius - 0.5 : - fd.circleRadius * 2;
            ty = 0.0;
        } else if (brain->data->myStrikerIDRank == 1) {
            tx = isKickoff ? - fd.circleRadius - 0.5 : - fd.circleRadius * 2;
            ty = -1.5;
        } else if (brain->data->myStrikerIDRank == 2) {
            tx = - fd.length / 2.0 + fd.penaltyAreaLength;
            ty = fd.circleRadius / 2.0;
        } else if (brain->data->myStrikerIDRank == 3) {
            tx = - fd.length / 2.0 + fd.penaltyDist;
            ty = - fd.circleRadius / 2.0;
        }
    } else if (role == "goal_keeper") {
        tx = -fd.length / 2.0 + fd.goalAreaLength;
        ty = 0;
        ttheta = 0;
    }

    // READY 走位的队友让位：深度栅格不含队友坐标，moveToPoseOnField2 无让行仲裁
    {
        double yieldVx, yieldVy, yieldVtheta;
        const double readyHeading = atan2(ty - brain->data->robotPoseToField.y,
                                          tx - brain->data->robotPoseToField.x);
        // minBallRange=0：READY 不受踢球窗豁免
        if (brain->calcChaseYieldVelocity(yieldVx, yieldVy, yieldVtheta, 0.0, 2.0, 1.0, readyHeading))
        {
            const double headErr = toPInPI(readyHeading - brain->data->robotPoseToField.theta);
            brain->client->setVelocity(yieldVx, yieldVy, cap(headErr, 0.6, -0.6));
            return NodeStatus::SUCCESS;
        }
    }

    brain->client->moveToPoseOnField2(tx, ty, ttheta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, distTolerance / 1.5, distTolerance / 1.5, thetaTolerance, avoidObstacle);
    return NodeStatus::SUCCESS;
}

NodeStatus GoBackInField::tick()
{
    auto log = [=](string msg) {
        brain->log->debug("GoBackInField", msg);
    };
    log("GoBackInField ticked");

    double valve;
    getInput("valve", valve);
    double vx = 0; 
    double vy = 0; 
    double dir = 0;
    auto fd = brain->config->fieldDimensions;
    if (brain->data->robotPoseToField.x > fd.length / 2.0 - valve) dir = - M_PI;
    else if (brain->data->robotPoseToField.x < - fd.length / 2.0 + valve) dir = 0;
    else if (brain->data->robotPoseToField.y > fd.width / 2.0 + valve) dir = - M_PI / 2.0;
    else if (brain->data->robotPoseToField.y < - fd.width / 2.0 - valve) dir = M_PI / 2.0;
    else { 
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    
    double dir_r = toPInPI(dir - brain->data->robotPoseToField.theta);
    vx = 0.4 * cos(dir_r);
    vy = 0.4 * sin(dir_r);
    brain->client->setVelocity(vx, vy, 0);
    return NodeStatus::SUCCESS;
}

NodeStatus WaveHand::tick()
{
    string action;
    getInput("action", action);
    if (action == "start")
        brain->client->waveHand(true);
    else
        brain->client->waveHand(false);
    return NodeStatus::SUCCESS;
}

NodeStatus MoveHead::tick()
{
    double pitch, yaw;
    getInput("pitch", pitch);
    getInput("yaw", yaw);
    // 行为树显式指定的姿态：最高优先级（moveHead 内部转成 HeadSource::Explicit）。
    brain->client->moveHead(pitch, yaw);
    return NodeStatus::SUCCESS;
}

NodeStatus CheckAndStandUp::tick()
{
    if (brain->tree->getEntry<bool>("gc_is_under_penalty") || brain->data->currentRobotModeIndex == 2) {
        brain->data->recoveryPerformedRetryCount = 0;
        brain->data->recoveryPerformed = false;
        brain->log->debug("recovery", "reset recovery");
        return NodeStatus::SUCCESS;
    }
    brain->log->debug("recovery", format("Recovery retry count: %d, recoveryPerformed: %d recoveryState: %d currentRobotModeIndex: %d", brain->data->recoveryPerformedRetryCount, brain->data->recoveryPerformed, brain->data->recoveryState, brain->data->currentRobotModeIndex));

    if (!brain->data->recoveryPerformed &&
        brain->data->recoveryState == RobotRecoveryState::HAS_FALLEN &&
        brain->data->currentRobotModeIndex == 1 && 
        brain->data->recoveryPerformedRetryCount < brain->config->get_retry_max_count()) {
        brain->data->shouldExitRLVisionKick = true;
        brain->client->standUp();
        brain->data->recoveryPerformed = true;
        brain->log->debug("recovery", format("Recovery retry count: %d", brain->data->recoveryPerformedRetryCount));
        return NodeStatus::SUCCESS;
    }

    if (brain->data->recoveryPerformed && brain->data->currentRobotModeIndex == 10) {
        brain->data->recoveryPerformedRetryCount +=1;
        brain->data->recoveryPerformed = false;
        brain->log->debug("recovery", format("Add retry count: %d", brain->data->recoveryPerformedRetryCount));
    }


    if (brain->data->recoveryState == RobotRecoveryState::IS_READY &&
        (brain->data->currentRobotModeIndex == 8 || brain->data->currentRobotModeIndex == 20)) { 
        brain->data->recoveryPerformedRetryCount = 0;
        brain->data->recoveryPerformed = false;
        brain->data->shouldExitRLVisionKick = false;
        brain->log->debug("recovery", "Reset recovery, recoveryState: " + to_string(static_cast<int>(brain->data->recoveryState)));
    }

    return NodeStatus::SUCCESS;
}


NodeStatus CalibrateOdom::tick()
{
    double x, y, theta;
    getInput("x", x);
    getInput("y", y);
    getInput("theta", theta);

    brain->calibrateOdom(x, y, theta);
    return NodeStatus::SUCCESS;
}

NodeStatus PrintMsg::tick()
{
    Expected<std::string> msg = getInput<std::string>("msg");
    if (!msg)
    {
        throw RuntimeError("missing required input [msg]: ", msg.error());
    }
    std::cout << "[MSG] " << msg.value() << std::endl;
    return NodeStatus::SUCCESS;
}

