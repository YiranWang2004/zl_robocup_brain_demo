#include "kick_lifecycle.h"
#include "five_team.h"
#include "ball_ownership.h"
#include "goalkeeper_clearance.h"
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
    REGISTER_BUILDER(SmartFindBall)
    REGISTER_BUILDER(Chase)
    REGISTER_BUILDER(SimpleChase)
    REGISTER_BUILDER(Adjust)
    REGISTER_BUILDER(Kick)
    REGISTER_BUILDER(StandStill)
    REGISTER_BUILDER(CalcKickDir)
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

    // 守门员远端清球使用快速接近，进入1米范围再减速，避免整个防区都按近球速度爬行。
    const bool keeperChase=brain->tree->getEntry<string>("player_role")=="goal_keeper";
    if (keeperChase) vxLimit=std::min(vxLimit,brain->get_parameter_or("strategy.gk_clear_chase_speed",1.6));
    const double nearRange=keeperChase ? brain->get_parameter_or("strategy.gk_clear_near_range",1.0)
                                      : brain->config->get_near_ball_range();
    if (brain->config->get_limit_near_ball_speed() && brain->data->ball.range < nearRange) {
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
    // 前的点），缓慢回到中性守门位。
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

    const auto shot=strategy_motion::goalThreat({ballPos.x,ballPos.y},{bvx,bvy},ballAgeMs,
        isGk && estValid,-fd.length/2.0+distToGoalline,fd.goalWidth/2.0,predMinSpeed,predMaxTTI,predMaxAgeMs);

    // 目标时间基准：冻结分支与正常分支都要“消费”本拍，否则解冻后 dt 过大、限幅直接失效。
    const auto nowTarget = brain->get_clock()->now();
    double dtTarget = hasLastTarget_ ? (nowTarget - lastTargetTime_).seconds() : 0.0;
    if (!(dtTarget > 0.0 && dtTarget < 0.3)) dtTarget = 0.0;
    lastTargetTime_ = nowTarget;

    Pose2D targetPose;
    targetPose.x = isGk ? (- fd.length / 2.0 + distToGoalline)
            : (std::max(- fd.length / 2.0 + distToGoalline, ballPos.x - 1.5));

    if (isGk && ballStale) {
        // 丢球后缓慢回中性守门位，不永久冻结在上一次侧翼球位，也不转向旧球方位。
        const double step=brain->get_parameter_or("strategy.gk_target_track_mps",0.6)*dtTarget;
        targetPose.y=hasLastTarget_ ? lastTargetY_+cap(-lastTargetY_,step,-step) : 0.0;
        lastTargetX_=targetPose.x; lastTargetY_=targetPose.y; hasLastTarget_=true;
    } else {
        // 球位外推到当前时刻（age 已在上面用 pred_max_age_ms 卡住）；前锋分支保持原样。
        double bx = ballPos.x, by = ballPos.y;
        if (isGk) {
            bx += bvx * (ballAgeMs / 1000.0);
            by += bvy * (ballAgeMs / 1000.0);
        }

        const double xLine = - fd.length / 2.0 + distToGoalline;
        const bool crossValid=shot.valid;
        const double yCross=shot.y;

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
            // 的平滑跟随；可信射门跳过此限幅，由实际横移速度/加速度上限约束。
            const double trackMps = brain->get_parameter_or("strategy.gk_target_track_mps", 0.6);
            if (!shot.valid && hasLastTarget_ && dtTarget > 1e-3 && trackMps > 0.0) {
                const double dMax = trackMps * dtTarget;
                targetPose.y = lastTargetY_ + cap(targetPose.y - lastTargetY_, dMax, -dMax);
            }
            lastTargetX_ = targetPose.x;
            lastTargetY_ = targetPose.y;
            hasLastTarget_ = true;
        }
    }

    const double faceError=ballStale ? toPInPI(-robotPose.theta) : brain->data->ball.yawToRobot;
    const double arrivalTolerance=shot.valid ? std::min(distTolerance,0.10) : distTolerance;
    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    bool atTarget = dist < arrivalTolerance;
    if ( // Considered to have reached the target position
        atTarget
        && fabs(faceError) < thetaTolerance
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    auto targetPose_r = brain->data->field2robot(targetPose);
    const double gain=shot.valid ? brain->get_parameter_or("strategy.gk_intercept_gain",1.8) : 1.0;
    double vx = targetPose_r.x;
    double vy = gain*targetPose_r.y;
    double vtheta = yawTrackVtheta(brain, faceError);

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

    // 只把 odom→field 变换突变视为定位校正；真实射门过线点的变化必须立即响应。
    if (isGk) {
        const auto frame=brain->data->odomToField;
        const bool recent=hasLastCmd_ && brain->msecsSince(lastCmdTime_)<200.0;
        const bool changed=recent && (std::hypot(frame.x-lastOdomToField_.x,frame.y-lastOdomToField_.y)>0.25 ||
                                      std::fabs(toPInPI(frame.theta-lastOdomToField_.theta))>0.15);
        if (changed) { jumping_=true; jumpStart_=brain->get_clock()->now(); }
        if (jumping_ && brain->msecsSince(jumpStart_)<120.0) { vx=0.0; vy=0.0; vtheta=0.0; }
        else jumping_=false;
        lastOdomToField_=frame; lastCmdTime_=brain->get_clock()->now(); hasLastCmd_=true;
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),300,
            "[gk_intercept] threat=%d tti=%.3f target=(%.3f,%.3f) age=%.0f cmd=(%.3f,%.3f,%.3f)",
            shot.valid?1:0,shot.seconds,targetPose.x,targetPose.y,ballAgeMs,vx,vy,vtheta);
    }

    // 门将站位是唯一需要更宽横移的节点：把 XML 的 vy_limit 透传给 setVelocity 覆盖全局
    // robot.vy_limit（0.4），前锋分支仍走全局上限，不影响其他角色。
    // accel 同理：全局 1.2 m/s² 从 0 到 0.6 要 0.5 s，门将改走 gk_accel_vy（默认 2.5）。
    const double gkAccelVy = brain->get_parameter_or("strategy.gk_accel_vy", 2.5);
    brain->client->setVelocity(vx, vy, vtheta, isGk ? vyLimit : -1.0, isGk ? gkAccelVy : -1.0);
    return NodeStatus::SUCCESS;
}

// 角色身份可沿用最近一次广播；不因短暂离线压缩五人阵容的号码槽位。
static int fiveKeeper(Brain* brain) {
    const int self=brain->config->get_player_id();
    if(brain->tree->getEntry<string>("player_role")=="goal_keeper")return self;
    for(int i=0;i<5;++i)
        if(i+1!=self && brain->data->tmStatus[i].role=="goal_keeper")return i+1;
    RCLCPP_WARN_THROTTLE(brain->get_logger(),*brain->get_clock(),3000,
        "[five_team/wait] keeper identity unknown; check team communication and player roles");
    return 0; // 未收到门将身份时不猜测号码，避免把前锋分配到门将位置。
}
static std::vector<strategy_motion::Disc> navigationDiscs(Brain* brain, bool includeBall);

NodeStatus Assist::tick() {
    auto log = [=](string msg) {
        brain->log->debug("Assist", msg);
    };
    log("ticked");

    const bool five=five_team::enabled(brain->config->get_num_of_players());
    const bool fastReturn=brain->get_parameter_or("strategy.assist_fast_return",false);
    if(!fastReturn)fastReturnState_.travelling=false;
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
    for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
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
    if(five) {
        if(!brain->tree->getEntry<bool>("odom_calibrated") ||
           !std::isfinite(ballPos.x) || !std::isfinite(ballPos.y)) {
            brain->client->setVelocity(0,0,0);return NodeStatus::SUCCESS;
        }
        const int keeper=fiveKeeper(brain), slot=five_team::fieldSlot(selfIdx+1,keeper);
        if(slot<0){brain->client->setVelocity(0,0,0);return NodeStatus::SUCCESS;}
        // 支援槽位不随主攻广播变化压缩：短时丢包也不会把两名支援者指向同一目标。
        // 主攻按原仲裁离开自己的站位，其他队员保留固定补位/封堵/接应职责。
        const int duty=slot;
        const auto target=five_team::support(fd,{ballPos.x,ballPos.y},duty,gkZone);
        targetPose.x=target.x;targetPose.y=target.y;
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[five_support] player=%d keeper=%d slot=%d duty=%s gk_zone=%d target=(%.2f,%.2f)",
            selfIdx+1,keeper,slot,five_team::duty(duty),gkZone,target.x,target.y);
    } else if (gkZone) {
        // 门将状态仲裁（2026-11-16）：门将在禁区里贴球时门前已有人，前锋不再穿过去“补位”
        bool gkAlive = false, gkHandling = false;
        double gkX = 0.0, gkY = 0.0, gkBall = 1e9;
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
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
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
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


    // 起脚通道优先于普通接应到位/绕行，退出后保持在同一侧直至预约失效。
    double laneVx,laneVy,laneVtheta;
    Point laneTarget;laneTarget.x=targetPose.x;laneTarget.y=targetPose.y;
    if(brain->calcKickLaneYieldVelocity(laneTarget,laneVx,laneVy,laneVtheta)) {
        brain->client->setVelocity(laneVx,laneVy,laneVtheta);
        return NodeStatus::SUCCESS;
    }
    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    if(fastReturn)fastReturnState_.update(dist);

    // 队友贴身单侧让位：贴近最近队友时侧向切出，让位期间不判定到位，避免互相顶住
    // （实现在 Brain::calcTeammateSeparationVelocity）。提前量 1.2 m + 0.6 m/s：0.7 m/0.3 m/s
    // 只能在机身重叠后“维持不死锁”，挡不住 assist 全速走向接应点。
    double sepVx, sepVy, sepVtheta;
    const double assistHeading = atan2(targetPose.y - robotPose.y, targetPose.x - robotPose.x);
    if (!five && brain->calcTeammateSeparationVelocity(sepVx, sepVy, sepVtheta, 2.0, 1.0, assistHeading)) {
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
    bool teammateDetour=false;

    if(five) {
        auto obstacles=navigationDiscs(brain,false);
        const double ballAge=brain->msecsSince(brain->data->ball.timePoint);
        if((brain->data->ballDetected && ballAge>=0 && ballAge<300) ||
           brain->tree->getEntry<bool>("tm_ball_pos_reliable"))
            obstacles.push_back({{ballPos.x,ballPos.y},0.9,99});
        const auto route=fiveRoute_.update(brain->get_clock()->now().seconds(),{robotPose.x,robotPose.y},
            {targetPose.x,targetPose.y},obstacles,fd.length/2,fd.width/2);
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[five_route] blocked=%d detour=%d obstacles=%zu waypoint=(%.2f,%.2f)",
            route.blocked,route.detour,obstacles.size(),route.waypoint.x,route.waypoint.y);
        if(route.blocked){brain->client->setVelocity(0,0,0);return NodeStatus::SUCCESS;}
        Pose2D waypoint=targetPose;waypoint.x=route.waypoint.x;waypoint.y=route.waypoint.y;
        targetPose_r=brain->data->field2robot(waypoint);
        targetDir=atan2(targetPose_r.y,targetPose_r.x);teammateDetour=route.detour;
    }
    // 走廊前瞻避让（2026-11-16）：队友在“我→目标”走廊内时先偏转绕行，不等贴身再切出
    if(!five) {
        constexpr double CORRIDOR_LEN = 3.0;
        constexpr double CORRIDOR_HALF_W = 0.9;
        constexpr double DODGE_DEG = 60.0;
        const double headingF = atan2(targetPose.y - robotPose.y, targetPose.x - robotPose.x);
        const double ch = cos(headingF), sh = sin(headingF);
        double nearAlong = 1e9, nearLateral = 0.0;
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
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
            teammateDetour=true;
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
    const bool depthAvoiding=avoidObstacle && distToObstacle < oaSafeDist;
    const double fastLimit=std::max(0.,std::min(2.2,brain->get_parameter_or("strategy.assist_fast_vx_limit",2.2)));
    if (depthAvoiding) {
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
        if(fastReturn){
            // 绕障分支沿用原限速；远处转向实际绕行方向，减少盯球倒退。
            const double heading=norm(vx,vy)>1e-6?atan2(vy,vx):targetDir;
            if(fastReturnState_.travelling){
                const double scale=assist_motion::turnScale(heading);
                vx*=scale;vy*=scale;
                vtheta=cap(1.5*heading,brain->config->get_vtheta_limit(),-brain->config->get_vtheta_limit());
            }
            if(dist<=distTolerance){vx=vy=0;vtheta=yawTrackVtheta(brain,brain->data->ball.yawToRobot);}
        }
    } else if(fastReturn) {
        const auto cmd=assist_motion::command(fastReturnState_,dist,targetDir,brain->data->ball.yawToRobot,
            distTolerance,fastLimit,brain->config->get_vtheta_limit(),teammateDetour);
        vx=cmd.vx;vy=cmd.vy;vtheta=cmd.w;
    } else {
        vx = targetPose_r.x;
        vy = targetPose_r.y;
        vtheta = yawTrackVtheta(brain, brain->data->ball.yawToRobot);
    }


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    if(fastReturn)vxLimit=fastLimit;
    if(five && teammateDetour){vxLimit=std::min(vxLimit,0.6);vyLimit=std::min(vyLimit,0.4);}
    vx = cap(vx, vxLimit, -vxLimit);     
    vy = cap(vy, vyLimit, -vyLimit);     
    
    // 速度包络（2026-11-17）：Assist 是矢量平移（vx/vy 同时非零），按合速度等比例收缩，
    // 方向不变；行进方向用本拍实际指令方向，而不是 targetDir。
    const double requestedVx=vx,requestedVy=vy;
    double safetyCap=0;
    {
        const double mag = norm(vx, vy);
        double capMag = brain->speedEnvelopeCap(atan2(vy, vx), "assist");
        // 到位缓冲：按到站位点的剩余距离再夹一道刹车上限（否则 1.0 m/s 会冲过站位点）
        capMag = min(capMag, brain->brakeSpeed(fastReturn ? std::max(0.,dist-distTolerance)
            : norm(targetPose_r.x,targetPose_r.y)));
        if(fastReturn){
            capMag=min(capMag,assist_motion::distanceCap(dist));
            capMag=min(capMag,brain->brakeSpeed(std::max(0.,brain->distToObstacle(atan2(vy,vx))-.4)));
        }
        safetyCap=capMag;
        if (mag > capMag && mag > 1e-6) {
            const double s = capMag / mag;
            vx *= s;
            vy *= s;
        }
    }
    
    if(fastReturn){
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[assist_fast] travel=%d dist=%.2f heading=%.2f target=(%.2f,%.2f) gk_zone=%d detour=%d depth=%d req=(%.2f,%.2f) cap=%.2f cmd=(%.2f,%.2f,%.2f)",
            fastReturnState_.travelling,dist,targetDir,targetPose.x,targetPose.y,gkZone,teammateDetour,depthAvoiding,
            requestedVx,requestedVy,safetyCap,vx,vy,vtheta);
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
    constexpr double ALIGN_CONE = 0.24;   // ≈13.7°，须 > StrikerDecide 的 kick_dir_align(0.22)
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
    // 径向死区 5 cm：球位跳变 0.25 m 会直接变成一次满幅后退，观感是“在球前后蹭”。
    // 进入对准锥后保证 0.12 m/s 前压：连续化半径在此处只剩 0.02 m/s，要爬 5 s 才吃掉 10 cm
    // （贴线球分支优先级更高，会把 sr 重新压到 0）。
    if (fabs(R - rTargetSmoothed) < 0.05) sr = 0.0;
    if (fabs(deltaDir) < ALIGN_CONE) sr = max(sr, 0.12);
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
            sr = R > 0.6 ? min(sr, 0.3) : 0.;
            log(format("boundary ball: tExit %.2f -> sr %.2f", tExit, sr));
        }
    }

    log(format("deltaDir = %.1f", deltaDir));
    // 切向速度按「弧长 / 期望绕行时间」给：大偏差自然快，小偏差降到 st_near，
    // 不再只看球距（旧法对上 140° 起手要 4.7 s，吃穿 kick_force_msec）。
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
    // 本方开球固定向对方半场短推，完成后恢复常规射门方向。
    if(brain->data->isKickingOff){
        brain->data->kickDir=0.0;
        brain->data->kickType="kick";
        return NodeStatus::SUCCESS;
    }
    double crossThreshold;
    getInput("cross_threshold", crossThreshold);

    string lastKickType = brain->data->kickType;
    if (lastKickType == "cross") crossThreshold += 0.1;

    auto gpAngles = brain->getGoalPostAngles(0.0);
    auto thetal = gpAngles[0]; auto thetar = gpAngles[1];
    auto bPos = brain->data->ball.posToField;
    auto fd = brain->config->fieldDimensions;

    if (brain->config->get_enable_auto_visual_kick() &&
        brain->get_parameter_or("strategy.visual_kick_full_field", true) &&
        brain->tree->getEntry<string>("player_role")=="striker") {
        // 开启全场机会踢时，接近和交接都朝同一个对方球门目标，避免后场block方向冲突。
        brain->data->kickType = "shoot";
        brain->data->kickDir = atan2(-bPos.y, fd.length/2.0-bPos.x);
    } else if (thetal - thetar < crossThreshold && brain->data->ball.posToField.x > fd.circleRadius) {
        brain->data->kickType = "cross";
        brain->data->kickDir = atan2(
            - bPos.y,
            fd.length/2 - fd.penaltyDist/2 - bPos.x
        );
    }
    else if (brain->isDefensing()) {
        brain->data->kickType = "block";
        brain->data->kickDir = atan2(
            bPos.y,
            bPos.x + fd.length/2
        );

    } else { 
        brain->data->kickType = "shoot";
        brain->data->kickDir = atan2(
            - bPos.y,
            fd.length/2 - bPos.x
        );
        if (brain->data->ball.posToField.x > brain->config->fieldDimensions.length / 2) brain->data->kickDir = 0; 
    }

    brain->log->log(
        "field/kick_dir",
        format("Kick direction: %.2f rad at ball position (%.2f, %.2f)", 
               brain->data->kickDir, brain->data->ball.posToField.x, brain->data->ball.posToField.y)
    );

    return NodeStatus::SUCCESS;
}

NodeStatus StrikerDecide::tick() {
    auto log = [=](string msg) {
        brain->log->debug("striker_decide", msg);
    };

    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);
    // 2026-11-06 参数化：原先硬编码在下方 KICK_DIR_ALIGN/KICK_BODY_ALIGN 与本分支条件里，
    // 现场只能重编 brain 才能调；现全部由 XML 传入（默认值保持旧口径，不传则行为不变）。
    double kickDirAlign, kickBodyAlign, kickRangeMin, kickForceMsec;
    getInput("kick_dir_align", kickDirAlign);
    getInput("kick_body_align", kickBodyAlign);
    getInput("kick_range_min", kickRangeMin);
    getInput("kick_force_msec", kickForceMsec);
    double handoffBallSpeedMax, handoffBallStillTimeoutMs, handoffBallSpeedRelaxMax;
    getInput("handoff_ball_speed_max", handoffBallSpeedMax);
    getInput("handoff_ball_still_timeout_ms", handoffBallStillTimeoutMs);
    getInput("handoff_ball_speed_relax_max", handoffBallSpeedRelaxMax);
    double visualBallFront, visualGoalFront;
    bool visualNeedGoalTarget, visualShootOnly;
    getInput("visual_kick_ball_front", visualBallFront);
    getInput("visual_kick_goal_front", visualGoalFront);
    getInput("visual_kick_require_goal_target", visualNeedGoalTarget);
    getInput("visual_kick_shoot_only", visualShootOnly);
    string lastDecision, position;
    getInput("decision_in", lastDecision);
    getInput("position", position);

    // action RUNNING 时普通 Sequence 不再 tick 决策，必须读取回合的真实结束记录。
    const auto lastKick = brain->client->kickSnapshot();
    const double lastKickEnd = std::max(lastKick.finished_sec, RLVisionKick::getLastExitTime().seconds());
    const bool visualKickCooling = kick_lifecycle::cooldownRemaining(
        brain->get_clock()->now().seconds(), lastKickEnd) > 0.0;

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

    // 所有策略复用连续里程计坐标系的统一球速估计。未形成有效窗口时不能按“零速”交棒。
    const bool ballSpeedValid = brain->tree->getEntry<bool>("ball_est_valid");
    const double ballSpeedEst = ballSpeedValid ? brain->tree->getEntry<double>("ball_speed") : 1e9;

    // adjust 兜底计时的静态状态（2026-11-06）：声明点提到视觉踢早退之前，
    // 以便在早退路径里清零——否则“上一拍是 adjust、随后交棒”时，视觉踢结束后
    // 首拍会拿着陈旧的 adjustStart 误判超时，直接把行走踢放行。
    static bool wasInAdjust = false;
    static rclcpp::Time adjustStart;

    // 视觉踢进行中锁存 decision，不每拍重算：t4_kicking 接管后会自己转身走向球，触发窗条件
    // 必然失效，RLVisionKick 的 _while 判假会中途 halt（表现为“刚切模型就停”）。
    // 退出由 RLVisionKick 的 shouldExit / onHalted 清 tmImInVisualKick 后恢复逐拍决策。
    if (brain->data->tmImInVisualKick) {
        wasInAdjust = false;
        setOutput("decision_out", "auto_visual_kick");
        return NodeStatus::SUCCESS;
    }

    kick_lane::Lane peerLane;int peerOwner;
    if(brain->teammateKickLane(peerLane,peerOwner)) {
        wasInAdjust=false;
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[striker_yield] lane_owner=P%d role=%s self_lead=%d ball_range=%.2f peer_range=%.2f",
            peerOwner+1,brain->data->tmStatus[peerOwner].role.c_str(),brain->data->tmImLead,
            brain->data->ball.range,brain->data->tmStatus[peerOwner].ballRange);
        setOutput("decision_out","assist");
        return NodeStatus::SUCCESS;
    }

    double kickDir = brain->data->kickDir;
    double dir_rb_f = brain->data->robotBallAngleToField; 
    auto ball = brain->data->ball;
    double ballRange = ball.range;
    double ballYaw = ball.yawToRobot;
    double ballX = ball.posToRobot.x;
    double ballY = ball.posToRobot.y;
    
    const double goalpostMargin = 0.3; 
    bool angleGoodForKick = brain->isAngleGood(goalpostMargin, "kick");

    bool avoidPushing = brain->config->get_avoid_during_kick();
    double kickAoSafeDist = brain->config->get_kick_ao_safe_dist();
    bool avoidKick = avoidPushing 
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist;

    double deltaDir = toPInPI(kickDir - dir_rb_f);
    auto now = brain->get_clock()->now();
    // 机身朝向门限（2026-10-29）：行走击球出球方向=机身朝向，Kick 期间只能小幅修正，
    // 机身偏离 kickDir 过大时必须先留在 adjust 转正，否则会把球从身体侧前方推出去
    // （表现为“侧身踢”）。0.26 rad ≈ 15°。2026-11-06 起改由 XML kick_body_align 传入。
    const double KICK_BODY_ALIGN = kickBodyAlign;
    const bool bodyAlignedForKick =
        fabs(toPInPI(kickDir - brain->data->robotPoseToField.theta)) < KICK_BODY_ALIGN;
    // 出球方向门限：t4_kicking 已删掉内部对准，出球方向 ≈ 交接瞬间“机器人→球”的方位，
    // 必须在 brain 侧先摆到球后 kickDir 线上。0.22 rad≈12.6°，比行走击球的 reachedKickDir(0.1)
    // 松；近距曾放宽到 0.40，结果放进一批“一交棒即进相机盲区”的回合，已回退。
    const double KICK_DIR_ALIGN = kickDirAlign;
    const bool dirAlignedForKick = fabs(deltaDir) < KICK_DIR_ALIGN;

    // 模型自动瞄门并绕到球背门侧对齐点，方向对齐不再是出球精度门，改判可达性。
    // 留给模型适度微调，避免侧后方球消耗整个短回合；不要求厘米级严格摆正。
    visualBallFront = std::min(visualBallFront, brain->get_parameter_or("strategy.visual_kick_handoff_ball_yaw", 0.80));
    visualGoalFront = std::min(visualGoalFront, brain->get_parameter_or("strategy.visual_kick_handoff_body_yaw", 0.90));
    const double visualRangeMax = std::min(brain->config->get_auto_visual_kick_enable_dist_max(),
        brain->get_parameter_or("strategy.visual_kick_handoff_max", 0.55));
    const bool ballInFrontCone = fabs(ball.yawToRobot) < visualBallFront;
    const bool fullFieldKick = brain->get_parameter_or("strategy.visual_kick_full_field", true);
    // 全场机会踢始终使用实际对方球门方向，与下层收到的门目标保持一致。
    const double visualDirection = fullFieldKick ? std::atan2(
        -ball.posToField.y, brain->config->fieldDimensions.length/2.0-ball.posToField.x) : kickDir;
    const bool goalInFrontCone =
        fabs(toPInPI(visualDirection - brain->data->robotPoseToField.theta)) < visualGoalFront;
    const bool goalTargetOk = !visualNeedGoalTarget || brain->client->kickTargetsActive();
    const bool shootOnlyOk = fullFieldKick || !visualShootOnly || brain->data->kickType == "shoot";

    // 球静止判定：超时（handoff_ball_still_timeout_ms）的目的是“球被对手推着走时不要永远
    // 不交棒”，但无条件放行会交出快速滚动的球（实测 6 次轻踢里 3 次是超时放行的 1~3.3 m/s），
    // 故超时后仍要求 ballSpeed < handoff_ball_speed_relax_max——超时是“放宽”不是“取消”。
    static bool ballStillWaiting = false;
    static rclcpp::Time ballStillStart;
    const bool ballStill = ballSpeedValid && ballSpeedEst < handoffBallSpeedMax;
    const bool ballSlowEnoughRelaxed = ballSpeedValid && ballSpeedEst < handoffBallSpeedRelaxMax;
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

    // adjust 兜底计时：窗内（0.4~1.0）的拍子留给 Adjust 绕位，否则 Kick 一 RUNNING 就冻结本
    // 节点 1~4.8 s、窗口机会全部流失；贴线球让 dirAlign 永不收敛时按 kick_force_msec 放行行走踢
    // （仍要求 bodyAlignedForKick，不会侧身推球）。
    const bool adjustTimedOut =
        wasInAdjust && brain->msecsSince(adjustStart) > kickForceMsec;

    log(format("ballRange: %.2f, ballYaw: %.2f, ballX:%.2f, ballY: %.2f kickDir: %.2f, dir_rb_f: %.2f, deltaDir: %.2f, angleGoodForKick: %d, dirAlign: %d, bodyAlign: %d, ballFront: %d, goalFront: %d, fresh: %d, cooling: %d",
        ballRange, ballYaw, ballX, ballY, kickDir, dir_rb_f, deltaDir, angleGoodForKick,
        dirAlignedForKick, bodyAlignedForKick, ballInFrontCone, goalInFrontCone,
        ballFreshForHandoff, visualKickCooling));
    auto dt = brain->msecsSince(timeLastTick);
    bool reachedKickDir = 
        deltaDir * lastDeltaDir <= 0 
        && fabs(deltaDir) < M_PI / 6
        && dt < 100;
    reachedKickDir = reachedKickDir || fabs(deltaDir) < 0.1;
    timeLastTick = now;
    lastDeltaDir = deltaDir;

    string newDecision;
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    // 球位来源刚在 LOCAL/TM 之间切换（两套场系差 0.7~1.4 m）：短暂禁踢，让位置先稳定。
    // 被拒的回合会落到 adjust 继续绕球，保护窗（默认 150 ms）过后自动恢复。
    const bool ballSrcGuard = brain->tree->getEntry<bool>("ball_src_guard");
    // 起脚前队友门：最近队友挡在出球方向上时把 kick/cross/auto_visual_kick 降级为 adjust。
    // 门限 0.8 m / ±60°；只要通道仍被占用就继续阻挡，不用等待时长覆盖安全条件。
    int blockTmIdx = -1;
    double blockTmDist = 0.0;
    const bool teammateBlockingKick = brain->isTeammateBlockingKick(0.8, 1.05, &blockTmIdx, &blockTmDist);
    static bool wasKickBlocked = false;
    static rclcpp::Time kickBlockStart = brain->get_clock()->now();
    if (teammateBlockingKick && !wasKickBlocked) kickBlockStart = brain->get_clock()->now();
    wasKickBlocked = teammateBlockingKick;
    const bool kickHeldByTeammate = teammateBlockingKick;
    static rclcpp::Time lastKickBlockLog = brain->get_clock()->now();
    if (teammateBlockingKick && brain->msecsSince(lastKickBlockLog) > 1000) {
        lastKickBlockLog = brain->get_clock()->now();
        brain->log->log("striker_decide", format("kick blocked by teammate: P%d at %.2f m in kick lane/near cone, hold=%d blockedMs=%.0f",
            blockTmIdx + 1, blockTmDist, kickHeldByTeammate ? 1 : 0, brain->msecsSince(kickBlockStart)));
    }
    // 后场仅在门将实际可达且拥有优先权时让球，不能因为所在区域就让全队停止处理球。
    auto fd = brain->config->fieldDimensions;
    bool ballInGkZone = brain->data->ball.posToField.x < -fd.length / 2.0 + fd.penaltyAreaLength + 1.0;
    bool keeperHasBall = false;
    double keeperRange = -1.;
    for (int i=0; ballInGkZone && i<HL_MAX_NUM_PLAYERS; ++i) {
        if (i==brain->config->get_player_id()-1) continue;
        const auto& tm=brain->data->tmStatus[i];
        const double age=brain->msecsSince(tm.timeLastCom);
        if (tm.role!="goal_keeper" || !tm.isAlive || !tm.ballDetected ||
            !tm.ballLocationKnown || age<0. || age>1000.) continue;
        if (!std::isfinite(tm.ballPosToField.x) || !std::isfinite(tm.ballPosToField.y) ||
            norm(tm.ballPosToField.x-ball.posToField.x,tm.ballPosToField.y-ball.posToField.y)>1.) continue;
        keeperRange=tm.ballRange;
        keeperHasBall=ball_ownership::yieldToKeeper(
            ball_ownership::keeperReachable(fd,tm.ballPosToField.x,keeperRange,
                brain->get_parameter_or("strategy.gk_claim_inner_range",3.),
                brain->get_parameter_or("strategy.gk_claim_outer_range",2.6)),ballRange,keeperRange);
        if (keeperHasBall) break;
    }
    // cost只用于选主攻，不再作为起脚二次门槛；多人挤在后场时累计避碰代价可超过7。
    const bool handoffOwnerReady=brain->data->tmImLead &&
        brain->tree->getEntry<bool>("odom_calibrated") &&
        brain->data->recoveryState==RobotRecoveryState::IS_READY;
    const bool prepareCandidate=!brain->data->isKickingOff && brain->config->get_enable_auto_visual_kick() &&
        handoffOwnerReady && !keeperHasBall &&
        !ballSrcGuard && !visualKickCooling && !kickHeldByTeammate &&
        !brain->tree->getEntry<bool>("ball_out") && !brain->data->lose_ball &&
        brain->data->ballDetected && ballAgeMs>=0.0 && ballAgeMs<=BALL_FRESH_MS &&
        ballInFrontCone && goalInFrontCone && goalTargetOk && shootOnlyOk &&
        ballRange>brain->config->get_auto_visual_kick_enable_dist_min() &&
        ballRange<visualRangeMax &&
        (!ballSpeedValid || ballSpeedEst<handoffBallSpeedRelaxMax);
    const bool prepareWaiting=kick_lifecycle::prepareWait(prepareCandidate,
        ballFreshForHandoff && ballStillReady,now.seconds(),kickPrepareSince_);
    if (!(iKnowBallPos || tmBallPosReliable))
    {
        newDecision = "find";
    } else if (brain->get_parameter_or("strategy.kick_lane_enabled",true) &&
               brain->data->tmImLead && kickHeldByTeammate &&
               !ballSrcGuard && brain->data->ballDetected &&
               ballAgeMs>=0 && ballAgeMs<=BALL_FRESH_MS &&
               ballRange<0.8 && ballInFrontCone && goalInFrontCone) {
        // 已在球前准备好时让挡路者先退出，避免主攻不断绕球导致通道追着队友转。
        newDecision = "kick_lane_wait";
    } else if (prepareWaiting) {
        newDecision = "kick_prepare";
        brain->client->setVelocity(0,0,0);
    } else if (
                !brain->data->isKickingOff &&
                brain->config->get_enable_auto_visual_kick() &&
                !ballSrcGuard &&
                handoffOwnerReady &&
                !keeperHasBall &&
                !brain->tree->getEntry<bool>("ball_out") && 
                brain->data->lose_ball == false &&
                // 球/门都在机前锥内 + 瞄准目标有效 + 仅射门场景交棒（模型只朝门踢）。
                ballInFrontCone &&
                goalInFrontCone &&
                goalTargetOk &&
                shootOnlyOk &&
                ballFreshForHandoff &&
                // 队友挡在出球方向时不交棒（交出去模型会径直走向球并从队友身上过）
                !kickHeldByTeammate &&
                // 球已基本静止才交棒：t4_kicking 追滚动的球必被 zl 侧 ESCAPE 收尾（<1 s 秒退）。
                ballStillReady &&
                !visualKickCooling &&
                brain->data->ball.range < visualRangeMax &&
                brain->data->ball.range > brain->config->get_auto_visual_kick_enable_dist_min() &&
                // 大场地全场允许机会球；只保留真实场地边界，不能沿用旧场的14.3米射程门。
                fabs(brain->data->ball.posToField.x) < fd.length / 2.0 &&
                fabs(brain->data->ball.posToField.y) < fd.width / 2.0 &&
                fabs(brain->data->robotPoseToField.x) < fd.length / 2.0 &&
                fabs(brain->data->robotPoseToField.y) < fd.width / 2.0
            ) {
        newDecision = "auto_visual_kick";
        brain->data->tmImInVisualKick = true;
    } else if (!brain->data->tmImLead) {
        newDecision = "assist";
    } else if (ballInGkZone && keeperHasBall) {
        newDecision = "assist";
    } else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
    {
        newDecision = "chase";
    } else if (
        (
            (angleGoodForKick && !brain->data->isFreekickKickingOff) 
            || reachedKickDir
        )
        && brain->data->ballDetected
        && fabs(brain->data->ball.yawToRobot) < M_PI / 2.
        && !avoidKick
        && bodyAlignedForKick
        && !ballSrcGuard
        && !kickHeldByTeammate
        && ball.range < 1.5
        // 行走踢不得抢跑：Kick 分支无 dirAlign 也无距离下限时，“球距还在视觉踢窗口内、只是方位
        // 没对上”的拍子会立刻转 kick，一 RUNNING 就冻结本节点 1~4.8 s。故 range ≥ kick_range_min
        // 时强制留在 adjust 绕位，直到对准或兜底超时；kick_range_min=0 退回旧行为。
        && (ball.range < kickRangeMin || adjustTimedOut)
    ) {
        if (brain->data->kickType == "cross") newDecision = "cross";
        else newDecision = "kick";      
        brain->data->isFreekickKickingOff = false; 
    }
    else
    {
        newDecision = "adjust";
    }

    if(brain->data->isKickingOff && (newDecision=="kick" || newDecision=="cross"))
        newDecision="kickoff_walk";
    setOutput("decision_out", newDecision);

    if (ballInGkZone || ball.posToField.x>fd.length/2.-fd.penaltyAreaLength) {
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[penalty_attack] end=%s decision=%s lead=%d raw_rank=%d range=%.2f keeper_range=%.2f yield_keeper=%d blocked=%d fresh=%d target=%d",
            ballInGkZone?"own":"opponent",newDecision.c_str(),brain->data->tmImLead,
            brain->data->tmMyCostRank,ballRange,keeperRange,keeperHasBall,kickHeldByTeammate,
            ballFreshForHandoff,goalTargetOk);
    }

    // 兜底放行必须留痕（2026-11-06）：否则现场无法区分“正常贴脸起脚”与“绕位超时
    // 被强制放行”——两者需要完全相反的调参方向（前者正常，后者要考虑抬 kick_force_msec
    // 或改 dirAlign）。必须用 log->log 而非 log->debug，后者不落盘。
    if ((newDecision == "kick" || newDecision == "cross") &&
        adjustTimedOut && ball.range >= kickRangeMin) {
        brain->log->log(
            "striker_decide",
            format("walking kick forced by adjust timeout: ballRange=%.2f adjustMs=%.0f dirAlign=%d bodyAlign=%d thr_dir=%.2f",
                   ball.range, brain->msecsSince(adjustStart),
                   dirAlignedForKick, bodyAlignedForKick, kickDirAlign));
    }

    // adjust 兜底计时：只在决策连续为 adjust 期间累计，进入其它分支立即清零。
    // 必须在 newDecision 定案之后更新，本拍用到的 adjustTimedOut 取自上一拍的状态。
    if (newDecision == "adjust") {
        if (!wasInAdjust) {
            wasInAdjust = true;
            adjustStart = now;
        }
    } else {
        wasInAdjust = false;
    }

    if (brain->config->get_enable_auto_visual_kick() && ballRange<1.2) {
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),500,
            "[kick_gate] decision=%s range=%.3f fresh=%d lead=%d rank=%d cost=%.2f source_guard=%d out=%d lost=%d ball_front=%d goal_front=%d target=%d shoot=%d held=%d still=%d speed_valid=%d speed=%.3f cooling=%d window=[%.2f,%.2f] own_kickoff=%d",
            newDecision.c_str(),ballRange,ballFreshForHandoff,brain->data->tmImLead,
            brain->data->tmMyCostRank,brain->data->tmMyCost,ballSrcGuard,
            brain->tree->getEntry<bool>("ball_out"),brain->data->lose_ball,
            ballInFrontCone,goalInFrontCone,goalTargetOk,shootOnlyOk,kickHeldByTeammate,
            ballStillReady,ballSpeedValid,ballSpeedEst,visualKickCooling,
            brain->config->get_auto_visual_kick_enable_dist_min(),
            visualRangeMax,brain->data->isKickingOff);
    }

    // P4：交棒瞬间打一行 INFO（每次交棒一行）。debug 全关时 striker_decide 看不到，
    // 这行专门用来定位“brain 与 adapter 球源不一致”（实测出现过 brain 侧≤1 m、
    // adapter 侧首帧 3.7~4.7 m，导致模型走很远去追假目标）。
    if (newDecision == "auto_visual_kick" && lastDecision != "auto_visual_kick") {
        brain->log->log(
            "striker_decide",
            format("visual kick handoff: ballRange=%.2f ballAge=%.0fms deltaDir=%.2f ballYaw=%.2f ballFront=%d goalFront=%d target=%d shootOnly=%d fresh=%d ballSpeed=%.2f still=%d stillReady=%d relaxOK=%d cooling=%d cost=%.1f window=[%.2f,%.2f]",
                   ballRange, ballAgeMs, deltaDir, ballYaw, ballInFrontCone, goalInFrontCone,
                   goalTargetOk, shootOnlyOk,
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
    const auto now=brain->get_clock()->now();
    const double seconds=now.seconds();
    if (lastTick_ < 0.0 || seconds < lastTick_ || seconds-lastTick_ > 0.5) {
        freshSince_=seconds; slowSince_=-1.0; prepareSince_=-1.0;
        if (seconds < lastTick_) lastKickEnd_=-1.0;
    }
    lastTick_=seconds;
    // 一旦交棒，由RLVisionKick管理推理确认、裁判中断和回切，不能因球短时出视野而打断。
    if (brain->data->tmImInVisualKick) {
        wasInVisualKick_=true;
        setOutput("decision_out","auto_visual_kick");
        return NodeStatus::SUCCESS;
    }
    if (wasInVisualKick_) {
        wasInVisualKick_=false; lastKickEnd_=seconds;
        freshSince_=seconds; slowSince_=-1.0; prepareSince_=-1.0;
    }

    string lastDecision;
    getInput("decision_in",lastDecision);
    const auto fd=brain->config->fieldDimensions;
    const auto& ball=brain->data->ball;
    const auto pose=brain->data->robotPoseToField;
    // 清球与模型收到的对方门目标一致；不再沿“本方门心→球”的斜线向边线推球。
    const double kickDir=std::atan2(-ball.posToField.y,fd.length/2.0-ball.posToField.x);
    brain->data->kickDir=kickDir;
    brain->data->kickType="shoot";
    const double age=brain->msecsSince(ball.timePoint);
    const bool currentDetection=brain->data->ballDetected && age>=0.0 && age<=200.0;
    if (!currentDetection) freshSince_=seconds;
    const bool speedValid=brain->tree->getEntry<bool>("ball_est_valid");
    const double speed=brain->tree->getEntry<double>("ball_speed");
    const bool still=speedValid && std::isfinite(speed) && speed<0.35;
    if (still) slowSince_=-1.0;
    else if (slowSince_<0.0) slowSince_=seconds;
    const bool slowEnough=still || (speedValid && std::isfinite(speed) && speed<0.8 && slowSince_>=0.0 && seconds-slowSince_>1.0);
    const auto shot=strategy_motion::goalThreat({ball.posToField.x,ball.posToField.y},
        {brain->tree->getEntry<double>("ball_vel_x"),brain->tree->getEntry<double>("ball_vel_y")},
        age,speedValid,-fd.length/2.0+1.5,fd.goalWidth/2.0,
        brain->get_parameter_or("strategy.gk_pred_min_speed",0.25),
        brain->get_parameter_or("strategy.gk_pred_max_tti_s",3.5));

    double strikerRange=1e9;
    for (int i=0;i<HL_MAX_NUM_PLAYERS;++i) {
        if (i==brain->config->get_player_id()-1) continue;
        const auto& peer=brain->data->tmStatus[i];
        const double peerAge=brain->msecsSince(peer.timeLastCom);
        if (peer.role=="striker" && peer.isLead && peer.isAlive && peer.ballDetected && peer.ballLocationKnown &&
            peerAge>=0.0 && peerAge<=1000.0 && ball_ownership::validRange(peer.ballRange) &&
            std::isfinite(peer.ballPosToField.x) && std::isfinite(peer.ballPosToField.y) &&
            norm(peer.ballPosToField.x-ball.posToField.x,peer.ballPosToField.y-ball.posToField.y)<=1.)
            strikerRange=std::min(strikerRange,peer.ballRange);
    }
    goalkeeper_clearance::Input input;
    input.known=brain->tree->getEntry<bool>("ball_location_known") || brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    input.fresh=age>=0.0 && age<=brain->get_parameter_or("strategy.gk_ball_stale_ms",500.0);
    input.threat=shot.valid;
    input.retreat=ball.posToField.x > -(lastDecision=="retreat" ? 1.0 : 0.0);
    // 与前锋共用接管范围；旧 hold 的0.9缩圈会让边界球出现双方都在等的情况。
    input.in_zone=ball_ownership::keeperReachable(fd,ball.posToField.x,ball.range,
        brain->get_parameter_or("strategy.gk_claim_inner_range",3.),
        brain->get_parameter_or("strategy.gk_claim_outer_range",2.6));
    input.teammate_priority=ball_ownership::strikerPriority(strikerRange,ball.range);
    input.enabled=!brain->data->isKickingOff && brain->config->get_enable_auto_visual_kick() && brain->get_parameter_or("strategy.gk_visual_clearance",true);
    input.ready=brain->data->recoveryState==RobotRecoveryState::IS_READY;
    input.source_guard=brain->tree->getEntry<bool>("ball_src_guard");
    input.blocked=brain->isTeammateBlockingKick(0.8,1.05);
    input.cooling=kick_lifecycle::cooldownRemaining(seconds, std::max(
        brain->client->kickSnapshot().finished_sec, RLVisionKick::getLastExitTime().seconds()))>0.0;
    input.field_valid=brain->tree->getEntry<bool>("odom_calibrated") &&
        std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta) &&
        std::fabs(pose.x)<fd.length/2.0 && std::fabs(pose.y)<fd.width/2.0 &&
        std::fabs(ball.posToField.x)<fd.length/2.0 && std::fabs(ball.posToField.y)<fd.width/2.0;
    input.target_valid=brain->client->kickTargetsActive();
    input.fresh_window=currentDetection && seconds-freshSince_>=0.2;
    input.slow_ball=slowEnough;
    input.range=ball.range;
    input.ball_yaw=ball.yawToRobot;
    input.direction_error=toPInPI(kickDir-brain->data->robotBallAngleToField);
    input.body_error=toPInPI(kickDir-pose.theta);
    input.min_range=brain->config->get_auto_visual_kick_enable_dist_min();
    input.max_range=std::min(brain->config->get_auto_visual_kick_enable_dist_max(),
        brain->get_parameter_or("strategy.gk_clear_handoff_max",0.50));
    input.approach_range=lastDecision=="clear_chase" ? 1.0 : 1.15;
    input.direction_limit=brain->get_parameter_or("strategy.gk_clear_direction_tolerance",0.40);
    input.body_limit=brain->get_parameter_or("strategy.gk_clear_body_tolerance",0.60);
    input.preparing=kick_lifecycle::prepareWait(goalkeeper_clearance::candidate(input),
        input.fresh_window && input.slow_ball,seconds,prepareSince_);
    const auto action=goalkeeper_clearance::decide(input);
    const string decision=goalkeeper_clearance::name(action);
    if (action==goalkeeper_clearance::Action::VisualKick) {
        brain->data->tmImInVisualKick=true;wasInVisualKick_=true;
        RCLCPP_INFO(brain->get_logger(),
            "[gk_clear_handoff] range=%.3f ballYaw=%.3f directionError=%.3f bodyError=%.3f speed=%.3f target=(%.2f,0)",
            ball.range,ball.yawToRobot,input.direction_error,input.body_error,speed,fd.length/2.0);
    }
    setOutput("decision_out",decision);
    RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),500,
        "[gk_decide] decision=%s range=%.2f age=%.0fms threat=%d defZone=%d strikerRange=%.2f fresh=%d slow=%d enabled=%d target=%d directionError=%.2f cooling=%d blocked=%d",
        decision.c_str(),ball.range,age,input.threat,input.in_zone,strikerRange>1e8?-1.0:strikerRange,
        input.fresh_window,input.slow_ball,input.enabled,input.target_valid,input.direction_error,input.cooling,input.blocked);
    brain->visualizer->publishPlayerDecision(format("goalie-%s",decision.c_str()));
    return NodeStatus::SUCCESS;
}

// 起脚前队友门兜底：decision 层的降级只能挡“还没进 kick”的拍子，队友可能在 Kick 已
// RUNNING 后才走过来。被挡时不下发推进，改侧向切出让对方先过；返回 true 表示已自行下发。
static bool kickBlockedByTeammate(Brain *brain) {
    int blockIdx = -1;
    double blockDist = 0.0;
    static bool wasBlocked = false;
    static rclcpp::Time blockStart = brain->get_clock()->now();
    if (!brain->isTeammateBlockingKick(0.8, 1.05, &blockIdx, &blockDist)) {
        wasBlocked = false;
        return false;
    }
    if (!wasBlocked) {
        wasBlocked = true;
        blockStart = brain->get_clock()->now();
    }
    // 机器人仍在出球通道内就持续阻挡。等待超时只能换出球路线，不能绕过碰撞门。

    double cutVx = 0, cutVy = 0, cutVtheta = 0;
    if (brain->calcTeammateSeparationVelocity(cutVx, cutVy, cutVtheta, 1.2, 0.6, brain->data->kickDir)) {
        brain->client->setVelocity(cutVx, cutVy, cutVtheta);
    } else {
        brain->client->setVelocity(0, 0, 0);
    }
    // 1 Hz INFO 留证：现场要能区分“没起脚”与“被队友挡住”
    static rclcpp::Time lastLog = brain->get_clock()->now();
    if (brain->msecsSince(lastLog) > 1000) {
        lastLog = brain->get_clock()->now();
        RCLCPP_INFO(brain->get_logger(), "[kick_block] teammate P%d at %.2f m blocks kickDir, side-step vx=%.2f vy=%.2f ball=%.2f m",
            blockIdx + 1, blockDist, cutVx, cutVy, brain->data->ball.range);
    }
    return true;
}

tuple<double, double, double> Kick::_calcSpeed() {
    double vx, vy, msecKick;


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    int minMSecKick;
    getInput("min_msec_kick", minMSecKick);
    double vxFactor = brain->config->get_vx_factor();   
    double yawOffset = brain->config->get_yaw_offset(); 


    double adjustedYaw = brain->data->ball.yawToRobot + yawOffset;
    double tx = cos(adjustedYaw) * brain->data->ball.range; 
    double ty = sin(adjustedYaw) * brain->data->ball.range;

    if (fabs(ty) < 0.01 && fabs(adjustedYaw) < 0.01)
    { 
        vx = vxLimit;
        vy = 0.0;
    }
    else
    { 
        vy = ty > 0 ? vyLimit : -vyLimit;
        vx = vy / ty * tx * vxFactor;
        if (fabs(vx) > vxLimit)
        {
            vy *= vxLimit / vx;
            vx = vxLimit;
        }
    }


    double speed = norm(vx, vy);
    msecKick = speed > 1e-5 ? minMSecKick + static_cast<int>(brain->data->ball.range / speed * 1000) : minMSecKick;
    
    return make_tuple(vx, vy, msecKick);
}

double Kick::_alignVtheta(double ballYaw)
{
    // 行走击球的出球方向 = 机身朝向：球不在正前锥内先转球；在正前锥内让机身对准 kickDir。
    // 转向取 PD（D 作用在 odom 实测角速度上）：纯 P + 执行滞后会 vθ 左右摆 → ballYaw 穿零 →
    // crabWalk 按 sin(ballYaw) 分解出左右翻转的 vy。两分支目标量不同，各用独立 YawCtrlState。
    constexpr double BALL_FRONT_CONE = 0.35;  // rad ≈ 20°
    constexpr double VT_LIMIT = 0.8;          // rad/s
    constexpr double VT_GAIN = 1.5;
    static YawCtrlState stKickBall;
    static YawCtrlState stKickDir;
    if (fabs(ballYaw) > BALL_FRONT_CONE) {
        return yawControl(brain, ballYaw, stKickBall, VT_LIMIT, VT_GAIN, 0.0);
    }
    const double bodyErr = toPInPI(brain->data->kickDir - brain->data->robotPoseToField.theta);
    return yawControl(brain, bodyErr, stKickDir, VT_LIMIT, VT_GAIN, 0.0);
}

// 推球前的“先对准再推”闸：球偏在侧前方时直接 crabWalk 会变成“侧着推”（|vy|>|vx|），
// 球越推越偏。本闸在 |ballYaw| > 0.45 且未贴脚（range > 0.25）时只转不走，转到 0.30 以内
// 再推进（双门限留回差）；返回 true 表示本拍已自行下发速度，调用方不要再 crabWalk。
static bool kickAimOnly(Brain *brain, double ballRange, double ballYaw) {
    constexpr double AIM_ENTER = 0.45;  // rad ≈26°，超过这个偏差才开始“只转不走”
    constexpr double AIM_EXIT = 0.30;   // rad ≈17°，转到这个以内才恢复推进（留回差防抖）
    constexpr double FOOT_RANGE = 0.25; // m，贴脚时 ballYaw 已在相机盲区，不可信
    if (ballRange <= FOOT_RANGE) return false;
    // 进出用不同门限：ballYaw 会在门限附近抖，单门限会造成“推一拍、停一拍”的顿挫
    static bool aiming = false;
    if (!aiming && fabs(ballYaw) > AIM_ENTER) aiming = true;
    else if (aiming && fabs(ballYaw) < AIM_EXIT) aiming = false;
    if (!aiming) return false;
    constexpr double VT_LIMIT = 0.8;
    constexpr double VT_GAIN = 1.5;
    static YawCtrlState stKickAim;
    const double vtheta = yawControl(brain, ballYaw, stKickAim, VT_LIMIT, VT_GAIN, 0.0);
    brain->client->setVelocity(0.0, 0.0, vtheta); // 驻停转向：不平移，只把球摆到正前
    static rclcpp::Time lastAimLog = brain->get_clock()->now();
    if (brain->msecsSince(lastAimLog) > 1000) {
        lastAimLog = brain->get_clock()->now();
        brain->log->log("Kick", format("aim first: ballYaw=%.2f range=%.2f vtheta=%.2f", ballYaw, ballRange, vtheta));
    }
    return true;
}

NodeStatus Kick::onStart()
{
    _minRange = brain->data->ball.range;
    _speed = 0.5;
    _startTime = brain->get_clock()->now();

    // 起脚前队友门兜底：队友挡在出球方向时本拍不推进，改侧向切出（见 kickBlockedByTeammate）
    if (kickBlockedByTeammate(brain)) return NodeStatus::RUNNING;

    bool avoidPushing = brain->config->get_avoid_during_kick();
    double kickAoSafeDist = brain->config->get_kick_ao_safe_dist();
    string role = brain->tree->getEntry<string>("player_role");
    if (
        avoidPushing
        && (role != "goal_keeper")
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist
    ) {
        brain->client->setVelocity(-0.1, 0, 0);
        return NodeStatus::SUCCESS;
    }

    // Publish movement command
    // 贴脚（range ≤ 0.25 m，相机盲区、ballYaw 不可信）→ 纯前推，vtheta 只对 kickDir。
    // 未贴脚但球偏在侧前方 → 先驻停转向（kickAimOnly），不要边推边转把球带歪。
    const double ballRangeNow = brain->data->ball.range;
    const double ballYawNow = brain->data->ball.yawToRobot;
    const double pushAngle = (ballRangeNow <= 0.25) ? 0.0 : ballYawNow;
    if (role != "goal_keeper" && kickAimOnly(brain, ballRangeNow, ballYawNow)) {
        return NodeStatus::RUNNING;
    }
    if (role == "goal_keeper") {
        // 守门员：推进中保持机身转向球（行走击球出球方向=机身朝向，
        // 只平移不转向会造成侧身横移蹭球、出球方向失控）
        double vtheta = cap(pushAngle * 1.5, 0.8, -0.8);
        brain->client->crabWalk(pushAngle, _speed, vtheta);
    } else {
        brain->client->crabWalk(pushAngle, _speed, _alignVtheta(pushAngle));
    }
    return NodeStatus::RUNNING;
}

NodeStatus Kick::onRunning()
{
    bool enableAbort = brain->config->get_abort_kick_when_ball_moved();
    auto ballRange = brain->data->ball.range;
    const double ballAgeMs = brain->msecsSince(brain->data->ball.timePoint);
    // 行走踢本身就是“推着球走”，球被推开 0.3 m 属于正常推进，原阈值会把
    // 一次连续推球切成多段“点刹”（实测 58 次 abort 中 42 次由它触发，
    // 11 次间隔 <1 s）。放宽到 0.6 m；真丢球仍由下面的球龄判据兜底。
    const double MOVE_RANGE_THRESHOLD = 0.6;
    // 近距推球（球在脚下 <0.6 m）：球被自身遮挡或滑出画面是常态，“新鲜”窗放宽到 500 ms，
    // 避免把短暂看不见误判成丢球（这里是 Kick abort 的主要来源）；远端仍用 kBallFreshMs。
    const double NEAR_BALL_RANGE_M = 0.6;
    const double NEAR_BALL_FRESH_MS = 500.0;
    const double ballFreshMs = (ballRange < NEAR_BALL_RANGE_M) ? NEAR_BALL_FRESH_MS : Brain::kBallFreshMs;
    const bool ballLost = ballAgeMs > ballFreshMs;
    const bool ballMoved = brain->data->ballDetected && ballRange - _minRange > MOVE_RANGE_THRESHOLD;
    if (
        enableAbort 
        && (
            ballMoved
            || ballLost 
        )
    ) {
        // 两类中止分开记：kicked away 是正常结束（球被推/踢出脚下），
        // lost 才是需要关注的“看不见球”。日志分流便于统计。
        if (ballMoved) {
            brain->log->warn("Kick", format("ball kicked away (range %.2f -> %.2f, moved %.2fm), end kick",
                                            _minRange, ballRange, ballRange - _minRange));
        } else {
            brain->log->warn("Kick", format("ball lost (age=%.0fms > %.0fms, range=%.2f), abort kick",
                                            ballAgeMs, ballFreshMs, ballRange));
        }
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }


    if (ballRange < _minRange) _minRange = ballRange;    

    
    bool avoidPushing = brain->config->get_avoid_during_kick();
    double kickAoSafeDist = brain->config->get_kick_ao_safe_dist();
    if (
        avoidPushing
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist
    ) {
        brain->client->setVelocity(-0.1, 0, 0);
        return NodeStatus::SUCCESS;
    }


    double msecs = getInput<double>("min_msec_kick").value();
    double speed = getInput<double>("speed_limit").value();
    msecs = msecs + brain->data->ball.range / speed * 1000;
    if (brain->msecsSince(_startTime) > msecs) { 
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    // 起脚前队友门兜底（放在超时判定之后：被队友堵住也照常到时结束，不把 Kick 钉死）
    if (kickBlockedByTeammate(brain)) return NodeStatus::RUNNING;


    if (brain->data->ballDetected && ballAgeMs <= ballFreshMs) {
        const double ballYawNow = brain->data->ball.yawToRobot;
        const double ballRangeNow = brain->data->ball.range;
        const string role = brain->tree->getEntry<string>("player_role");
        // 贴脚（≤ 0.25 m，相机盲区、ballYaw 不可信）→ 纯前推，vtheta 只对 kickDir；
        // 未贴脚但球偏在侧前方 → 先驻停转向，摆正后再推（见 kickAimOnly）。
        const double pushAngle = (ballRangeNow <= 0.25) ? 0.0 : ballYawNow;
        if (role != "goal_keeper" && kickAimOnly(brain, ballRangeNow, ballYawNow)) {
            return NodeStatus::RUNNING;
        }
        double speed = getInput<double>("speed_limit").value();
        _speed += 0.1; 
        speed = min(speed, _speed);
        if (role == "goal_keeper") {
            // 守门员：推进中逐 tick 跟踪球方位保持转向（同上）
            double vtheta = cap(pushAngle * 1.5, 0.8, -0.8);
            brain->client->crabWalk(pushAngle, speed, vtheta);
        } else {
            double vtheta = _alignVtheta(pushAngle);
            static uint64_t align_log_cnt = 0;
            if (++align_log_cnt % 10 == 0) {
                const double bodyErr =
                    toPInPI(brain->data->kickDir - brain->data->robotPoseToField.theta);
                brain->log->log("Kick", format("align bodyErr=%.2f ballYaw=%.2f vtheta=%.2f range=%.2f",
                                               bodyErr, ballYawNow, vtheta, ballRange));
            }
            brain->client->crabWalk(pushAngle, speed, vtheta);
        }
    } else if (ballAgeMs > ballFreshMs) {
        // 球已看不见（被踢走 / 被腿遮挡超过当前窗口：近距 500 ms、远端 300 ms）：原实现没有 else，
        // 会沿用上一条 crabWalk 速度继续推空，表现为“以为球还在脚下继续顶”。
        brain->log->warn("Kick", format("ball lost (age=%.0fms), stop push kick", ballAgeMs));
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    return NodeStatus::RUNNING;
}

void Kick::onHalted()
{
    _startTime -= rclcpp::Duration(100, 0);
}


// Static variable definition
rclcpp::Time RLVisionKick::_lastExitTime = rclcpp::Time(0, 0, RCL_ROS_TIME);

NodeStatus RLVisionKick::onStart()
{
    const auto snapshot = brain->client->kickSnapshot();
    const double remaining = kick_lifecycle::cooldownRemaining(brain->get_clock()->now().seconds(),
        std::max(snapshot.finished_sec, _lastExitTime.seconds()));
    if (remaining > 0.0 || snapshot.return_pending) {
        brain->data->tmImInVisualKick = false;
        brain->client->setVelocity(0,0,0);
        RCLCPP_INFO_THROTTLE(brain->get_logger(), *brain->get_clock(), 500,
            "[kick_cooldown] previous_round=%llu remaining=%.3fs return_pending=%d",
            static_cast<unsigned long long>(snapshot.round),remaining,snapshot.return_pending);
        return NodeStatus::FAILURE;
    }
    if (!brain->client->matchMotionPermission().kick) {
        brain->data->tmImInVisualKick = false;
        brain->client->setVelocity(0.0, 0.0, 0.0);
        return NodeStatus::FAILURE;
    }
    _startTime = brain->get_clock()->now();
    _isDecelerating = false;
    _visionKickStarted = false;
    _pendingRobocupWalk = false;
    
    // Start deceleration
    startDecelerate(500.0);
    stepDecelerate();
    
    return NodeStatus::RUNNING;
}

NodeStatus RLVisionKick::onRunning()
{
    if (!brain->client->matchMotionPermission().kick) {
        brain->client->abortVisualKick("裁判状态终止踢球回合");
        brain->data->tmImInVisualKick = false;
        brain->client->setVelocity(0.0, 0.0, 0.0);
        recordExitTime();
        return NodeStatus::FAILURE;
    }
    // Check exit flag
    if (brain->data->shouldExitRLVisionKick ||
        brain->data->recoveryState != RobotRecoveryState::IS_READY) {
        brain->data->shouldExitRLVisionKick = false;
        brain->client->abortVisualKick("恢复状态请求退出");
        brain->client->setVelocity(0, 0, 0);
        brain->data->tmImInVisualKick = false;
        recordExitTime();
        return NodeStatus::SUCCESS;
    }
    
    // Handle deceleration phase
    if (_isDecelerating) {
        stepDecelerate();
        
        if (!_isDecelerating) {
            // Deceleration completed
            if (_pendingRobocupWalk) {
                // 回切交给 ZlIo 确认；此处不推进主控，避免故障/阻尼后意外重新启动。
                _pendingRobocupWalk = false;
                // 防御：任何返回 SUCCESS 的出口都不得留下“视觉踢进行中”标志。
                brain->data->tmImInVisualKick = false;
                return NodeStatus::SUCCESS;
            } else if (!_visionKickStarted) {
                // 停步的500ms内球可能滚走/转出视野，不能使用决策时的旧位置盲切模型。
                const auto& ball = brain->data->ball;
                const double age = brain->msecsSince(ball.timePoint);
                const double maxRange = std::min(brain->config->get_auto_visual_kick_enable_dist_max(),
                    brain->get_parameter_or("strategy.visual_kick_handoff_max",0.55));
                const double maxYaw = brain->get_parameter_or("strategy.visual_kick_handoff_ball_yaw",0.80);
                const bool fresh = kick_lifecycle::handoffFresh(brain->data->ballDetected, age,
                    ball.range,ball.yawToRobot,brain->config->get_auto_visual_kick_enable_dist_min(),maxRange,maxYaw);
                const double goalDir = std::atan2(-ball.posToField.y,
                    brain->config->fieldDimensions.length/2.0-ball.posToField.x);
                const double bodyError = toPInPI(goalDir-brain->data->robotPoseToField.theta);
                const bool target = brain->client->kickTargetsActive();
                const bool blocked = brain->isTeammateBlockingKick(0.8,1.05);
                const bool valid = fresh && target && !blocked &&
                    !brain->tree->getEntry<bool>("ball_out") &&
                    std::isfinite(bodyError) && fabs(bodyError)<brain->get_parameter_or("strategy.visual_kick_handoff_body_yaw",0.90);
                brain->log->log("kick/handoff_recheck",format(
                    "accepted=%d detected=%d age_ms=%.1f range=%.3f yaw=%.3f body_error=%.3f target=%d teammate_blocked=%d",
                    valid,brain->data->ballDetected,age,ball.range,ball.yawToRobot,bodyError,target,blocked));
                if (!valid) {
                    brain->data->tmImInVisualKick = false;
                    brain->client->setVelocity(0,0,0);
                    // 尚未向本体发请求：回到追球/调整，不额外施加完整回合冷却。
                    return NodeStatus::FAILURE;
                }
                if (brain->client->RLVisionKick() != 0) {
                    // 位姿未就绪时必须结束本次启动尝试，不能标记成已经在踢球。
                    brain->data->tmImInVisualKick = false;
                    recordExitTime();
                    return NodeStatus::FAILURE;
                }
                _headScanStartTime = brain->get_clock()->now();
                _visionKickStarted = true;
            }
        }
        return NodeStatus::RUNNING;
    }
    
    if (_visionKickStarted) {
        // 踢球前的两段低头，优先级高于追球/扫描（否则会被 CamTrackBall 的 100 ms 更新抹掉）；
        // minHold 取两段各自的时长，防止另一来源在两段之间插队造成反复。
        double headMsec = brain->msecsSince(_headScanStartTime);
        if (headMsec < 300.0) {
            brain->client->requestHead(HeadSource::VisionKick, 0.4, 0.0, 300.0);
        } else if (headMsec < 550.0) {
            brain->client->requestHead(HeadSource::VisionKick, 0.7, 0.0, 250.0);
        }
    }

    // 起脚期间球可能暂时离开视野；模型自行处理它的观察窗。
    // 只有确认回切才正常释放决策锁。裁判/跌倒/越界中断和超时仍可抢占。
    if (_visionKickStarted) {
        const auto state = brain->client->kickSnapshot();
        const double elapsed = brain->get_clock()->now().seconds() - state.requested_sec;
        RCLCPP_INFO_THROTTLE(brain->get_logger(), *brain->get_clock(), 500,
            "[kick_active] round=%llu elapsed=%.3f selected_inference=%d returned=%d detected=%d ball_age_ms=%.1f range=%.3f yaw=%.3f target=%d hit=unverified",
            static_cast<unsigned long long>(state.round),elapsed,state.seen,state.returned,
            brain->data->ballDetected,brain->msecsSince(brain->data->ball.timePoint),
            brain->data->ball.range,brain->data->ball.yawToRobot,brain->client->kickTargetsActive());
        const double hard = std::max(1.5, getInput<double>("max_msec_kick").value()/1000.0);
        const auto decision = kick_lifecycle::decide(state.active, state.seen, state.returned,
            elapsed, std::clamp(brain->get_parameter_or("strategy.kick_activation_timeout_s", 4.0), 0.5, hard), hard);
        const bool out = brain->tree->getEntry<bool>("ball_out");
        if (out || decision != kick_lifecycle::Decision::Wait) {
            const bool normalReturn = !out && decision == kick_lifecycle::Decision::Returned;
            if (!normalReturn) brain->client->abortVisualKick(
                out ? "球已出界" : decision == kick_lifecycle::Decision::ActivationTimeout ?
                "等待模型推理确认超时" : "回合硬超时或接口中断");
            brain->log->log("kick/bt_result", format(
                "round=%llu elapsed=%.3f seen=%d returned=%d normal=%d hit=unverified",
                static_cast<unsigned long long>(state.round), elapsed, state.seen,
                state.returned, normalReturn));
            recordExitTime();
            brain->data->tmImInVisualKick = false;
            brain->client->setVelocity(0, 0, 0);
            // 回切交给 ZlIo 确认；此处不推进主控，避免故障/阻尼后意外重新启动。
            return normalReturn ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
        }
    }
    return NodeStatus::RUNNING;
}


void RLVisionKick::onHalted()
{
    brain->client->abortVisualKick("行为树中断（裁判/接管/跌倒）");
    brain->data->tmImInVisualKick = false;
    brain->client->setVelocity(0.0, 0.0, 0.0);
    // 回切交给 ZlIo 确认；此处不推进主控，避免故障/阻尼后意外重新启动。
    recordExitTime();
    
    _isDecelerating = false;
    _visionKickStarted = false;
    _pendingRobocupWalk = false;
}

void RLVisionKick::recordExitTime()
{
    _lastExitTime = brain->get_clock()->now();
}

void RLVisionKick::startDecelerate(double durationMs)
{
    if (_isDecelerating) {
        return;
    }
    
    _isDecelerating = true;
    _decelStartTime = brain->get_clock()->now();
    _decelDurationMs = durationMs;
}

bool RLVisionKick::stepDecelerate()
{
    if (!_isDecelerating) {
        return true;
    }
    
    double elapsed = brain->msecsSince(_decelStartTime);
    brain->client->setVelocity(0.0, 0.0, 0.0);
    
    if (elapsed >= _decelDurationMs) {
        _isDecelerating = false;
        return true;
    }
    
    return false;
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

// 导航使用短期有效的障碍坐标；场地向量的旋转由纯函数处理，避免减去机器人平移。
static std::vector<strategy_motion::Disc> navigationDiscs(Brain* brain, bool includeBall)
{
    std::vector<strategy_motion::Disc> discs;
    const int self=brain->config->get_player_id()-1;
    const double radius=brain->get_parameter_or("strategy.ready_robot_clearance_m",0.85);
    for (int i=0;i<HL_MAX_NUM_PLAYERS;++i) {
        const auto& tm=brain->data->tmStatus[i];
        const double age=brain->msecsSince(tm.timeLastCom);
        if (i==self || !tm.isAlive || age<0.0 || age>1000.0) continue;
        if (std::isfinite(tm.robotPoseToField.x) && std::isfinite(tm.robotPoseToField.y))
            discs.push_back({{tm.robotPoseToField.x,tm.robotPoseToField.y},radius,i+1});
    }
    int id=100;
    if (brain->get_parameter_or("motion_safety.robot_guard_enabled",true)) {
        const double confidence=brain->get_parameter_or("motion_safety.robot_confidence_threshold",50.0);
        for (const auto& o:brain->data->getRobots()) {
            const double age=brain->msecsSince(o.timePoint);
            if (age<0.0 || age>300.0 || o.confidence<confidence) continue;
            if (std::isfinite(o.posToField.x) && std::isfinite(o.posToField.y))
                discs.push_back({{o.posToField.x,o.posToField.y},radius,id++});
        }
    }
    for (const auto& o:brain->data->getObstacles()) {
        const double age=brain->msecsSince(o.timePoint);
        if (age<0.0 || age>500.0 || o.confidence<brain->config->get_occupancy_threshold()) continue;
        if (std::isfinite(o.posToField.x) && std::isfinite(o.posToField.y))
            discs.push_back({{o.posToField.x,o.posToField.y},0.65,id++});
    }
    const double ballAge=brain->msecsSince(brain->data->ball.timePoint);
    if (includeBall && brain->data->ballDetected && ballAge>=0.0 && ballAge<300.0 &&
        std::isfinite(brain->data->ball.posToField.x) && std::isfinite(brain->data->ball.posToField.y))
        discs.push_back({{brain->data->ball.posToField.x,brain->data->ball.posToField.y},0.60,99});
    if (includeBall) {
        // READY 全队保守保持中圈外，给估计身体中心留出身体近似和白线外余量。
        discs.push_back({{0.0,0.0},brain->config->fieldDimensions.circleRadius+strategy_motion::kReadyRegionMargin,98,true});
    }
    return discs;
}

NodeStatus GoToReadyPosition::tick()
{
    const double now=brain->get_clock()->now().seconds();
    const std::string role=brain->tree->getEntry<string>("player_role");
    const std::string gc=brain->tree->getEntry<string>("gc_game_state");
    if (lastTickSec_<0.0 || now<lastTickSec_ || now-lastTickSec_>0.5 ||
        role!=previousRole_ || gc!=previousGc_) {
        lockedRank_=-1; candidateRank_=-1; arrival_={}; blockedScan_.reset(); bypassSide_=0; routeTime_=-1.; readyObstacleMemory_.clear();
    }
    lastTickSec_=now; previousRole_=role; previousGc_=gc;
    if (!brain->tree->getEntry<bool>("odom_calibrated")) {
        blockedScan_.reset();
        brain->client->setVelocity(0,0,0); return NodeStatus::SUCCESS;
    }
    if (lockedRank_<0) {
        const int rank=five_team::enabled(brain->config->get_num_of_players())
            ? five_team::fieldSlot(brain->config->get_player_id(),fiveKeeper(brain))
            : brain->data->myStrikerIDRank;
        if (five_team::enabled(brain->config->get_num_of_players()) && role=="striker" && rank<0) {
            brain->tree->setEntry<bool>("ready_settled",false);
            brain->client->setVelocity(0,0,0); return NodeStatus::SUCCESS;
        }
        if (candidateRank_!=rank) { candidateRank_=rank; candidateSince_=now; }
        // 给队内广播短暂收敛窗口，随后锁定本次 READY 站位，不因瞬时掉线换目标。
        if (role=="striker" && now-candidateSince_<0.75) {
            brain->client->setVelocity(0,0,0); return NodeStatus::SUCCESS;
        }
        lockedRank_=rank;
    }
    const auto fd=brain->config->fieldDimensions;
    const bool kickoff=brain->tree->getEntry<bool>("gc_is_kickoff_side");
    const bool five=five_team::enabled(brain->config->get_num_of_players());
    const auto target=five ? five_team::ready(fd,role=="striker" ? lockedRank_ : -1,kickoff)
        : strategy_motion::readyTarget(fd,role=="striker" ? lockedRank_ : -1,kickoff);
    const auto pose=brain->data->robotPoseToField;
    const double distance=std::hypot(target.x-pose.x,target.y-pose.y);
    const double yawError=toPInPI(-pose.theta);
    const double distTolerance=getInput<double>("dist_tolerance").value();
    const double thetaTolerance=getInput<double>("theta_tolerance").value();
    const bool regionLegal=strategy_motion::readyRegionLegal(fd,{pose.x,pose.y});
    if (!regionLegal) arrival_={};
    const bool settled=regionLegal && arrival_.update(distance,yawError,now,distTolerance,thetaTolerance,
        brain->get_parameter_or("strategy.ready_settle_s",0.4));
    brain->tree->setEntry<bool>("ready_settled",settled);
    RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),500,
        "[ready_target] rank=%d target=(%.3f,%.3f,0.000) pose=(%.3f,%.3f,%.3f) distance=%.3f yaw_error=%.3f settled=%d region_legal=%d",
        lockedRank_,target.x,target.y,pose.x,pose.y,pose.theta,distance,yawError,settled?1:0,regionLegal?1:0);
    if (settled || (regionLegal && distance<=distTolerance && std::fabs(yawError)<=thetaTolerance)) {
        blockedScan_.reset();
        brain->client->setVelocity(0,0,0); return NodeStatus::SUCCESS;
    }
    // 头部转动造成的短暂离开视野不能立刻清空障碍，否则左右路径会逐帧反转。
    for (const auto& seen:navigationDiscs(brain,true)) {
        bool matched=false;
        for (auto& item:readyObstacleMemory_) {
            const bool numberedPeer=five && seen.id>0 && seen.id<=HL_MAX_NUM_PLAYERS;
            if ((numberedPeer && item.first.id==seen.id) ||
                (!numberedPeer && item.first.allowEscape==seen.allowEscape &&
                std::fabs(item.first.radius-seen.radius)<0.1 &&
                strategy_motion::norm({item.first.center.x-seen.center.x,item.first.center.y-seen.center.y})<0.4)) {
                item={seen,now};matched=true;break;
            }
        }
        if (!matched) readyObstacleMemory_.push_back({seen,now});
    }
    readyObstacleMemory_.erase(std::remove_if(readyObstacleMemory_.begin(),readyObstacleMemory_.end(),
        [now](const auto& item){return now<item.second || now-item.second>1.0;}),readyObstacleMemory_.end());
    std::vector<strategy_motion::Disc> obstacles;
    for (const auto& item:readyObstacleMemory_) obstacles.push_back(item.first);
    const auto observeBlocked=[&](){
        bool rotationSafe=true;
        double nearest=1e9;
        for(const auto& obstacle:obstacles){
            // 中圈是虚拟规则禁区；近脚球仍需保护，避免READY原地转身触球。
            if(obstacle.allowEscape)continue;
            if(obstacle.id==99){
                if(strategy_motion::norm({pose.x-obstacle.center.x,pose.y-obstacle.center.y})<.2)
                    rotationSafe=false;
                continue;
            }
            nearest=std::min(nearest,strategy_motion::norm(
                {pose.x-obstacle.center.x,pose.y-obstacle.center.y}));
        }
        // 太贴近实体时转身也可能碰撞，保持停车；不强行扭动脱困。
        rotationSafe=rotationSafe && nearest>.30;
        const double wz=blockedScan_.update(now,gc=="READY" && distance>distTolerance,
            rotationSafe,brain->config->get_player_id()%2==0?-1:1);
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[ready_escape] action=%s nearest=%.2f elapsed=%.2f wz=%.2f",
            !rotationSafe?"contact_hold":(std::abs(wz)>0.0?"scan_turn":"wait"),nearest,
            blockedScan_.since<0?0.0:now-blockedScan_.since,wz);
        brain->client->setVelocity(0,0,wz);
    };
    const bool segmentSafe=strategy_motion::clearRouteEdge({pose.x,pose.y},cachedRoute_.waypoint,obstacles);
    // 规划最高5Hz；每拍重新检查当前线段，动态障碍出现立即停车，下一规划拍再找路。
    const bool keepDetour=routeTime_>=0.0 && cachedRoute_.detour && !cachedRoute_.blocked &&
        segmentSafe && now-routeTime_<5.0 &&
        strategy_motion::norm({pose.x-cachedRoute_.waypoint.x,pose.y-cachedRoute_.waypoint.y})>0.3;
    if (!keepDetour && (routeTime_<0.0 || now-routeTime_>=0.2)) {
        cachedRoute_=strategy_motion::route({pose.x,pose.y},target,obstacles,bypassSide_,
                                           fd.length/2.0,fd.width/2.0);
        routeTime_=now;
    } else if (!segmentSafe) {
        observeBlocked(); return NodeStatus::SUCCESS;
    }
    const auto& route=cachedRoute_;
    RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
        "[ready_route] blocked=%d detour=%d obstacles=%zu waypoint=(%.2f,%.2f)",
        route.blocked,route.detour,obstacles.size(),route.waypoint.x,route.waypoint.y);
    if (route.blocked) { observeBlocked(); return NodeStatus::SUCCESS; }
    blockedScan_.reset();
    double vxLimit=getInput<double>("vx_limit").value();
    const double vyLimit=getInput<double>("vy_limit").value();
    if (brain->distToBorder()>-0.6) vxLimit=std::min(vxLimit,0.6);
    if (route.detour) vxLimit=std::min(vxLimit,1.0);
    auto command=strategy_motion::goTo({pose.x,pose.y,pose.theta},target,route.waypoint,0.0,
        vxLimit,vyLimit,brain->get_parameter_or("strategy.ready_turn_limit",0.9),distTolerance);
    // 到位后只纠正朝向，绝不为旁边未挡路的队友继续横移。
    brain->client->setVelocity(command.vx,command.vy,command.wz);
    return NodeStatus::SUCCESS;
}

NodeStatus SmartFindBall::onStart()
{
    startSec_=brain->get_clock()->now().seconds();
    lastTheta_=brain->data->robotPoseToOdom.theta; accumulatedYaw_=0.0; bypassSide_=0;
    lastSearchSec_=startSec_;travelStartSec_=-1.;
    const double age=brain->msecsSince(brain->data->ball.timePoint);
    direction_=(age<5000.0 && std::isfinite(brain->data->ball.yawToRobot))
        ? (brain->data->ball.yawToRobot>=0.0 ? 1 : -1)
        : (brain->config->get_player_id()%2==0 ? -1 : 1);
    searchScan_.reset(startSec_,lastTheta_,brain->data->headYaw,brain->data->headPitch,
        age>=0. && age<5000. && std::isfinite(brain->data->ball.yawToRobot)
            ? brain->data->ball.yawToRobot : 0.,
        age>=0. && age<5000. && brain->data->ball.range<.6 ? .70 : .22);
    return onRunning();
}

NodeStatus SmartFindBall::onRunning()
{
    const double ballAge=brain->msecsSince(brain->data->ball.timePoint);
    if (brain->data->ballDetected && ballAge>=0. && ballAge<=Brain::kBallFreshMs) {
        brain->client->releaseHead(HeadSource::SearchStable);
        brain->client->setVelocity(0,0,0); return NodeStatus::SUCCESS;
    }
    const double elapsed=std::max(0.0,brain->get_clock()->now().seconds()-startSec_);
    const double theta=brain->data->robotPoseToOdom.theta;
    const double now=brain->get_clock()->now().seconds();
    const double dt=now-lastSearchSec_;
    const double delta=toPInPI(theta-lastTheta_);
    // 使用里程计的有向增量，拒绝跳变；反向摆动不算新增覆盖。
    if(dt>0. && dt<=.5 && std::isfinite(delta) && std::fabs(delta)<=1.5*dt)
        accumulatedYaw_=std::max(0.,accumulatedYaw_+direction_*delta);
    lastTheta_=theta;lastSearchSec_=now;
    const bool reliable=brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const auto scan=searchScan_.update(brain->get_clock()->now().seconds(),theta,
        brain->data->headYaw,brain->data->headPitch);
    brain->client->requestHead(HeadSource::SearchStable,scan.pitch,scan.yaw,0.);
    RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),500,
        "[search_scan] stage=%s move=%d body_rate=%.3f head_cmd=(%.2f,%.2f) head_actual=(%.2f,%.2f)",
        search_observation::name(searchScan_.stage),scan.move,searchScan_.rate,
        scan.yaw,scan.pitch,brain->data->headYaw,brain->data->headPitch);
    if (!scan.move) { brain->client->setVelocity(0,0,0); return NodeStatus::RUNNING; }
    const auto phaseState=travelStartSec_>=0. && brain->tree->getEntry<bool>("odom_calibrated")
        ? strategy_motion::SearchPhase::Travel
        : strategy_motion::searchPhase(elapsed,accumulatedYaw_,brain->tree->getEntry<bool>("odom_calibrated"));
    if (phaseState==strategy_motion::SearchPhase::Look) { brain->client->setVelocity(0,0,0); return NodeStatus::RUNNING; }
    const double turnLimit=std::clamp(brain->get_parameter_or("strategy.search_turn_speed",0.7),0.1,0.8);
    const double turn=turnLimit*direction_;
    RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
        "[search_progress] elapsed=%.2f swept=%.2f phase=%d turn=%.2f",
        elapsed,accumulatedYaw_,static_cast<int>(phaseState),turn);
    if (phaseState==strategy_motion::SearchPhase::Turn) {
        brain->client->setVelocity(0,0,turn); return NodeStatus::RUNNING;
    }
    const auto fd=brain->config->fieldDimensions;
    const auto pose=brain->data->robotPoseToField;
    const int rank=brain->data->myStrikerIDRank;
    const double searchSpeed=brain->get_parameter_or("strategy.search_walk_speed",0.45);
    if(travelStartSec_<0.) travelStartSec_=now;
    const double legSeconds=strategy_motion::searchLegSeconds(fd.length,searchSpeed);
    const int phase=static_cast<int>(std::max(0.0,now-travelStartSec_)/legSeconds)%2;
    // 每名前锋负责不同横向带，避免全队丢球后拥向同一个 READY 点。
    strategy_motion::Vec target{(phase==0 ? -0.20 : 0.20)*fd.length,
                               ((rank%3)-1)*fd.width*0.25};
    if (reliable) target={brain->data->tmBall.posToField.x,brain->data->tmBall.posToField.y};
    if(five_team::enabled(brain->config->get_num_of_players())) {
        const int slot=five_team::fieldSlot(brain->config->get_player_id(),fiveKeeper(brain));
        if(slot<0){brain->client->setVelocity(0,0,0);return NodeStatus::RUNNING;}
        target=five_team::search(fd,slot,phase,reliable,
            {brain->data->tmBall.posToField.x,brain->data->tmBall.posToField.y});
        RCLCPP_INFO_THROTTLE(brain->get_logger(),*brain->get_clock(),1000,
            "[five_search] slot=%d hint=%d phase=%d target=(%.2f,%.2f)",slot,reliable,phase,target.x,target.y);
    }
    target.x=std::clamp(target.x,-fd.length/2.0+1.0,fd.length/2.0-1.0);
    target.y=std::clamp(target.y,-fd.width/2.0+0.8,fd.width/2.0-0.8);
    if(five_team::enabled(brain->config->get_num_of_players())) {
        Point laneTarget;laneTarget.x=target.x;laneTarget.y=target.y;
        double vx,vy,w;
        if(brain->calcKickLaneYieldVelocity(laneTarget,vx,vy,w)) {
            brain->client->setVelocity(vx,vy,w);return NodeStatus::RUNNING;
        }
    }
    auto route=strategy_motion::route({pose.x,pose.y},target,navigationDiscs(brain,false),bypassSide_,
                                      fd.length/2.0,fd.width/2.0);
    if (route.blocked) { brain->client->setVelocity(0,0,turn); return NodeStatus::RUNNING; }
    if (std::hypot(target.x-pose.x,target.y-pose.y)<0.6) {
        brain->client->setVelocity(0,0,turn); return NodeStatus::RUNNING;
    }
    auto command=strategy_motion::goTo({pose.x,pose.y,pose.theta},target,route.waypoint,pose.theta,
        searchSpeed,0.25,turnLimit,0.5);
    brain->client->setVelocity(command.vx,command.vy,command.wz);
    return NodeStatus::RUNNING;
}

void SmartFindBall::onHalted()
{
    brain->client->releaseHead(HeadSource::SearchStable);
    brain->client->setVelocity(0,0,0);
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
    const auto delta=strategy_motion::fieldReturnDelta(fd,
        {brain->data->robotPoseToField.x,brain->data->robotPoseToField.y},valve);
    if (strategy_motion::norm(delta)<0.01) {
        brain->client->setVelocity(0,0,0);
        return NodeStatus::SUCCESS;
    }
    dir=std::atan2(delta.y,delta.x);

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
    if (!brain->client->matchMotionPermission().recover) return NodeStatus::SUCCESS;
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

