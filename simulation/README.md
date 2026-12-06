# Z01 → rcssservermj 原生比赛客户端

本目录构建现有 Brain、最小 ROS API 兼容层和 Z01 运控适配器。无需安装 ROS 2。
server 沿用原有 TCP 比赛协议和裁判。视觉支持 `See` 以及可选的 RGB-D 图像输入。

**当前可运行接口与裁判流程；此前官方 PD 在 5 ms 物理步长下有振荡／漂移，尚不能认定完整比赛行为验收通过。按要求保留官方 PD。** 结果见 [VALIDATION.md](VALIDATION.md)。

## 本机启动

打开三个终端。以下命令启动 middle 3v3，使用真值定位。

终端 1，在 server 仓库运行原生入口

```bash
cd /home/yiranwang/ZJUDancer/dancer-rcssservermj
PYTHONPATH=src ../zl_robocup_brain_demo/.local/venv/bin/python -m rcsssmj --sequential --sync --rules mf_26 --field hsl_m_26
```

终端 2，在 Brain 仓库启动蓝队

```bash
cd /home/yiranwang/ZJUDancer/zl_robocup_brain_demo
./build_sim/run_player --team-mode --team Z01Blue --team-id 29 --field middle --localization truth
```

终端 3，在 Brain 仓库启动红队

```bash
cd /home/yiranwang/ZJUDancer/zl_robocup_brain_demo
./build_sim/run_player --team-mode --team Z01Red --team-id 39 --field middle --localization truth
```

等 server 日志显示六名球员已加入，在 MuJoCo 窗口按 **K** 让左队开球，或按 **J** 让右队开球。先加入的队伍是主队，在上半场位于左侧。结束整场时在 server 终端按 **Ctrl+C**，两队客户端随连接关闭退出。只结束一队时，在该队终端按 **Ctrl+C**，客户端会清理本队三名球员。

large 3v3 使用 server 参数 `--rules lf_26 --field hsl_l_26`，两队客户端使用 `--field large`。两队均可指定 `--localization measured` 使用测量里程计与视觉定位。1 号守门，2、3 号前锋。Brain 的地图尺寸和 34 个标志点与 server 对齐。

客户端默认连接 `127.0.0.1:60000`，可通过 `--host` 和 `--port` 指向独立 server。客户端启动后打印本队日志目录，默认位于 `simulation/logs/`，每名球员有自己的日志和 CSV。无图形环境可用 server 原生 `--no-render`，通过已有 monitor 端口发送 `(kickOff left)` 开球。

### RGB-D 比赛

在 Brain 仓库构建带实机视觉节点的客户端。需要 PCL 开发库、ONNX Runtime C++ 头文件和共享库。

```bash
cmake -S simulation -B build_sim/rgbd -DZ01_RGBD_VISION=ON
cmake --build build_sim/rgbd -j4
```

server 在原命令中加 `--rgbd`。无显示器时可加 `--no-render` 并设置 `MUJOCO_GL=egl`，头部相机仍会渲染。
两个队伍各用一条客户端命令。这里假设 `DET` 和 `SEG` 分别指向当前实机视觉配置对应的 YOLO 检测和场线分割 ONNX 文件。

```bash
./build_sim/rgbd/run_player --team-mode --team Z01Blue --team-id 29 --field middle --localization truth \
  --rgbd --detection-model "$DET" --segmentation-model "$SEG"

./build_sim/rgbd/run_player --team-mode --team Z01Red --team-id 39 --field middle --localization truth \
  --rgbd --detection-model "$DET" --segmentation-model "$SEG"
```

`--localization measured` 同样可用。只验证图像、深度与采集位姿时，可用普通构建运行单人诊断 `./build_sim/run_player --rgbd --no-com --test-cmd 0,0,0 --duration 2`，无需视觉权重。成功接收后会打印分辨率和四个内参。

仿真的相机定义在 server 的 `src/rcsssmj/resources/robots/Z01/robot.xml`。`camera_mount` 定义相机相对于俯仰关节的位姿，`rgbd` 定义分辨率和内参。当前使用示例内参及 640×480。更换标定时，更新 `resolution`、`focalpixel` 和 `principalpixel`，其中 `principalpixel = ((W−1)/2−cx, (H−1)/2−cy)`。`sensorsize` 保留有效的正数尺寸，`focalpixel` 和 `principalpixel` 指定像素标定。客户端默认读取同级 `dancer-rcssservermj` 的这份 XML，也可通过 `--camera-model` 指定 server 正在使用的模型文件。实机继续从 `CameraInfo` 和 `/robot/head_to_base` 接收逐机标定。

## 重建环境

Linux x86_64，系统需要 C++17 编译器、CMake、Eigen3、OpenCV、LibXml2 和 yaml-cpp 开发库。Python 需要 3.11+。
首次构建会下载并校验 BehaviorTree.CPP 4.7.2。离线构建可将同版本的源码放入 `.local/deps/behaviortree_cpp/`。

在已经解压官方 v1.2.26 AMD64 发行包的机器上运行：

```bash
./scripts/setup_sim.sh \
  --runtime /home/yiranwang/ZJUDancer/Z01/local/zl_robot \
  --server /home/yiranwang/ZJUDancer/dancer-rcssservermj
```

脚本校验 SHA-256、导入 `.local/motion`、建立 `.local/venv`、按 server 的 requirements 安装 MuJoCo 4.0.1 和官方运控所需的 Python 依赖，再构建与运行 CTest。每个球员客户端启动并回收一个官方运控子进程。系统开发库缺失时 CMake 会指出缺少的包。不从第三方重新下载策略，不修改实机配置覆盖层。

运行资产遵循官方发行包的专有 EULA；开源 Brain 与机器人资源的许可不覆盖这些资产。详见 [PROVENANCE.md](PROVENANCE.md)。

## 数据与控制路径

```mermaid
flowchart LR
    S[rcssservermj 原有 TCP 协议] --> P[S 表达式解析 / 队伍坐标转换]
    P -->|GS| G[裁判状态 / 分数 / 处罚映射]
    P -->|See| V[相机 FK / 球与机器人 / 标志点]
    P -->|RGB-D| D[彩色图 / 对齐深度图 / CameraInfo / 采集时刻的相机位姿]
    D --> N[实机共用 VisionNode]
    N --> B
    N --> F
    P -->|HJ / GYR / quat| M[关节与 IMU]
    P -->|现有 torso_pos，仅 truth| T[真值定位]
    M -->|仅 measured| O[v27 里程计 + Brain 视觉定位]
    G --> B[原有 Brain / 行为树 / ZlIo]
    V --> B
    T --> B
    O --> B
    B -->|cmd_vel / intent / head_control| C[仿真状态机 / 策略选择]
    M --> C
    V -->|实机 Ball 消息| F[共用 BallFwd]
    F --> C
    B -->|KickTargets 球门位置和法线| C
    C --> W[官方 Python PolicyRuntime / adapter / ONNX]
    W --> A[JointCommands / 起身踝转换]
    A -->|原有 q,dq,kp,kd,tau + syn| S
```

| 模式 | 机器人场地位置 | 球位置 | 球门目标 |
|---|---|---|---|
| `truth` | 现有 `torso_pos` + IMU 姿态，经本地 `/soccer/ground_truth_pose` 给 Brain | `See` 或 RGB-D 视觉检测，经相机位姿转换到本体水平坐标 | Brain 的场地位姿 + 对方球门坐标 |
| `measured` | v27 用关节、IMU 和策略 ID 积分里程计，Brain 用所选视觉模式的标志点定位 | 同上 | 同上，取视觉校正后的位姿 |

里程计在首次开局摆放后才建立原点，避免客队初始朝向被错误锁定。测量模式在入口就清除 `torso_pos`，不用于初始化、位置修正或重置检测。
两种模式均无球真值协议扩展；IMU `quat` 是 server 原有姿态反馈。
默认 `See` 模式直接转换 server 提供的符号检测。RGB-D 模式调用共用的 `VisionNode` 做图像同步、检测、分割和三维投影。

Brain 与适配器在同一进程内，通过最小消息层连接：

- Brain → 运控：`/cmd_vel`、`/robot/input/intent`、`/robot/external/head_control`。
- 运控 → Brain：`/robot/state`、`/robot/driver/joint_states`、`/robot/imu/nav_all`、`/robot/odometry/odom`、`/robot/recovery_state`、`/robot/rl_manager/status`、`/robot/router/active_intent`。
- 感知 → Brain：`/soccer/detection`、`/soccer/ball`、`/robot/head_to_base`，真值模式额外发布本地 `/soccer/ground_truth_pose`。球经过共用 `BallFwd` 转发，球门位置和法线由共用 `KickTargets` 发布。符号视觉只发布机器人检测，仿真只保留队内通信防撞。
- 队内通信：两端共用 `BrainCommunication` 收发、组包和校验，UDP 端口为 `10000 + team_id`，10 Hz。仿真使用 `127.255.255.255`，实机在 `src/brain/config/config_local.yaml` 设置 `team_communication.broadcast_ip`。仿真通过原有 `GS` 提供和实机相同的 v20 裁判状态解释。

server 物理子步 2.5 ms、每八步提供一次控制反馈；ONNX 推理 50 Hz，Brain tick 100 Hz，`See` 25 Hz。使用原有 `--sequential --sync --no-realtime`，超时和调度依照仿真时间。

## 策略契约与代码

| 策略 | 输入 | 输出与后处理 |
|---|---|---|
| `z01_pa_walk` | 当前 92 + 历史 460，5 帧按观测项排列；角速度、重力、速度指令、27 关节 q/dq、上次 action、步态相位 | 27 action；`reference + 0.25 × action`；头部由 Brain 控制；并联踝电机角 |
| `t4_kicking` | 当前 130 + 历史 475；包含球位置历史 15×2、可见性、球门 xy、球门方向与踢球时间 | 29 action，含头部；并联踝电机角；沿用官方结束条件 |
| `z01_amp_recovery` | 4 帧 × 90，按时间排列；串联关节角与速度 | 27 action；官方 `robot_common` 转为并联电机目标与增益 |

server 球检测转换为实机 `/soccer/ball` 消息，使用 torso yaw 对齐的水平坐标系。官方 adapter 处理时间戳、历史、球门坐标转换和动作结束条件。仿真自动视觉踢球触发距离设为 0.25–0.75 m。

- `src/sim_adapter/run_player.cpp`：入口、参数、时钟、队伍侧、连接与主循环。
- `src/sim_adapter/sim/src/z01_bridge.cpp`：消息接口、感知、裁判、状态切换与执行器协议。
- `src/sim_adapter/official_motion.py`：从本机发行包加载官方策略运行时和 v27 估计器。
- `src/sim_adapter/sim/src/z01_policy.cpp`：客户端与运控子进程的本机通信。
- `simulation/config/runtime_manifest.json`：可复现的发行资产版本与校验和。

单机器人诊断示例（需要自行启动相同协议的 server）：

```bash
./build_sim/run_player --port 60000 --team Debug --num 1 --no-com \
  --field middle --localization truth --test-cmd 0,0,0 --duration 10 \
  --telemetry /tmp/z01-stand.csv --protocol-log /tmp/z01-wire.txt
```

`--test-cmd` 和 `--test-kick-at` 用于诊断，会绕过 Brain 的比赛运动门控，不用于比赛启动。

## 验证命令

```bash
ctest --test-dir build_sim --output-on-failure
.local/venv/bin/python src/sim_adapter/sim/test/model_contract.py
python3 src/sim_adapter/sim/test/match_smoke.py --field middle --localization truth
```

`match_smoke.py` 通过同样的一个 server 命令和两个客户端命令启动专用端口上的 3v3，使用 server 现有 `--time 535` 将首半场剩余计时缩至 65 秒，检查六台客户端经过五种主状态并退出。该 server 在 READY／SET 期间也计比赛时间。测试确认端口空闲，结束后自动清理自己的进程。
