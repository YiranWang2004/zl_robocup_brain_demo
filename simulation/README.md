# Z01 在 dancer-rcssservermj 中比赛

本机已配置运行环境，启动脚本自动加载依赖。新机器先看[构建和依赖](#构建和依赖)。

## 启动仿真比赛

默认 **Large 3v3**，使用 Z01、RGB-D 和测量定位。在仓库根目录打开三个终端，依次运行。下方示例使用本机 GPU，使用默认 CPU 时去掉两处 `--gpu`。

**终端 1 · 服务器和 MuJoCo 窗口**

```bash
bash scripts/start_sim_server.sh
```

**终端 2 · A 队 Blue（29 号队）**

```bash
bash scripts/start_sim_game.sh --only-team a --gpu
```

**终端 3 · B 队 Red（30 号队）**

```bash
bash scripts/start_sim_game.sh --only-team b --gpu
```

等两队都显示 **摆放完成**，点击 MuJoCo 窗口，按 **K** 让左队开球，或按 **J** 让右队开球。结束时先在两队终端按 `Ctrl+C`，再停止服务器。

### 常用选项

| 需要的配置 | 操作 |
| --- | --- |
| Large 5v5 | 三条命令都加 `--players 5` |
| Middle 3v3 | 三条命令都加 `--field middle` |
| Middle 5v5 | 三条命令都加 `--field middle --players 5` |
| 一个终端启动两队 | 用 `bash scripts/start_sim_game.sh --gpu` 代替终端 2 和 3 |
| 无窗口运行 | 服务器命令加 `--no-render`，等双方摆放完成后另开终端执行 `bash scripts/start_sim_server.sh --kickoff left` 或将 `left` 换成 `right` |
| 改队名和队号 | 在某一队的启动命令后加 `--team ZJUDancer --team-id 31` |

每次运行 `start_sim_game.sh` 都会打印本次的 `build/rcss-game.*/` 目录，每名球员一份日志，如 `Blue_2.log`。服务器日志在 `build/rcss-server/console.log`。原生视觉模块仍会写入 `~/vision_logs/`。

先注册的队伍是主队。按启动提示中的实际左右侧选择 K/J，松开按键时生效，换边后也按当前左右侧开球。

### 单人和原有单队入口

需要直接运行原有程序时，先在该终端加载环境，再任选一个命令。单队入口默认队名为 `ZJUDancer`、队号为 29，保留终端输出。

```bash
source "$HOME/.local/share/zl-rcss/env.sh"
build/rcss/z01_player --number 2
# 或
python3 simulation/start_team.py
```

### 参数和场地

| 球员参数 | 服务器场地 | 服务器规则 | Brain 地图 |
| --- | --- | --- | --- |
| `--field large --players 3` | `hsl_l_26` | `lf_26` | `rcap_large` |
| `--field large --players 5` | `hsl_l_26` | `la_26` | `rcap_large` |
| `--field middle --players 3` | `hsl_m_26` | `mf_26` | `adult_size` |
| `--field middle --players 5` | `hsl_m_26` | `ma_26` | `adult_size` |

* 球员默认连接 `127.0.0.1:60000`。更换端口时，服务器用 `--aport`，球员用 `--port`。监视器默认使用 60001，服务器和无窗口开球命令可加 `--mport`。单人程序默认 `--number 1`，可用 `--role striker` 或 `--role goal_keeper`。整队脚本支持多次指定 `--role 1=striker --role 3=goal_keeper`。同队共用队号，在同一主机通过回环 UDP 端口 `40000 + 16 × 队号 + 球衣号` 通信。
* `--home-side` 表示连接时服务器主队所在侧，两队应传同一个值。当前服务器初始主队在左，先注册的队伍为主队。直接从后续半场连接时以服务器实际主队位置为准。客户端在观察到正常半场或加时半场切换后换边。传入 `right` 只改变客户端的解释，无法要求服务器交换主客队。
* `--timeout` 以墙钟秒数限制 TCP 等待，3v3 默认 10 秒，5v5 默认 60 秒。多人加入、离开时服务器会重新编译模型和渲染场景。这个上限不改变正常处理速度。持续 **2 秒仿真时间**没有 RGB-D 图像会单独报错。
* `--cycles N` 在 N 个传感器周期后退出，默认持续运行。`--runtime DIR` 覆盖环境变量 `ZL_RUNTIME`，指向含 `manifest.json`、`config` 和 `install` 的外置目录。
* 日志中 `gc=0/1/2/3/4` 对应 Initial、Ready、Set、Playing、Finished。`ticks` 统计行为树收到的图像数，`skipped` 记录缺少采集时刻反馈的帧，`resets` 记录摆放或搬运后的重置，`odom` 统计有效里程计样本。

## 构建和依赖

`z01_player` 使用实机 VisionNode、Brain、`game.xml` 和外部运控。每名球员有一个 C++ 进程和一个本地 Python 运控子进程，无需启动 ROS 2。`COLCON_IGNORE` 将仿真构建与实机工作区隔开。

启动脚本默认读取相邻的 `../dancer-rcssservermj` 源码。当前服务器对所有机型使用 8 次 2.5 ms 积分，每个控制周期 20 ms。服务器同步运行，启用 RGB-D，每 2 个周期采集一帧，延迟 2 个周期。可通过 `RCSSSERVERMJ_REPO` 和 `RCSSSERVERMJ_PYTHON` 指定其他服务器目录和解释器。

本机的用户环境文件不随 Git 分发。手动构建和运行下方联测命令时，先在仓库根目录加载环境。

```bash
source "$HOME/.local/share/zl-rcss/env.sh"
```

Linux x86_64 需要 C++17、CMake 3.22 以上、Ninja、Git LFS、Eigen3、yaml-cpp、BehaviorTree.CPP 4、OpenCV、Boost、PCL 和 VTK 的开发文件。本机使用 BehaviorTree.CPP 4.6.2、OpenCV 4.6、PCL 1.14、VTK 9.1。默认从仓库内压缩包解出 ONNX Runtime 1.23.2 CPU 库。两份视觉 ONNX 已在本机检出。新工作区先用 Git LFS 获取模型。

```bash
git lfs pull --include="src/vision/model/det_261130_v8sp2.onnx,src/vision/model/seg_261112.onnx"
cmake -S simulation -B build/rcss -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/rcss -j8
ctest --test-dir build/rcss --output-on-failure
```

GPU 版使用单独的构建目录、同版本的头文件和库。启动脚本默认使用下方的库目录，可用 `GPU_LIB` 覆盖。本机验证使用 ONNX Runtime 1.22.0、CUDA 12、cuDNN 9 和 RTX 5090。原生推理代码在 CUDA 不可用时会回退 CPU，联测的 `--cuda` 会检查两个模型的 provider。

```bash
export GPU_INC="$PWD/../B-Human/Util/onnxruntime/include"
export GPU_LIB="$PWD/../B-Human/Build/Linux/SimServer/OnnxGpu"
cmake -S simulation -B build/rcss-gpu -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DONNXRUNTIME_INCLUDE_DIR="$GPU_INC" -DONNXRUNTIME_LIBRARY="$GPU_LIB/libonnxruntime.so.1"
cmake --build build/rcss-gpu -j8
```

### 外部运控及 Python

* 运控包从 [Zvalley 官方 v1.2.28.1](https://github.com/Zvalley-Robotics/zl_robot_lite_public/releases/tag/v1.2.28.1) 获取，使用包内 1.2.28 运行时。厂商标注 Ubuntu 22.04、ROS 2 Humble、amd64。本机 Ubuntu 24.04 使用 Python 适配层调用原包接口。原包和权重均保持在仓库外。
* 本机已按官方校验文件和 [Ed25519 公钥](https://raw.githubusercontent.com/Zvalley-Robotics/zl_robot_lite_public/v1.2.28.1/signing/public_key.key) 验签。归档 `zl_robot-1.2.28.1-linux-amd64.tar.gz` 的 SHA256 为 `0990ba9e071ec84f77389caf8297a781079ab8d60e8c2b817645e368e11cc0af`。解压根目录为 `$HOME/.local/share/zl-rcss/vendor/zl_robot-1.2.28.1-linux-amd64`。
* 工作进程使用 PATH 上的 `python3`，本机为 Python 3.12、numpy 1.26.4、scipy 1.17.1、onnxruntime 1.23.2、PyYAML 6.0.4、opencv-python-headless 4.11.0.86。CMake 配置时若已设置 `ZL_RUNTIME`，会加入外部策略测试。也可以通过 `-DZL_RUNTIME=/path/to/installation` 指定测试包。
* 服务器使用单独的 Python 解释器 `$SPY`。本机为 Python 3.12、numpy 2.5.5、glfw 2.11.1、mujoco-core 4.0.1、PyOpenGL 3.1.10 和 EGL，避免与运控的 numpy 1.x 环境混用。

## 联测

`live.py` 在回环地址的临时端口启动、清理测试服务器。默认是四组单人协议测试和一次关闭 RGB-D 的超时测试。`--teams` 填满两队。`--native` 检查 32 帧原生检测、分割和行为树调用，输出首帧后 31 帧的平均相机处理时间。`--motion` 先原地站立，再比较前行时的里程计增量和实际位移。`--match` 使用完整球员程序和真实裁判消息，执行 150 个周期，从 Initial 进入 Ready。

```bash
SERVER=../dancer-rcssservermj
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss --teams
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss --native
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss --motion
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss --match
export GPU_LIB="${GPU_LIB:-$PWD/../B-Human/Build/Linux/SimServer/OnnxGpu}"
export LD_LIBRARY_PATH="$GPU_LIB:$LD_LIBRARY_PATH" CUDA_CACHE_PATH="$ZROOT/cache/cuda"
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss-gpu --native --cuda
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss-gpu --match --teams --cuda --field middle --players 5
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss-gpu --recovery --cuda
"$SPY" -B simulation/tests/live.py "$SERVER" build/rcss-gpu --match --cycles 3400 --cuda
```

`--recovery` 在独立服务器上使用监视器让 2 号球员在 Ready 阶段向前倒地，检查起身、恢复行走和直立状态。`--match --cycles N` 可延长联测，比赛阶段和是否触球由实际裁判和球员决定。测试与正式队伍使用相同的本机队友端口，请分开运行。

### 本机验证记录

在 demo `49a79b2` 和服务器 `359f2cb` 的基础上应用本次修改。以下均为仿真测试，未进行完整上下半场比赛或实机验收。

| 测试 | 结果 |
| --- | --- |
| CPU、GPU 构建 | 各通过 24 项 CTest，含外部运控测试。单人 CPU 实际运行到 Ready |
| GPU 满员开场 | Large、Middle 各 3v3 和 5v5，每名球员 150 个周期，两个视觉模型均启用 CUDA |
| Large 3v3 延长联测 | 六名球员均完成 1,650 个周期并进入 Playing，双方收到本机队友消息 |
| 前向倒地 | 一次实测在第 106 周期切入起身，第 206 周期恢复行走 |
| 单人踢球、处罚和换边 | 独立测试服务器记录到自主踢球约 1 秒后球移动约 4.2 m。随后在测试端触发推人处罚、解罚和半场切换，搬运和换边各重置一次 |
| 积分步长对照 | 保持原厂增益，5 ms × 4 改为 2.5 ms × 8 后，静止段最后 56 个周期中，左腕 yaw 速度绝对值的中位数从约 20.51 降至 0.0045 rad/s。约 4 秒前行段实测 1.408 m，里程计增量 1.492 m |

## 接口边界与已知误差

* 每个传感器周期执行一次运控，只回一次 `(syn)`。有新图像才调用 `Brain::tick()`。球员忽略 See，不向感知或定位提供世界坐标与真值球。位置仅用于摆放确认、判断搬运和独立测试诊断。裁判消息走原生 v20 回调。
* 按图像采集时刻的 IMU、头部关节和 Z01 XML 外参计算 `/robot/head_to_base`。保留实机 `vision.yaml` 内参、0.83 m 基座高度、0.109 m 球半径，不发布 CameraInfo。深度使用毫米。帧头内参仅做协议检查。
* Initial 在本队半场沿边线均匀排开，奇数号在本队左边、偶数号在右边，距边线外 0.5 m、朝向场内。实际搬运或换边后保留 Brain、行为树和队友通信，清理旧观测和相机历史，重置运控和里程计，通过原生 SelfLocateEnterField 定位。原地处罚只走裁判逻辑。
* 服务器收发 29 路关节。走路和起身策略使用 27 路，踢球使用含头部的 29 路。仅在原厂接口需要完整表时将 waist_pitch 和 waist_roll 补零，其他缺测报错。走路由 Brain 控头，起身使用原包的串并联踝转换。切换在目标策略的关节空间内按原厂帧数过渡，保留原厂增益。踢球适配器和实机 ZlIo 的部分计时仍使用现实时间，仿真速度会影响这些时限。
* fullbody 以 50 Hz 更新，Brain 使用 `consistent`、尺度 1。保留原厂起算逻辑，起身期间不发布有效里程计。实测静止落地阶段累计约 0.13 m 前向偏移，后续由原生视觉定位校准。
* `rcap_large` 与 Large 的 26 个地面地标重合，球门宽高分别为 2.60 × 1.80 m 和 2.85 × 1.90 m。Middle 采用 `adult_size`，同名地标平均相差 0.097 m、最大 0.226 m。这是地图几何差异，实际定位还取决于可见地标、关联和测量误差。可运行 `build/rcss/field_test` 复算。
* 两个视觉 ONNX 和原样保留的 `adapter/ros2_shim` 来自 experiment 的 `eceab3bdb6d2db6c4a14575c37d4bf67c95cce0d`。参考流程见相邻仓库 `B-Human/docs/rcssservermj-integration.md`。
