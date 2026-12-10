# Z01 原生仿真客户端

本目录将 Z01 接入 `dancer-rcssservermj`。客户端编译并调用上游 Brain、行为树和视觉节点。适配层处理 server 的 TCP、模拟传感器、官方运控子进程和执行器协议。

## 本机构建

需要 C++17、CMake、Eigen3、OpenCV、LibXml2、yaml-cpp、Python 3.11+ 和 ROS 2 Humble 开发环境。从仓库根目录运行以下命令。安装过程使用 `simulation/runtime/` 中通过 Git LFS 管理的官方 Z01 发行包，将完整运行时解压到 `simulation/.local/runtime/`，并将仿真所需的模型、头文件和静态库导入 `simulation/.local/motion/`。

```bash
git lfs pull
python3 simulation/setup.py --server ../dancer-rcssservermj
ctest --test-dir simulation/build --output-on-failure
```

也可以用 `--runtime PATH` 指定同版本的官方归档或已解压目录。已有可用的本机运行资产时，可将 `simulation/.local` 指向该运行目录，再执行 `cmake -S simulation -B simulation/build` 和 `cmake --build simulation/build -j4`。资产版本与许可见 [PROVENANCE.md](PROVENANCE.md)。

`run_player` 会从同一构建目录启动 `z01_motor_transport`，并使用官方头部插值、模型切换平滑、关节路由和踝关节转换。运行比赛时使用支持 `motor_at` 指令的 server，使 200 Hz 电机目标在 50 Hz 仿真通信周期内按时生效。

## 3v3 比赛

在三个终端运行一个 server 和两队客户端。Middle 使用以下命令，客户端默认连接 `127.0.0.1:60000`。

```bash
# server 仓库。下面的 Python 路径相对于 server 仓库。
PYTHONPATH=src ../zl_robocup_brain_demo/simulation/.local/venv/bin/python -m rcsssmj --sequential --sync --rules mf_26 --field hsl_m_26
```

```bash
# Brain 仓库，蓝队
./simulation/build/run_player --team-mode --team Z01Blue --team-id 29 --field middle --localization truth
```

```bash
# Brain 仓库，红队
./simulation/build/run_player --team-mode --team Z01Red --team-id 39 --field middle --localization truth
```

Large 使用 server 参数 `--rules lf_26 --field hsl_l_26`，两队使用 `--field large`。客户端可用 `--localization measured` 选择官方 V27 里程计与视觉定位。队内通信使用上游的 `comm.mujoco_local_only` 模式。裁判状态由 server 的 `GS` 转成上游 `GameControlData`，由上游行为树和运动门控解释。

## RGB-D

给 server 加 `--rgbd`。无显示器时使用 `MUJOCO_GL=egl` 和 `--no-render`。Z01 模型的 `camera_mount`、分辨率和内参来自 server 的 `src/rcsssmj/resources/robots/Z01/robot.xml`。客户端可以通过 `--camera-model` 指定 server 使用的模型文件。

仿真 ONNX 和实机 TensorRT 模型都存放在 `src/vision/model/`，通过 Git LFS 获取权重。使用 PCL 和 ONNX Runtime C++ 开发库构建客户端。

```bash
git lfs pull
cmake -S simulation -B simulation/build-rgbd -DZ01_RGBD_VISION=ON
cmake --build simulation/build-rgbd -j4
```

每队改用 `./simulation/build-rgbd/run_player` 并追加 `--rgbd`，每台机器人加载两个视觉 ONNX。`sim_data_det_0126_z01.onnx` 检测球、门柱和 L／T／X 型交点等目标，`sim_data_seg_0126.onnx` 分割场线。可通过 `--detection-model` 和 `--segmentation-model` 指定其他兼容 ONNX。彩色图、深度和 `/robot/head_to_base` 按采集时间输入上游 `soccer_vision`。普通构建可用 `--rgbd --no-com --test-cmd 0,0,0 --duration 2` 检查帧传输。

## 检查

```bash
simulation/.local/venv/bin/python simulation/adapter/sim/test/model_contract.py
python3 simulation/adapter/sim/test/match_smoke.py --field middle --localization truth
```
