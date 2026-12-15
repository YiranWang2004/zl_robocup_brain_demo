# Z01 RoboCup Brain Demo

## 首次运行仿真（Ubuntu 24.04 x86_64）

准备好 Git 和两个仓库的读取权限。首次安装需要联网访问 Ubuntu 软件源、GitHub、Git LFS 和 PyPI。用普通用户执行，脚本只在安装系统包时调用 sudo。已有两个仓库时可直接从客户端目录运行安装和编译命令。

```bash
git clone -b RCAP_Changsha https://github.com/ZJUDancer/dancer-rcssservermj.git
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/YiranWang2004/zl_robocup_brain_demo.git
cd zl_robocup_brain_demo
bash scripts/setup_sim.sh
bash scripts/build_sim.sh
```

安装脚本只拉取仿真使用的两个 ONNX 模型，安装开发库和 BehaviorTree.CPP，校验并解压 Z01 原厂运控包，创建独立的客户端和服务端 Python 环境。CPU 视觉推理无需 CUDA、TensorRT 或 ROS 2。更新源码后通常只需重新运行编译脚本。依赖版本或模型变更时先重跑安装。

编译后可运行 `bash scripts/check_sim_env.sh --live`。它用临时端口启动无窗口 Large 3v3，检查六名球员能否在 150 个控制周期内完成摆放、进入 Ready 并更新里程计，结束后自动停止。只检查依赖时去掉 `--live`。

## 启动仿真比赛

在客户端根目录打开两个终端。默认使用 Large 3v3、Z01、RGB-D 和测量定位。

**终端 1 · 服务端和 MuJoCo 窗口**

```bash
bash scripts/start_sim_server.sh
```

**终端 2 · 同时启动两队**

```bash
bash scripts/start_sim_game.sh
```

等双方显示 **摆放完成**，在 MuJoCo 窗口按 **K** 让左队开球，或按 **J** 让右队开球。结束时先在球队终端按 Ctrl+C，再停止服务器。切换 Middle 5v5 时两条命令都加 `--field middle --players 5`。

### 功能边界

- 本流程面向 PC 仿真。实机部署见下文。支持 Large、Middle 的 3v3 和 5v5。联通检查只覆盖 Large 3v3 开场，不评估整场表现、定位精度或实时速度。
- **Middle 仍使用 Brain 的 `adult_size` 地图**。26 个同名地面地标与服务端标称位置的平均距离约 9.7 cm，最大约 22.6 cm，可能影响定位。这些数值描述地图几何差异，不能直接当作机器人定位误差。Large 的 `rcap_large` 地面地标与服务端标称位置一致。
- CPU 模式仍需 OpenGL 渲染 RGB-D。有窗口运行需要图形桌面，无窗口联测需要可用的 EGL。CPU 推理可能慢于实时。GPU 加速需另装 NVIDIA 驱动、CUDA 12 和 TensorRT 10，再运行 `bash scripts/prepare_sim_gpu.sh`，球队命令加 `--gpu`。

分队启动、无窗口开球、安装路径、外部依赖和故障排查见[仿真说明](simulation/README.md)。

## 实机工作区

按参考ZIP的 `src/brain + src/vision + src/interface` 工作区布局整理，使用当前足球源码。没有 `referee_ui/`、`robocup_demo/`、`src/game_controller/`、`src/detection_converter/`。

```text
zl_robocup_brain_demo/
├── build.sh / build_no_cuda.sh
├── src/
│   ├── brain/       # 决策、裁判UDP接收、球类型转换
│   ├── vision/      # 相机图像处理、球与场线检测
│   └── interface/   # 足球消息接口
├── third_party/     # 冻结本体接口、ONNX Runtime资源
├── simulation/      # Z01 仿真构建、客户端和联测
├── scripts/
│   ├── start_sim_server.sh
│   ├── start_sim_game.sh
│   ├── joint_test/nx_ctl.sh
│   ├── board_configs/
│   ├── pose_reporter.py
│   └── start_pose_reporter.sh
└── robots.env
```

## 编译和启动

NX需先有ROS 2 Humble、JetPack/CUDA/TensorRT、相机驱动及原工程依赖；3588保持原固件和本体服务。

```bash
cd /home/zl/robotcup_combine
bash build.sh
bash scripts/joint_test/nx_ctl.sh help
bash scripts/joint_test/nx_ctl.sh start
bash scripts/joint_test/nx_ctl.sh status
bash scripts/joint_test/nx_ctl.sh stop
```

本机目录名为 `zl_robocup_brain_demo`，NX部署位置保持 `/home/zl/robotcup_combine`，以匹配Fleet默认配置。其他路径手动运行时设置 `COMBINE_ROOT`。

启动、停止、相机、视觉、Brain、裁判接收、位姿上报、看图/存图、身份/模式设置和接管流程保留；本次只调整目录和ROS包启动入口。裁判接收现在使用：

```bash
ros2 launch brain game_controller.launch.py
```

`nx_ctl.sh`已使用新入口。接收端自动兼容旧HL v12和长沙测试包的HSL v20；状态回传对应使用v2或v4。配置及验收步骤见 [裁判机兼容说明](scripts/game_controller_compatibility.md)。

## 独立工具

- 本版须配套使用相邻的独立 `zl_fleet_brain_demo/` 控制台。旧Fleet内置启动器及探针依赖旧目录，不能直接用于本布局。旧Fleet和原工程没有修改。
- 调试裁判机继续使用原独立 `referee_ui` 包，无需修改。NX位姿上报器已移到 `scripts/pose_reporter.py`，由nx_ctl启动。
- 当前独立控制台默认访问NX的 `/home/zl/robotcup_combine`，部署时应匹配。

不要将新包与旧工程混合覆盖。停止足球流程后，部署脚本会自动备份移走旧布局，在最终路径重新构建；`--symlink-install`产物不能作为可随意移动的二进制包。本工程已提供适配根目录布局的 `scripts/deploy_new_nx.sh`，单机、多机及首次迁移步骤见 [NX部署说明](scripts/deploy_new_nx.md)。

## 实机交付验证

`python3 scripts/verify_delivery.py` 按原交付清单检查文件指纹、目录和启动入口。清单包含未随 Git 分发的 `src/brain/config/config_local.yaml`，全新克隆时这项检查会失败。仿真请使用上文的 `check_sim_env.sh`。验证范围及精简说明见 `交付整理说明.md`。本次已使用本机已有依赖编译Brain及裁判接收节点；协议单元测试和本机回环UDP/ROS测试通过。尚未进行NX TensorRT全工程构建及实机验收。
