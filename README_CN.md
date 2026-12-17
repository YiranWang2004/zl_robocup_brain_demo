# Z01 RoboCup Brain Demo

按参考ZIP的 `src/brain + src/vision + src/interface` 工作区布局整理，使用当前足球源码。没有 `referee_ui/`、`robocup_demo/`、`src/game_controller/`、`src/detection_converter/`。

```text
zl_robocup_brain_demo/
├── build.sh / build_no_cuda.sh
├── src/
│   ├── brain/       # 决策、裁判UDP接收、球类型转换
│   ├── vision/      # 相机图像处理、球与场线检测
│   └── interface/   # 足球消息接口
├── third_party/     # 冻结本体接口、ONNX Runtime资源
├── scripts/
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

## 验证

`python3 scripts/verify_delivery.py`检查文件指纹、目录和启动入口。验证范围及精简说明见 `交付整理说明.md`。本次已使用本机已有依赖编译Brain及裁判接收节点；协议单元测试和本机回环UDP/ROS测试通过。尚未进行NX TensorRT全工程构建及实机验收。

## 编译和运行仿真

> [!IMPORTANT]
> **建议使用配备 NVIDIA（英伟达）显卡的电脑，以 TensorRT GPU 模式运行比赛。** 纯 CPU 运行视觉网络时，比赛画面容易出现明显卡顿，尤其是同机运行两支球队时。启动每支球队时都请加上 `--gpu`。

### 首次安装和编译

在支持 OpenGL 的 **Ubuntu 24.04 x86_64** 电脑上安装 NVIDIA 驱动、CUDA 12 SDK 和包含 `trtexec` 的 TensorRT 10 SDK。

在客户端仓库根目录执行以下命令。如果 `../rcssservermj` 已有 `RCAP_Changsha` 分支的服务器源码，可跳过克隆步骤。若使用其他目录，请在每个终端将 `RCSSSERVERMJ_REPO` 设为服务器仓库的绝对路径。

```bash
read -r -p "rcssservermj repository URL: " RCSSSERVERMJ_URL
git clone --branch RCAP_Changsha --single-branch "$RCSSSERVERMJ_URL" ../rcssservermj
```

以普通用户身份安装依赖、编译 GPU 版球员程序并生成 TensorRT 引擎。安装脚本会在安装系统软件包时调用 `sudo`，并从 Ubuntu 软件源、GitHub、Git LFS 和 PyPI 下载依赖和模型。

```bash
bash simulation/scripts/setup_sim.sh
bash simulation/scripts/prepare_sim_gpu.sh
```

### 启动比赛

在本仓库根目录打开两个终端。先启动服务器和 MuJoCo 窗口。

```bash
bash simulation/scripts/start_sim_server.sh
```

在第二个终端用 `--gpu` 启动两队。默认场地为 Large，每队 3 人。

```bash
bash simulation/scripts/start_sim_game.sh --gpu
```

等双方显示 `Placement complete`，点击 MuJoCo 窗口，按 **K** 让左队开球，或按 **J** 让右队开球。退出时先在球队终端按 Ctrl+C，再停止服务器。

- 切换到 Middle 5v5 时，两条启动命令都加 `--field middle --players 5`。
- 若只使用 CPU，运行 `setup_sim.sh` 后改用 `bash simulation/scripts/build_sim.sh` 编译，启动球队时省略 `--gpu`。服务器启动命令不变。

分队启动、无窗口开球、球员参数和排障步骤详见[仿真指南](simulation/README_CN.md)。[English](README.md)
