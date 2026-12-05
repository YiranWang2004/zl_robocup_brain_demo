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
