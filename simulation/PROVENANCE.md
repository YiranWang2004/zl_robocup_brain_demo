# 仿真适配来源

- 本仓库 Brain：基线 `285250737a62effb5ac2c052a93d60bf96ba97ca`。两端共用行为树、定位器、ZlIo、BallFwd、KickTargets、v20 裁判解释和队内 UDP 通信。
- 本机 `dancer-robocupdemo-release`：参考最小 ROS 值类型和进程内消息层、S 表达式和仿真时钟，以及新版裁判盒的仿真 / 实机解码。
- BehaviorTree.CPP 4.7.2（MIT）：CMake 下载并校验提交 `1296e8dc0aa8c1389ac1dd3f8b726aca0a6bf5e2` 的源码；离线构建可使用 `.local/deps/behaviortree_cpp/`。
- 机器人几何：官方 `Zvalley-Robotics/zl_robocup_sim`，基线 `58c357f130235c9875c912359b1093d5ee16a0bc`，Apache-2.0。转换后的 XML、mesh、原许可位于 server 的 `resources/robots/Z01/`，该目录另有说明。
- 运控：调用本机官方 `zl_robot` v1.2.26 AMD64 的 `PolicyRuntime`、ONNX 后端、走路／踢球／起身 adapter、JointCommandBuilder 和 v27 VelocityEstimator。仿真有独立驱动消息转换和执行器编码，踝关节转换使用官方 `robot_common`。

**`zl_robot` 发行包不是开源软件，遵循其随包专有 EULA。** 本次为本机整合：模型、配置、转换库和原 LICENSE 由 `setup_sim.sh` 从已有发行目录导入 `.local/motion`，被 `.gitignore` 排除。`runtime_manifest.json` 记录原文件路径与 SHA-256，版本不一致会拒绝导入。该做法不改变原资产许可，也不表示获得再发布许可。未发布或上传这些运行资产。

`src/sim_adapter`、`simulation/CMakeLists.txt` 与 `scripts/{setup_sim,build_sim}` 是本次适配代码，不是官方仓库原有的完整 rcssservermj 客户端。ROS 兼容层只为本进程中的 Brain 提供必要 API，不提供 DDS、ROS 图像推理节点或完整 ROS 2 系统。
