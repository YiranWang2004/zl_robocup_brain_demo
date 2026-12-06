# 仿真适配来源

- Brain、裁判解释、队内 UDP、定位、球门目标和视觉处理来自本仓库上游。原生客户端为这些源码提供进程内的 ROS 兼容 API。
- server TCP 适配、仿真时钟和本地运控连接来自原 fork，移入本目录。机器人模型由 `dancer-rcssservermj` 提供。
- BehaviorTree.CPP 4.7.2（MIT）使用提交 `1296e8dc0aa8c1389ac1dd3f8b726aca0a6bf5e2`。离线构建可把源码放入 `simulation/.local/deps/behaviortree_cpp`。
- 官方 `zl_robot` v1.2.26 AMD64 提供策略运行时、模型、关节命令和 V27 里程计。导入过程校验 `config/runtime_manifest.json` 中的文件摘要。发行包遵循随包专有 EULA，运行资产和原许可保存在本机 `simulation/.local`。
