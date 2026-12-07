# 仿真适配来源

- Brain、裁判解释、队内 UDP、定位、球门目标和视觉处理来自本仓库上游。原生客户端为这些源码提供进程内的 ROS 兼容 API。
- server TCP 适配、仿真时钟和本地运控连接来自原 fork，移入本目录。机器人模型由 `dancer-rcssservermj` 提供。
- BehaviorTree.CPP 4.7.2（MIT）使用提交 `1296e8dc0aa8c1389ac1dd3f8b726aca0a6bf5e2`。离线构建可把源码放入 `simulation/.local/deps/behaviortree_cpp`。
- 官方 `zl_robot` v1.2.26 AMD64 提供策略运行时、模型、关节命令和 V27 里程计。`simulation/runtime/` 保存 Git LFS 管理的完整发行归档及官方签名和校验文件。导入按 `config/runtime_manifest.json` 校验归档和所需文件，解压运行时，并将仿真所需文件及原许可写入 `simulation/.local/motion/`。发行包适用归档内的专有 EULA。
- RGB-D 使用 `dancer-robocupdemo-release` 提交 `e4a354535388ecc14fee671462e9b69ac314763b` 的 `sim_data_det_0126.onnx` 与 `sim_data_seg_0126.onnx`。权重的 ONNX 元数据标注 AGPL-3.0。源文件的校验值见 `import_vision_models.py`。运行 `python3 simulation/setup.py --vision-from ../dancer-robocupdemo-release` 可重新生成 `src/vision/model/` 中的两份 Git LFS 资产。导入会将检测输出类别重排为 Z01 的顺序，沿用原检测权重，场线分割模型原样复制。
