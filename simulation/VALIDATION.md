# 验证记录（2026-12-04）

结论：已接入现有 server 的模型、感知、裁判和电机协议；不能据此认定 Z01 已能稳定完成整场比赛。按使用者明确选择，保留官方 PD 参数，暂时记录 5 ms 物理步长的兼容性问题。

## 可复现环境

- server 基线：`d7b6808fee00422fd652f91feeac944e2b86c854`。
- Brain 基线：`285250737a62effb5ac2c052a93d60bf96ba97ca`。
- 官方运行资产：`zl_robot` v1.2.26 AMD64，校验和见 `config/runtime_manifest.json`。
- MuJoCo `mujoco-core[rendering]==4.0.1`（按当前 server requirements）；ONNX Runtime 1.23.2，CPU、每会话单线程。
- server 使用原有 sequential / sync 模式；所有联调均为 headless。

## 已执行检查

- 从空的 `build_verify` 目录重新构建成功，4 项 CTest 全部通过。
- CTest：S 表达式／比赛数据解析、半场队伍坐标变换、100 Hz 逻辑时钟、Z01 桥接、静态场地地图。
- 桥接回归：首次开局摆放之前不锁定里程计原点；测量模式收到 NaN／巨大位置真值时仍正常生成独立里程计且不发布真值；同帧先发布 odom 再发布真值校准；walk / kick / recovery 输出通过协议解析；walk 的 29 个 PD 增益与官方配置相等。
- 模型契约：独立编译和挂接后的自由度、87 执行器、4 组闭链约束、29 对位置／速度传感器、并联踝映射。50 组随机躯干姿态／头部角下，相机 FK 与 MuJoCo 一致。
- 场地契约：middle、large 各 34 个 L/T/X/P 标志点，与 server 实际构造逐点对照一致，包括角球弧 T 点。避免旧定位地图追加残留。
- 策略对照：每个策略 220 帧，覆盖历史初始化、重置、指令变化、失球及 25 Hz 球观测复用；C++ 与发行包原 Python adapter 的输入最大误差约 `1.2e-7`，解码最大误差约 `1.17e-7`，结束判断一致。

walk / kick 网络包含随机采样节点，因此测试为两个实现提供同一原始 action 样本，核对解码与后续历史；同时单独执行 C++ ONNX 推理验证维度与有限性。**不声称不同会话的随机网络输出逐位一致。**

## 3v3 裁判流程

使用原 server `--time 535`，保留首半场剩余 65 秒（READY／SET 也计入比赛时间）。六个独立 Brain 客户端经历 INITIAL、READY、SET、PLAYING、FINISHED；测量模式另检查 v27 曾进入 READY、各机器人曾完成视觉校准。逐场结果记录在下表，日志为本机忽略目录。

| 场地 | 定位 | 六台客户端五状态 | 里程计／视觉初始化 | 日志目录 |
|---|---|---|---|---|
| middle | truth | 通过，6/6 | 通过，6/6 | `20261204_135818` |
| middle | measured | 通过，6/6 | 通过，6/6 | `20261204_135639` |
| large | truth | 通过，6/6 | 通过，6/6 | `20261204_135740` |
| large | measured | 通过，6/6 | 通过，6/6 | `20261204_135520` |

改用一个原生 server 命令和两个 `run_player --team-mode` 命令后，middle / truth 和 large / measured 复测均通过。两次复测日志分别为 `match-smoke-ilus1xav` 和 `match-smoke-j0vgfsme`。等待连接时中断队伍命令，三个球员进程均被回收。

这验证的是一次缩短首半场的接口运行。定位标志置位不等于测量精度达标；未用真值修正测量模式。没有宣称跑完两半场／加时／点球大战，也没有宣称稳定追球、踢球或起身通过。队内通信在运行日志中可观察到队友与消息延迟。

## GameController v20 联调

server 使用 2.5 ms 物理子步、20 ms 控制周期。迁移后，middle / truth 和 large / measured 的六台客户端分别通过缩短半场测试。对应日志为 `match-smoke-pkhh80qd` 和 `match-smoke-oxyi4odl`。

ROS 2 Humble 版 Brain 在本机回环测试中接收 158 字节 v20 数据报，发布相同的裁判字段，并回传 32 字节 v4 状态。覆盖了 StopPlay、对方定位球恢复、处罚、普通开球的 Ball Free、负计时和拒收旧版本／超长包。实机网络和机器人动作需要现场验证。

## 保留的运控兼容性问题

相同机器人、官方 walk adapter、同一组官方 PD、50 Hz 推理，独立 MuJoCo 零速诊断持续 5 秒：

| 物理步长 | 1 秒后最大受控关节速度 | 最后 torso 高度 |
|---|---:|---:|
| 官方足球仿真的 2.5 ms | 约 0.038 rad/s | 约 0.837 m |
| 当前 server 的 5 ms | 约 19.22 rad/s | 约 0.772 m |

这是单次诊断结果，随机策略采样会带来小幅差异。5 ms 时出现持续手臂振荡；实际 server 零速联调还出现明显位置漂移，比赛中可能偏离站位或反复恢复。已将环境从原本继承的 MuJoCo 3.5 对齐为 4.0.1，但步长兼容性问题仍在。

复现对照（仅诊断进程调整自己的步长，不修改 server）：

```bash
.local/venv/bin/python src/sim_adapter/sim/test/physics_probe.py \
  --runtime ../Z01/local/zl_robot --timestep .0025
.local/venv/bin/python src/sim_adapter/sim/test/physics_probe.py \
  --runtime ../Z01/local/zl_robot --timestep .005
```

本次未调整官方增益、策略权重或全局物理参数来消除振荡。起身的串联／并联踝转换已接入并通过输出检查，但物理起身成功率和踢球效果仍待解决上述兼容性后验收。

## 仿真和实机共用链路（2026-12-05）

- 仿真原生客户端 5 项 CTest 通过。三个官方策略分别生成 29 个电机目标，v27 官方估计器进入 `OK`。
- middle / truth 和 large / measured 分别完成一次缩短首半场的 3v3 接口测试，六名球员全部经过五个主状态。large / measured 的六名球员均完成视觉定位，日志确认球门目标以 11 m 门线计算。结果目录分别为 `match-smoke-82f53682` 和 `match-smoke-m_i4aa6v`。
- 环回抓包确认队号 29 的三名客户端均以 UDP 10029 为源端口和目的端口。ROS 2 Humble 的 Brain 和消息包构建通过，v20 裁判接收及 v4 回传通过回环验证。
