# 长沙测试版 GameController 接入

本版在机器人 NX 侧接收裁判报文，工程内不包含裁判机界面，也不新增 `referee_ui/` 目录。原独立调试裁判机仍可使用。

## 对应版本

用户提供目录 `GameController-Changsha-2026-Test-v1.0` 内实际文件名及README为 `GameController-Macao-2026-Test-v1.0`，基于 GameController v7.0.0。

- 测试包程序SHA256：`067ceab3a998792be54938c9ed3bb37eda7a08bfa8525215d732524f81fae388`。
- 协议源码：[v7.0.0 RoboCupGameControlData.h](https://github.com/RoboCup-HumanoidSoccerLeague/GameController/blob/f15ab3f0884812f615d14bb27ebeb00b371730e6/game_controller_msgs/headers/RoboCupGameControlData.h)。
- 同版本 `control_message.rs`、`status_message.rs`、`actions/start_set_play.rs` 用于核对序列化和状态含义。
- 对本地二进制反汇编核对：下行序列化分配158字节、写入版本20；状态接收要求版本4。不是仅根据文件夹名称猜测协议。

| 链路 | 原独立调试裁判机 | 指定测试包 |
|---|---|---|
| 下行 UDP 3838 | RGme，HL v12，688字节 | RGme，HSL v20，158字节 |
| 上行 UDP 3939 | RGrt v2，8字节存活消息 | RGrt v4，32字节状态 |
| NX内部话题 | `/soccer/game_controller` | 同一话题，保留原始版本、主状态及v20扩展字段 |

接收节点自动识别两种版本。Brain只在本队和球员配置核验通过后更新回传地址/版本；v4发送给有效裁判报文的源IP，每秒1次。不要在同一场地同时运行两个裁判机。

## 编译与使用

ROS消息新增了源IP、stopped、game_phase、set_play、有符号计时、门将颜色和消息预算字段。**必须同时重新编译接口包和Brain，不能只替换旧二进制或只更新接收节点。**

在NX完整部署本工程后：

```bash
cd /home/zl/robotcup_combine
bash build.sh
```

在Fleet核对队号、球员号、角色和上场人数，与裁判机一致，然后按原流程启动足球。该协议支持3v3/5v5；Brain现有球员槽位上限为11，超出则拒收。

单独排查接收节点时（先停止已运行的同名节点，避免占用3838）：

```bash
cd /home/zl/robotcup_combine
source /opt/ros/humble/setup.bash
source third_party/zl_interfaces/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=100
ros2 launch brain game_controller.launch.py
```

可选白名单，IP替换为裁判电脑的实际IP：

```bash
ros2 launch brain game_controller.launch.py \
  enable_ip_white_list:=true game_control_ip:=192.168.1.10
```

核验：

```bash
ros2 topic echo /soccer/game_controller --once
```

应看到 `version: 20`，队号/状态与裁判界面一致，`source_ip` 是裁判电脑IP。在裁判电脑抓取机器人回传：

```bash
sudo tcpdump -ni any 'udp dst port 3939'
```

GC切换到Playing后可能按配置延迟约10秒才向机器人发布Playing，应以机器人收到的报文为准。不要改接监视器RGTD报文绕过延迟；接收节点会拒绝RGTD。

原JSON位姿上报（UDP3940）仅供独立调试裁判机使用，**不是**官方v4回传。使用指定测试包时可以通过 `NX_POSE_REPORTER=0` 关闭它；不关闭也不会替代v4状态回传。手动启动示例：

```bash
NX_POSE_REPORTER=0 bash scripts/joint_test/nx_ctl.sh start
```

## 状态处理

| v20状态 | Brain处理 |
|---|---|
| INITIAL / READY / SET / PLAYING / FINISHED，无特殊赛况 | 使用原有初始化、入场、站定、比赛、结束逻辑 |
| stopped=1 | 停止Brain自主移动、踢球和自动起身请求，优先于其他状态 |
| Timeout | 按暂停处理 |
| 直/间接任意球、角球、球门球、界外球的READY/SET | 转换到现有任意球就位/站定分支 |
| 本方任意球PLAYING且stopped=0 | 允许现有比赛策略执行；直接任意球/球门球保留直接射门标记 |
| 对方任意球PLAYING且setPlay未清除 | 保持避让并禁止踢球，直至GC清除setPlay；采用保守策略，不凭未经验证的球移动提前放行 |
| 加时 | 使用普通比赛策略 |
| 罚球点球、点球决胜、未知状态 | 保持停止；专项策略仍未实现 |
| 红牌、替补、其他判罚 | 按罚下门控禁止动作；非上场槽位不计为可用球员 |

v20有符号剩余时间保留在 `signed_secs_remaining` 和 `signed_secondary_time`；旧无符号时间字段对负数显示0。Brain使用完整有符号剩余时间。

v4位姿使用Brain场地坐标，米转换为毫米，航向保持弧度。倒地/恢复中标记fallen；球只使用本机视觉观测的odom缓存，变换到当前机器人坐标，不将队友球当本机观测。未见球时ballAge=-1。UDP发送线程读取加锁状态快照，Brain节拍停止超过2秒则不再发送旧快照。

## 验证及边界

本机无ROS也可运行协议单元测试（需要g++）：

```bash
python3 scripts/test_game_controller.py
```

加载已编译的ROS环境后，可进行仅回环地址、隔离ROS域187的接收集成测试：

```bash
python3 scripts/test_game_controller.py \
  --receiver install/brain/lib/brain/game_controller_node
```

测试包括v12/v20解码、所有主状态、STOP/任意球转换、红牌/替补、负计时、消息预算、错误长度/版本/报文头、超长UDP报文、白名单和v4编码。

Brain实际回传也可单独测试（仅回环、隔离ROS域188、INITIAL状态；本机UDP3939须空闲）：

```bash
python3 scripts/test_game_controller_return.py \
  --brain install/brain/lib/brain/brain_node
```

本次完成了本机Brain/裁判接收节点编译、UDP→ROS集成测试，以及运行中Brain的v4/v2实际回传测试，尚未完成指定GUI逐按钮联调、NX部署和机器人实地验收。

通信协议兼容不等于所有赛事策略已经合规：点球专项、间接任意球两次触球、半场重新定位操作、队内通信端口/预算管理需单独验收。本次不改原有队友通信协议，message_budget仅接收展示，不代表已实现预算控制。比赛最终要求以赛事官方为准。
