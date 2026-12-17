# 使用 rcssservermj 运行 Z01 仿真比赛

[English](README.md) · [仓库首页](../README_CN.md)

> [!IMPORTANT]
> **建议使用配备 NVIDIA（英伟达）显卡的电脑，以 TensorRT GPU 模式运行比赛。** 纯 CPU 运行视觉网络时，比赛画面容易出现明显卡顿，尤其是同机运行两支球队时。启动每支球队时都请加上 `--gpu`。

以下命令均在客户端仓库根目录执行。首次使用请按[安装说明](../README_CN.md#首次安装和编译)准备服务器和依赖。

## 准备 TensorRT 引擎

安装 NVIDIA 驱动、CUDA 12 SDK 和包含 `trtexec` 的 TensorRT 10 SDK。如果安装位置与[准备脚本](scripts/prepare_sim_gpu.sh)中的默认路径不同，请将 `CUDA_ROOT` 和 `TRT_ROOT` 分别设置为对应的 SDK 目录。

运行 `setup_sim.sh` 后，执行以下命令编译 GPU 版球员程序并生成引擎。已按首页说明完成这一步的用户可直接启动比赛。

```bash
bash simulation/scripts/prepare_sim_gpu.sh
```

更换 GPU、模型或运行库后，重新执行准备命令。生成的引擎和构建日志位于 `build/rcss-gpu/engines/`。

## 启动比赛

打开两个终端。在第一个终端启动服务器和 MuJoCo 窗口。

```bash
bash simulation/scripts/start_sim_server.sh
```

在第二个终端使用 `--gpu` 启动两队，默认比赛为 **Large 3v3**。只有球队启动命令需要加 `--gpu`。

```bash
bash simulation/scripts/start_sim_game.sh --gpu
```

等两队都显示 `Placement complete`，根据终端提示确认左右侧。点击 MuJoCo 窗口，按 **K** 让左队开球，按 **J** 让右队开球。退出时先在球队终端按 Ctrl+C，再停止服务器。

### 选择场地和人数

服务器和各队的启动命令应使用相同的场地和人数参数。

| 比赛 | 参数 |
| --- | --- |
| Large 3v3 | `--field large --players 3` |
| Large 5v5 | `--field large --players 5` |
| Middle 3v3 | `--field middle --players 3` |
| Middle 5v5 | `--field middle --players 5` |

### 分别启动两队

服务器启动后，为两队各打开一个终端。第一条命令启动 Blue（29 号队），第二条启动 Red（30 号队）。

```bash
bash simulation/scripts/start_sim_game.sh --gpu --only-team a
bash simulation/scripts/start_sim_game.sh --gpu --only-team b
```

单独启动一队时，可在同一条命令中设置队名、队号和球员角色。两队应使用不同的队号。

```bash
bash simulation/scripts/start_sim_game.sh --gpu --only-team a --team Falcons --team-id 31 --role 1=striker --role 3=goal_keeper
```

### 无窗口运行

在支持 EGL 的电脑上，分别在两个终端启动服务器和球队。

```bash
bash simulation/scripts/start_sim_server.sh --no-render
bash simulation/scripts/start_sim_game.sh --gpu
```

双方摆放完成后，在第三个终端执行开球命令。将 `left` 换成 `right` 可让右队开球。

```bash
bash simulation/scripts/start_sim_server.sh --kickoff left
```

## 运行单个球员

启动服务器后，在另一个终端加载环境，指定球衣号和角色。

```bash
source simulation/scripts/sim_env.sh
build/rcss-gpu/z01_player --number 2 --role striker
```

若要启动一支球队并在终端查看球员输出，执行 `python3 simulation/start_team.py --gpu`。

## 仅使用 CPU

没有 NVIDIA 显卡时，可跳过 CUDA 和 TensorRT 安装。运行 `setup_sim.sh` 后，用 `bash simulation/scripts/build_sim.sh` 编译 CPU 版球员程序。服务器启动命令不变。启动球队时省略 `--gpu`，单独运行球员时使用 `build/rcss/z01_player`。

## 连接和球员参数

| 参数 | 用法 |
| --- | --- |
| `--host HOST` | 设置服务器地址，默认为 `127.0.0.1`。 |
| `--aport PORT` / `--port PORT` | 前者用于服务器，后者用于球员。两端默认端口均为 60000。 |
| `--mport PORT` | 为服务器和开球命令设置相同的监视器端口，默认为 60001。 |
| `--home-side left` / `--home-side right` | 两队都填写连接时主队所在的一侧。先注册的队伍为主队。 |
| `--timeout SECONDS` | 设置 TCP 等待时间。3v3 默认 10 秒，5v5 默认 60 秒。 |
| `--cycles N` | 球员运行 N 个控制周期后退出，省略时持续运行。 |
| `--runtime DIR` | 覆盖 `ZL_RUNTIME`，指定包含 `manifest.json`、`config/` 和 `install/` 的运控目录。 |

在服务器或球队启动命令后加 `--help` 可查看全部参数。

## 安装与排障

### 服务器路径

默认使用 `../rcssservermj` 下的 `RCAP_Changsha` 分支。更改目录时，在每个终端将 `RCSSSERVERMJ_REPO` 设为绝对路径。用 `RCSSSERVERMJ_PYTHON` 指定服务器的 Python 解释器。

### 依赖安装

执行 `bash simulation/scripts/check_sim_env.sh` 检查环境。已安装系统依赖时可用 `bash simulation/scripts/setup_sim.sh --skip-apt`。安装目录默认为 `~/.local/share/zl-rcss-sim`。如需更改，安装前和之后各终端都应设置相同的 `ZL_SIM_HOME`。

### 重新编译

更新源码后，GPU 版执行 `bash simulation/scripts/prepare_sim_gpu.sh`，CPU 版执行 `bash simulation/scripts/build_sim.sh`。内存不足时可先执行 `export JOBS=2`。

### 日志位置

球队启动时会打印球员日志目录。Blue 队 2 号球员的日志为 `build/rcss-game.*/Blue_2.log`，服务器日志为 `build/rcss-server/console.log`，视觉日志位于 `~/vision_logs/`。

### 模型下载

若安装时未能下载 ONNX 模型，请确认 Git LFS 访问权限，再执行以下命令拉取并校验文件。

```bash
git lfs pull --include="simulation/model/*.onnx" --exclude=""
sha256sum --check simulation/model/SHA256SUMS
```
