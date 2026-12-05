# NX 代码部署

在笔记本的 `zl_robocup_brain_demo` 根目录执行。NX需已有ROS 2 Humble、TensorRT及编译依赖；本机需要 `python3`、`sshpass`、`rsync`、`flock`。部署前停止目标机器人的足球流程。

## 单台

将示例IP替换为目标NX地址：

```bash
# 检查环境和同步差异，不改动NX
bash scripts/deploy_new_nx.sh --target 192.168.0.124 --dry-run

# 同步并编译；提示输入NX登录/sudo密码
bash scripts/deploy_new_nx.sh --targets 192.168.0.124 --jobs 1 --ask-pass
```

`--target` 单机入口默认只同步；需要编译时加 `--build`。`--targets` 多机入口即使只选一台，也默认同步并编译。

## 多台

```bash
bash scripts/deploy_new_nx.sh \
  --targets 192.168.0.124,192.168.0.126 --jobs 2 --ask-pass
```

使用独立Fleet的名单按机号部署，替换名单为自己的实际绝对路径：

```bash
bash scripts/deploy_new_nx.sh \
  --robots-file /home/team/zl_fleet/robots.json \
  --targets 57,44 --jobs 2 --ask-pass
```

交互选择用 `--multi --robots-file /实际路径/robots.json`。只看部署计划加 `--plan`，不连接机器人。没有名单时可直接使用NX IP；源码包不携带现场机器人名单。

## 比赛离线网络

默认允许无公网、无DNS、无默认网关，无需额外参数。公网域名解析失败仅输出离线提示，不导致 `--check-deps` 失败，也不影响源码同步和本地编译。`--fix` 保留兼容，但不再修改DNS、路由或时钟。

SSH断开、缺少ROS/编译依赖、磁盘等其他检查仍按原规则处理。`--install-ros` / `--install-deps` 是显式在线安装操作，需要配置的软件源可达；完全离线时先用离线环境包补齐依赖，不要用 `--fix` 修复比赛网络。

## 同步与验收

- 远端位置：`~/robotcup_combine`（`zl`用户即 `/home/zl/robotcup_combine`），保持Fleet默认路径。
- 上传：`src/`、`scripts/`、`third_party/`、根目录 `build.sh`、`build_no_cuda.sh`、`robots.env`。
- 排除构建产物、运行日志、缓存、机器人名单及现场备份；不上传独立Fleet和裁判机网页。
- 在远端工程根目录调用 `build.sh`，使用TensorRT路线。保留SHA256源码指纹、按包增量构建、编译退出码和安装产物校验，不以笔记本与NX的日期差判失败。
- 裁判接收程序按新布局检查 `install/brain/lib/brain/game_controller_node`。接口改动会重建依赖包。
- 多机结果保存在本机 `logs/deploy_fleet/`。脚本不启动足球、不重启主控；新程序在下次足球流程启动时加载。

`--full` 会清理同步并完整重建；`--clean` 会删除三个子目录中远端独有且未被排除的文件，使用前查看 `--dry-run` 差异。只同步不编译时，若已安装程序对应的源码指纹变化，验收仍会失败，需补编。

## 旧工程自动迁移（仅首次）

若目标存在 `~/robotcup_combine/robocup_demo/src`，部署脚本自动处理，无需手工删除：

1. 先确认足球节点已停止；有Brain/视觉/裁判接收/位姿上报节点运行时中止，不停止主控、不移动目录。
2. 完成系统与依赖检查，再将旧工程整体移入 `~/robotcup_combine_before_flat.随机后缀/robotcup_combine`，备份位置打印在部署日志中。
3. 在原 `~/robotcup_combine` 路径同步新代码，完整重建冻结接口和足球包，并验收。

`--dry-run` 和 `--check-deps` 不执行迁移；旧布局迁移必须编译，多机入口默认满足。新布局再次部署沿用增量构建。

旧配置、日志及build/install保留在备份中，不自动混入新工程；新工程使用本地源码配置。后续编译失败时也保留旧工程备份，不自动回切或启动足球。需要回滚时先停止足球并移走失败的新目录，再把日志给出的旧工程备份放回原路径，不能直接从备份目录运行原symlink-install程序。

本次只完成本地模拟验证，尚未执行实机迁移。
