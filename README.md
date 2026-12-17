# Z01 RoboCup Brain Demo

[中文](README_CN.md) · [Simulation](#build-and-run-the-simulation)

Use this workspace to build and run the Z01 soccer stack on the robot or in a PC simulation.

```text
zl_robocup_brain_demo/
├── build.sh / build_no_cuda.sh
├── src/
│   ├── brain/       # Decision making, GameController UDP receiver and ball message conversion
│   ├── vision/      # Camera processing, ball detection and field line detection
│   └── interface/   # Soccer message definitions
├── third_party/     # Pinned robot interfaces and ONNX Runtime resources
├── scripts/
│   ├── joint_test/nx_ctl.sh
│   ├── board_configs/
│   ├── pose_reporter.py
│   └── start_pose_reporter.sh
└── robots.env
```

## Build and run on the robot

The NX needs ROS 2 Humble, JetPack, CUDA, TensorRT, camera drivers and the original project dependencies. Keep the existing firmware and robot services on the 3588.

```bash
cd /home/zl/robotcup_combine
bash build.sh
bash scripts/joint_test/nx_ctl.sh help
bash scripts/joint_test/nx_ctl.sh start
bash scripts/joint_test/nx_ctl.sh status
bash scripts/joint_test/nx_ctl.sh stop
```

The local checkout is named `zl_robocup_brain_demo`. Deploy to `/home/zl/robotcup_combine` on the NX to match Fleet's default configuration. Set `COMBINE_ROOT` when running manually from another path.

Use `nx_ctl.sh` to manage the camera, vision, Brain, GameController receiver and pose reporter. Run `bash scripts/joint_test/nx_ctl.sh help` for image capture, player identity, mode selection and operator takeover. To launch the GameController receiver separately, run the following command.

```bash
ros2 launch brain game_controller.launch.py
```

`nx_ctl.sh` already uses this entry point. The receiver detects legacy HL v12 and the Changsha HSL v20 test protocol and replies with status packets in v2 and v4 respectively. See the [GameController compatibility guide](scripts/game_controller_compatibility.md) (Chinese) for configuration and acceptance checks.

## Standalone tools

- Use the adjacent `zl_fleet_brain_demo/` console. The launchers and probes in older Fleet versions expect the previous directory layout.
- Use the standalone `referee_ui` package for GameController debugging. On the NX, `nx_ctl.sh` starts the pose reporter at `scripts/pose_reporter.py`.
- The standalone console expects `/home/zl/robotcup_combine` on the NX by default.

Keep the new workspace separate from the old installation. After the soccer processes stop, `scripts/deploy_new_nx.sh` backs up the old layout and rebuilds at the final path. A `--symlink-install` build depends on that path. See the [NX deployment guide](scripts/deploy_new_nx.md) (Chinese) for single-robot and fleet deployments and first-time migration.

## Verification

For a delivery that includes the files listed in `scripts/source_manifest.json`, run `python3 scripts/verify_delivery.py` to check file hashes, the workspace layout and launch entry points.

## Build and run the simulation

> [!IMPORTANT]
> **For matches, use a PC with an NVIDIA GPU and run the vision models with TensorRT.** CPU-only vision inference can cause noticeable stuttering, especially when both teams run on the same PC. Add `--gpu` to each team launch command.

### First-time setup

On an **Ubuntu 24.04 x86_64** PC with OpenGL support, install the NVIDIA driver, CUDA 12 SDK and TensorRT 10 SDK with `trtexec`.

Run the commands from the client repository root. If you already have the `RCAP_Changsha` branch of `rcssservermj` at `../rcssservermj`, skip the clone step. For another location, set `RCSSSERVERMJ_REPO` to its absolute path in each terminal.

```bash
read -r -p "rcssservermj repository URL: " RCSSSERVERMJ_URL
git clone --branch RCAP_Changsha --single-branch "$RCSSSERVERMJ_URL" ../rcssservermj
```

As a regular user, install the dependencies, build the GPU player and generate the TensorRT engines. Setup uses `sudo` for system packages and downloads dependencies and models from Ubuntu repositories, GitHub, Git LFS and PyPI.

```bash
bash simulation/scripts/setup_sim.sh
bash simulation/scripts/prepare_sim_gpu.sh
```

### Start a match

Open two terminals at the repository root. Start the server and MuJoCo window in the first terminal.

```bash
bash simulation/scripts/start_sim_server.sh
```

Start both teams with `--gpu` in the second terminal. The default is Large 3v3.

```bash
bash simulation/scripts/start_sim_game.sh --gpu
```

Wait for `Placement complete` for both teams. Focus the MuJoCo window and press **K** for a left-side kickoff or **J** for a right-side kickoff. Stop the players with Ctrl+C before stopping the server.

- For Middle 5v5, add `--field middle --players 5` to both launch commands.
- For CPU-only play, run `bash simulation/scripts/build_sim.sh` after setup in place of the GPU preparation step. Omit `--gpu` from the team command. The server command stays the same.

See the [simulation guide](simulation/README.md) for separate team launches, headless play, player options and troubleshooting.
