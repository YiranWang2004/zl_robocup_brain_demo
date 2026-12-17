# Run a Z01 match with rcssservermj

[中文](README_CN.md) · [Project README](../README.md)

> [!IMPORTANT]
> **For matches, use a PC with an NVIDIA GPU and run the vision models with TensorRT.** CPU-only vision inference can cause noticeable stuttering, especially when both teams run on the same PC. Add `--gpu` to each team launch command.

Run these commands from the client repository root. For your first match, follow the [setup instructions](../README.md#first-time-setup) to get the server and install dependencies.

## Prepare the TensorRT engines

Install the NVIDIA driver, CUDA 12 SDK and TensorRT 10 SDK with `trtexec`. Set `CUDA_ROOT` and `TRT_ROOT` to your SDK directories if they differ from the defaults in [prepare_sim_gpu.sh](scripts/prepare_sim_gpu.sh).

After `setup_sim.sh`, run the following command to build the GPU player and generate the engines. If you already completed this step in the project README, go straight to starting a match.

```bash
bash simulation/scripts/prepare_sim_gpu.sh
```

Rerun preparation after changing the GPU, models or runtime libraries. Find the generated engines and build logs in `build/rcss-gpu/engines/`.

## Start a match

Open two terminals. In the first, start the server and the MuJoCo window.

```bash
bash simulation/scripts/start_sim_server.sh
```

In the second, start both teams with `--gpu`. The default match is **Large 3v3**. Only the team launcher takes the `--gpu` flag.

```bash
bash simulation/scripts/start_sim_game.sh --gpu
```

Wait for `Placement complete` for both teams. Focus the MuJoCo window and press **K** for a left-side kickoff or **J** for a right-side kickoff. Use the sides shown in the terminal. Stop the players with Ctrl+C before stopping the server.

### Choose the field and team size

Pass the same options to the server and each team.

| Match | Options |
| --- | --- |
| Large 3v3 | `--field large --players 3` |
| Large 5v5 | `--field large --players 5` |
| Middle 3v3 | `--field middle --players 3` |
| Middle 5v5 | `--field middle --players 5` |

### Start teams separately

With the server running, open a terminal for each team. Use the first command for Blue (team 29) and the second for Red (team 30).

```bash
bash simulation/scripts/start_sim_game.sh --gpu --only-team a
bash simulation/scripts/start_sim_game.sh --gpu --only-team b
```

To customize one team, set its name, numeric ID and player roles on the same command line. Use a different ID for each team.

```bash
bash simulation/scripts/start_sim_game.sh --gpu --only-team a --team Falcons --team-id 31 --role 1=striker --role 3=goal_keeper
```

### Play without a window

Use a machine with EGL support. Run the server and player commands in separate terminals.

```bash
bash simulation/scripts/start_sim_server.sh --no-render
bash simulation/scripts/start_sim_game.sh --gpu
```

After placement, run the kickoff command in a third terminal. Replace `left` with `right` to give the other side the kickoff.

```bash
bash simulation/scripts/start_sim_server.sh --kickoff left
```

## Run one player

With the server running, load the environment in a separate terminal and choose a player number and role.

```bash
source simulation/scripts/sim_env.sh
build/rcss-gpu/z01_player --number 2 --role striker
```

To run a single team with player output in the terminal, use `python3 simulation/start_team.py --gpu`.

## CPU-only play

On a PC without an NVIDIA GPU, skip CUDA and TensorRT installation. After `setup_sim.sh`, build the CPU player with `bash simulation/scripts/build_sim.sh`. Start the server as usual, omit `--gpu` from team commands and use `build/rcss/z01_player` for individual players.

## Connection and player options

| Option | Usage |
| --- | --- |
| `--host HOST` | Set the server address. The default is `127.0.0.1`. |
| `--aport PORT` / `--port PORT` | Set the agent port on the server and players respectively. Both default to 60000. |
| `--mport PORT` | Use the same monitor port for the server and kickoff command. The default is 60001. |
| `--home-side left` / `--home-side right` | Give both teams the home side at connection time. The first team to register is the home team. |
| `--timeout SECONDS` | Set the TCP wait time. Defaults are 10 seconds for 3v3 and 60 seconds for 5v5. |
| `--cycles N` | Stop players after N control cycles. Omit to run continuously. |
| `--runtime DIR` | Override `ZL_RUNTIME` with the directory containing `manifest.json`, `config/` and `install/`. |

Run either launch script with `--help` to list its options.

## Installation and troubleshooting

### Server path

The default is `../rcssservermj` on branch `RCAP_Changsha`. Set `RCSSSERVERMJ_REPO` to another absolute path or `RCSSSERVERMJ_PYTHON` to another server interpreter in each terminal.

### Dependencies

Run `bash simulation/scripts/check_sim_env.sh` to check the installation. If system packages are already installed, use `bash simulation/scripts/setup_sim.sh --skip-apt`. To change the installation directory, set `ZL_SIM_HOME` before setup and in every terminal. It defaults to `~/.local/share/zl-rcss-sim`.

### Build

After source changes, run `bash simulation/scripts/prepare_sim_gpu.sh` for GPU inference or `bash simulation/scripts/build_sim.sh` for CPU inference. To reduce memory usage, run `export JOBS=2` first.

### Logs

The team launcher prints the log directory. For example, Blue player 2 writes to `build/rcss-game.*/Blue_2.log`. Open `build/rcss-server/console.log` for server messages and `~/vision_logs/` for vision logs.

### Model downloads

If setup cannot download the ONNX models, check Git LFS access, then fetch and verify the files.

```bash
git lfs pull --include="simulation/model/*.onnx" --exclude=""
sha256sum --check simulation/model/SHA256SUMS
```
