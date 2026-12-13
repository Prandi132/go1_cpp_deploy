# Go1 C++ Deployment

[简体中文](README.zh-CN.md)

Run Go1 RL Lab locomotion policies on a Unitree Go1 using its onboard Linux ARM64 computer and the Go1 Legged SDK LowLevel UDP interface. The controller uses a finite-state machine adapted from the [Go2 C++ deployment project](https://github.com/wty-yy/unitree_cpp_deploy/tree/go2), with ONNX Runtime inference and four policy slots selectable from the stock remote.

## 1. Install build dependencies

Build on a **Linux x86_64** computer. The output targets a **Linux ARM64** Go1 onboard computer with glibc 2.27 or newer and firmware that supports Go1 LowLevel UDP.

On the build computer, open a terminal in the cloned repository and run:

```bash
sudo apt update
sudo apt install -y ca-certificates curl cmake make util-linux dpkg bzip2 xz-utils
cmake --version
./setup_deps.sh
```

CMake 3.18 or newer is required. If your distribution provides an older version, use a virtual environment and keep it active when running the build:

```bash
sudo apt install -y python3-venv
python3 -m venv .venv
source .venv/bin/activate
python -m pip install 'cmake>=3.18,<5'
```

The setup script downloads the Bootlin ARM64 toolchain, Go1 Legged SDK, ARM64 ONNX Runtime, Eigen, and the ARM64 Boost and yaml-cpp packages into the checkout. These packages do not need to be installed on the Go1. See [dependency versions and sources](docs/DEPENDENCIES.md).

## 2. Add policies and build

For each slot, add the matching `policy.onnx` and `config.yaml` from a single Go1 RL Lab export. The four directories start empty. You can copy the same export into all four if you have one model.

| Remote shortcut | Directory |
| --- | --- |
| Start + Up | `policies/up/` |
| Start + Left | `policies/left/` |
| Start + Down | `policies/down/` |
| Start + Right | `policies/right/` |

Use a self-contained ONNX export for `go1-flat`, `go1-mixed`, or `go1-mixed-moe-cts`. The controller expects the Go1 RL Lab deployment metadata, a float32 input of shape `[1, 225]` (five 45-value frames), and 12 joint actions every 20 ms.

For example, to fill all four slots from one export:

```bash
export_dir="/absolute/path/to/exported"
for slot in up left down right; do
    cp "$export_dir"/{policy.onnx,config.yaml} "policies/$slot/"
done
./build.sh
```

Copy the entire **`dist/go1_deploy/`** directory to the robot. It contains the ARM64 controller, runtime libraries, configuration, policies, and launcher. Subsequent builds keep the two latest previous packages under `build/previous.*/`.

## 3. Copy the package and check it on Go1

Power on the Go1 and connect the build computer to its onboard computer. From the build computer, replace the example SSH host with the address of the onboard computer:

```bash
GO1_HOST="GO1_ONBOARD_IP"
scp -r dist/go1_deploy "unitree@$GO1_HOST:~/"
ssh "unitree@$GO1_HOST"
```

On the Go1:

```bash
cd ~/go1_deploy
uname -m
getconf GNU_LIBC_VERSION
./run.sh check
```

The architecture should be `aarch64` or `arm64`. The offline check loads all four policies and runs CPU inference without sending motor commands. Use `./run.sh check right` to check only the Right slot.

## 4. Run the controller

Support the robot for the first test, with its legs clear of people and objects. Put the Go1 in Basic/LowLevel mode according to its firmware instructions and ensure this controller has exclusive access to the low-level UDP interface. The default motor-controller destination is `192.168.123.10:8007` and the local UDP port is `8090`. Change them in `config/config.yaml` if your network differs. Use the onboard computer's SSH address for the file transfer. [Unitree Go1 SDK and firmware requirements](https://github.com/unitreerobotics/unitree_legged_sdk/tree/go1)

Start on the Go1:

```bash
./run.sh hardware
```

Wait for `Go1 LowState ready`. The program starts in Passive.

| Remote input | What it does |
| --- | --- |
| A | Stand from Passive. During standing or policy control, start squatting. The controller returns to Passive after the squat. |
| B | Return directly to Passive damping. |
| Start + direction | Select a policy while standing or switch from the active policy. |
| Left stick | Command forward/backward and lateral velocity during policy control. |
| Right stick left/right | Command yaw rate during policy control. |
| Y | Toggle the configured fixed velocity command during policy control. |
| Hold RT (R2) | Use the selected slot's boost range while held. |

To stop normally, return the sticks to neutral, press A to squat, wait for `Passive`, and then press Ctrl+C in the Go1 terminal. If you need the process to survive an SSH disconnect, launch it inside `tmux new -s go1` on the Go1. Reconnect with `tmux attach -t go1` to stop the controller from that terminal. The onboard computer still needs its connection to the Go1 motor controller.

## Configuration and layout

| Path | Purpose |
| --- | --- |
| `deploy/robots/go1/` | Go1 controller entry point, LowLevel UDP transport, policy state, and launcher |
| `deploy/include/` | Shared state machine and observation, action, and inference code |
| `config/config.yaml` | UDP addresses, pose control, fixed command, and per-slot options |
| `config/velocity_commands.yaml` | Normal and RT boost velocity ranges by slot |
| `policies/` | Local ONNX exports and their metadata |
| `docs/DEPLOY.md` | On-robot operation and configuration, also copied into the package |

The shipped configuration disables CSV logging. If you need to replace a policy or edit the velocity ranges on the robot, update the corresponding files in the deployed directory, run the offline check, and restart. Make the same changes in the source checkout before rebuilding so they appear in the next package.

## Credits

The state machine and deployment managers are adapted from [wty-yy/unitree_cpp_deploy](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) and use code attributed to Unitree RL Lab. See [LICENSE](LICENSE), [Unitree RL Lab's license notice](docs/unitree-rl-lab-license.txt), and the [dependency notices](docs/DEPENDENCIES.md).
