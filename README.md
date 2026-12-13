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

The policies used with this deployment project were trained and exported by [go1_rl_ctsmoe](https://github.com/Prandi132/go1_rl_ctsmoe). Exports from other training projects can use the same controller if they match its deployment interface. The loader ignores `metadata.task`, and `metadata` is optional. If `metadata.format_version` is present, use version 1.

Use a self-contained `policy.onnx` and a companion `config.yaml` with the `deployment_model` fields expected by the loader. The current controller uses a float32 observation of shape `[1, 225]` (five 45-value frames), body-frame velocity commands, and 12 joint-position actions every 20 ms.

For a policy with a different interface, adapt the observation terms, order, scaling and history, the action-to-joint mapping, or the inference and control timing as needed. The export adapter is in `deploy/robots/go1/src/PolicyExport.cpp`, and the inference loop is in `deploy/robots/go1/src/State_RLBase.cpp`. Verify the adapted policy offline and in simulation before running it on hardware.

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

The architecture should be `aarch64` or `arm64`. The offline check loads all four policies and runs CPU inference without sending motor commands. Use `./run.sh check right` to check only the Right slot or `./run.sh check /path/to/export` to check a standalone export.

## 4. Run the controller

### Prepare the robot before starting the script

1. Power on the Go1 and pair the original remote. Put the robot on a level surface, clear the area around its legs, and release the sticks.
2. If the robot is standing, hold **L2** and press **A**. Release the buttons and wait until the robot is fully lying down.
3. With the robot down, press **L1 + L2 + Start** together to enable low-level joint control, then release all buttons. Confirm the sequence against the instructions for your firmware if the remote behaves differently. [Unitree's Go1 low-level control instructions](https://github.com/unitreerobotics/unitree_ros_to_real#run-the-package)
4. For the first test, support the trunk on a stable stand or harness so the legs can move freely. Keep people clear and stop any other program sending low-level commands before starting this controller.

The default motor-controller destination is `192.168.123.10:8007` and the local UDP port is `8090`. Change them in `config/config.yaml` if needed. SSH uses the onboard computer's address.

Start on the Go1:

```bash
./run.sh hardware
```

Wait for `Go1 LowState ready`. This message confirms that the program has received valid low-level feedback and started in Passive. If the program keeps waiting for `LowState`, stop it with Ctrl+C and check the robot mode and network. Before selecting a policy, press A with the sticks neutral and check that the stand motion settles. Test the policy with the sticks neutral first, then increase commands gradually.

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

The controller returns to Passive if LowState feedback goes stale or a policy-state orientation fault is detected. The UDP path sends the state's joint targets and PD gains directly, with no SDK power or position limiting.

## Configuration and layout

| Path | Purpose |
| --- | --- |
| `deploy/robots/go1/` | Go1 controller entry point, LowLevel UDP transport, policy state, and launcher |
| `deploy/include/` | Shared state machine and observation, action, and inference code |
| `config/config.yaml` | UDP addresses, pose control, fixed command, and per-slot options |
| `config/velocity_commands.yaml` | Normal and RT boost velocity ranges by slot |
| `policies/` | Local ONNX exports and their metadata |

To replace a policy on the robot, update both export files, run the offline check, and restart the controller. Apply any policy or configuration edits to the source checkout as well to include them in future builds.

### Default joystick command ranges

All four slots have the same initial ranges in `config/velocity_commands.yaml`. Boost applies while RT (R2) is held. These are commanded velocities. The Right slot additionally limits forward acceleration and deceleration to 1 m/s².

| Body-frame command | Normal | RT boost |
| --- | --- | --- |
| Forward/backward `vx` (m/s) | −1 to +1 | −2 to +2 |
| Lateral `vy` (m/s) | −1 to +1 | −0.5 to +0.5 |
| Yaw rate `wz` (rad/s) | −2 to +2 | −1 to +1 |

Set `boost.enabled: false` for a slot to keep its normal ranges when RT is held. Check the effective ranges with `./run.sh check down`, substituting the slot name as needed.

### CSV logging

Both CSV loggers are off in the supplied configuration. Edit `config/config.yaml` in the deployment directory. Merge these settings into the existing slot section, preserving its other options. The example enables both loggers for Down.

```yaml
FSM:
  Velocity_Down:
    logging:
      enabled: true
      dt: 0.01
    inference_logging:
      enabled: true
```

Set the corresponding `enabled` field to `false` to turn a logger off. Keep `inference_logging.enabled: false` explicit on Down and Right when disabled, because those slots default to inference logging if the setting is omitted. Restart the controller after changing these settings.

| File in `policies/<slot>/logs/` | Recorded data |
| --- | --- |
| `run_data_*.csv` | Target and measured joint angles, joint velocities, estimated torques and temperatures, IMU, foot forces and contact flags, raw joystick and fixed-command values, and model weights and latent outputs when available. The `dt` setting is the feedback sampling interval in seconds. |
| `inference_*.csv` | One row per recorded inference step with the effective `vx, vy, wz` sent to the policy, the 225-value observation, 12 model actions, 12 joint targets, and inference and first-send timestamps. The first-send field is blank if the controller never sent that frame's targets. |

For joint-tracking analysis, match the joint order before comparing CSV columns. Feedback `q_des` uses policy joint order, while feedback `q`, `dq`, `tau`, and `temp` use SDK order.

## Credits

The state machine and deployment managers are adapted from [wty-yy/unitree_cpp_deploy](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) and use code attributed to Unitree RL Lab. See [LICENSE](LICENSE), [Unitree RL Lab's license notice](docs/unitree-rl-lab-license.txt), and the [dependency notices](docs/DEPENDENCIES.md).
