# Running the Go1 deployment package

Copy the entire `dist/go1_deploy/` folder to the onboard computer. On that computer, open the copied folder and run:

```bash
cd ~/go1_deploy
./run.sh check
```

The package targets Linux ARM64 with glibc 2.27 or newer. The offline check runs one CPU inference for each slot. Check a single slot with `./run.sh check down` or check an export directory with `./run.sh check /path/to/export`.

## Hardware operation

### Prepare the robot before starting the script

1. Power on the Go1 and pair the original remote. Put the robot on a level surface, clear the area around its legs, and release the sticks.
2. If the robot is standing, hold **L2** and press **A**. Release the buttons and wait until the robot is fully lying down.
3. With the robot down, press **L1 + L2 + Start** together to enable low-level joint control, then release all buttons. Confirm the sequence against the instructions for your firmware if the remote behaves differently. [Unitree's Go1 low-level control instructions](https://github.com/unitreerobotics/unitree_ros_to_real#run-the-package)
4. For the first test, support the trunk on a stable stand or harness so the legs can move freely. Keep people clear and stop any other program sending low-level commands before starting this controller.

The default motor-controller destination is `192.168.123.10:8007` and the local UDP port is `8090`. Change them in `config/config.yaml` if needed. SSH uses the onboard computer's address.

```bash
./run.sh hardware
```

Wait for `Go1 LowState ready`. This message confirms that the program has received valid low-level feedback and started in Passive. If the program keeps waiting for `LowState`, stop it with Ctrl+C and check the robot mode and network. Before selecting a policy, press A with the sticks neutral and check that the stand motion settles. Test the policy with the sticks neutral first, then increase commands gradually.

| Remote input | Action |
| --- | --- |
| A | Stand from Passive, or squat from standing or policy control and then return to Passive |
| B | Switch directly to Passive damping |
| Start + Up, Left, Down, or Right | Select that policy slot from standing or while a policy is running |
| Left stick | Forward/backward and lateral velocity |
| Right stick left/right | Yaw rate |
| Y | Toggle the fixed command during policy control |
| Hold RT (R2) | Use the active slot's boost ranges |

To stop normally, release the sticks, press A to squat, wait for `Passive`, and press Ctrl+C in the controller terminal. The controller also returns to Passive after stale LowState feedback or a policy-state orientation fault. Its UDP command path sends the state or policy's joint targets and PD gains directly, without SDK power or position limiting.

## Change a policy or its settings

The policies used with this deployment project were trained and exported by [go1_rl_ctsmoe](https://github.com/Prandi132/go1_rl_ctsmoe). Exports from other training projects can use the same controller if they match its deployment interface. The loader ignores `metadata.task`, and `metadata` is optional. If `metadata.format_version` is present, use version 1.

For a policy with a different interface, adapt the observation terms, order, scaling and history, the action-to-joint mapping, or the inference and control timing as needed. The export adapter is in `deploy/robots/go1/src/PolicyExport.cpp`, and the inference loop is in `deploy/robots/go1/src/State_RLBase.cpp`. Verify the adapted policy offline and in simulation before running it on hardware.

Replace both `policy.onnx` and its matching `config.yaml` in `policies/up/`, `policies/left/`, `policies/down/`, or `policies/right/`. Run `./run.sh check <slot>` with the direction name and restart the controller.

- `config/config.yaml` stores the fixed command, stand/squat gains, and optional per-slot settings under `FSM.Velocity_Up`, `Velocity_Down`, `Velocity_Left`, or `Velocity_Right`.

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

To retain edits in future builds, update the corresponding files in the source checkout as well.
