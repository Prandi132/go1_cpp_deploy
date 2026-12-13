# Running the Go1 deployment package

Copy the entire `dist/go1_deploy/` folder to the onboard computer. On that computer, open the copied folder and run:

```bash
cd ~/go1_deploy
./run.sh check
```

The package targets Linux ARM64 with glibc 2.27 or newer. The offline check runs one CPU inference for each slot. Check a single slot with `./run.sh check down` or check an export directory with `./run.sh check /path/to/export`.

## Hardware operation

Support the Go1 with its legs clear for initial tests. Follow your firmware's Basic/LowLevel mode instructions and give this controller exclusive use of the LowLevel UDP interface. The default motor-controller destination is `192.168.123.10:8007` and the local UDP port is `8090`. These are configured in `config/config.yaml`. [Unitree Go1 SDK](https://github.com/unitreerobotics/unitree_legged_sdk/tree/go1)

```bash
./run.sh hardware
```

Wait for `Go1 LowState ready`. The controller starts in Passive.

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

Replace both `policy.onnx` and its matching `config.yaml` in `policies/up/`, `policies/left/`, `policies/down/`, or `policies/right/`. Run `./run.sh check <slot>` with the direction name and restart the controller.

- `config/velocity_commands.yaml` stores normal and boost ranges for each slot. Linear velocities are in m/s and yaw rate is in rad/s. Set `boost.enabled: false` for a slot to use the normal ranges with RT held.
- `config/config.yaml` stores the fixed command, stand/squat gains, and optional per-slot settings under `FSM.Velocity_Up`, `Velocity_Down`, `Velocity_Left`, or `Velocity_Right`. The supplied Right configuration limits longitudinal command acceleration and deceleration to 1 m/s².
- CSV recording is off in the supplied configuration. A slot's `logging.enabled` activates feedback CSV, and `inference_logging.enabled` activates per-inference CSV. They write into the policy directory's `logs/` subdirectory.

To retain edits in future builds, update the corresponding files in the source checkout as well.
