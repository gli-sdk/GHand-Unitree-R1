# Troubleshooting

[Home](../README.md) · [Simulation](simulation.md) · [Real robot](real_robot.md)

### The scene opens but the arms do not move

Check these files in order while moving a controller with the grip pressed. The first file that stops updating identifies the process to inspect.

| File | Writer |
|---|---|
| `/tmp/r1_pico_state.json` | `src/pico/reader.py` |
| `tmp/r1ghand_control.json` | `pico_sim_teleop.py` |
| `tmp/r1ghand_state.json` | `run_r1ghand.py` |

### PICO reports an invalid IP or the service does not start

Compare `ip -4 -br address` with `PICO_PC_IP`. Use the PC address here. Check `PICO_ROOT` and the listening port with `ss -ltn`. See [PICO setup](configuration.md).

### Pinocchio model cache not found

Run `r1_a5_ik.py` in the [simulation setup](simulation.md) with the same system Python used by the controller. Confirm that `r1_a5_ik_cache.pkl` exists. Load only locally generated or trusted pickle files.

### Python cannot import a module

Run `python3 -c "import sys; print(sys.executable)"` in the failing terminal. Isaac Lab uses Python 3.11. The controller uses Python 3.10 with ROS 2 Humble sourced. For `ghand`, verify `sdk.adaptive_grasp_src` and the SDK import path.

### The GUI cannot read the R1 or sees only one hand

Keep motion disabled. Check the DDS interface and bridge logs for R1 feedback. For the hands, verify the EtherCAT adapter, cabling, device identities and [SDK compatibility](real_robot.md). Compare the detected input sizes with [hardware.yaml](../config/hardware.yaml).
