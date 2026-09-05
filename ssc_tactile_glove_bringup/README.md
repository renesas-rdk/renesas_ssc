# ssc_tactile_glove_bringup

End-to-end launch package for the **Renesas SSC Tactile Glove**.

Starts `controller_manager` with the hardware plugin, publishes the URDF, spawns a `state_interfaces_broadcaster` that streams all 28 pad values, and exposes everything over `foxglove_bridge`.

> New here? See [`doc/GETTING_STARTED.md`](doc/GETTING_STARTED.md) for an end-to-end build / run / debug walkthrough.

## Quick start

```bash
# Real hardware (board on /dev/ttyUSB0)
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py

# Mock hardware — no board required
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py use_mock_hardware:=true

# Custom serial port + user calibration
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py \
    serial_port:=/dev/ttyUSB1 \
    glove_calibration_file:=$HOME/my_glove_calibration.yaml
```

Then connect Foxglove Studio to `ws://<host>:8765` and subscribe to:

- `/tactile_glove_state_broadcaster/names` (transient-local, `control_msgs/Keys`)
- `/tactile_glove_state_broadcaster/values` (`control_msgs/Float64Values`, ~50 Hz)

## Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `serial_port` | `/dev/ttyUSB0` | Serial device path. |
| `use_mock_hardware` | `false` | Use `mock_components/GenericSystem` instead of the real sensor. |
| `glove_calibration_file` | shipped glove calibration file | YAML with `amp_upper_limit` + `pad_<name>_amp_ref` entries. |
| `init_sequence_file` | shipped default | RICBox log replayed on activation. |

## Calibration

The per-pad `amp_ref` thresholds depend on the physical glove. The calibration
utility is a plain ROS 2 client — it subscribes to the running broadcaster
topics, so the bringup must already be active on the target.

> Mock mode (`use_mock_hardware:=true`) does **not** work for calibration — mock
> values are zeros, not real amplitudes.

**1. Bring up the glove against real hardware** (stale/default refs are fine;
the calibrator only uses the `amplitude` channel):

```bash
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py
```

**2. In another shell, with the glove placed flat and untouched**, record
a baseline and write a fresh YAML:

```bash
ros2 run ssc_tactile_glove_bringup ssc_tactile_glove_calibrate.py \
    --duration 10 \
    --output $HOME/my_glove_calibration.yaml
```

**3. Stop the launch (Ctrl-C) and restart it with the new file:**

```bash
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py \
    glove_calibration_file:=$HOME/my_glove_calibration.yaml
```

Optional flags for the calibrator:

| Flag | Default | Description |
|------|---------|-------------|
| `--duration` | `10` | Seconds to sample. |
| `--margin` | `50.0` | Guard band added to max resting amplitude. |
| `--amp-upper-limit` | `10000.0` | Upper bound written into the output YAML. |
| `--topic-prefix` | `/tactile_glove_state_broadcaster` | Broadcaster topic prefix. |
| `--output` | `~/ssc_tactile_glove_calibration.yaml` | Output YAML path. |

## Contents

| Path | Purpose |
|------|---------|
| `launch/ssc_tactile_glove.launch.py` | Main launch file. |
| `urdf/ssc_tactile_glove.urdf.xacro` | Top-level URDF wiring description + ros2_control macros. |
| `config/controller_manager.yaml` | CM + broadcaster config for real hardware. |
| `config/controller_manager_mock.yaml` | Same, for mock hardware. |
| `config/amp_refs.default.yaml` | Shipped glove calibration defaults. |
| `scripts/ssc_tactile_glove_calibrate.py` | Calibration utility (writes glove calibration YAML). |

## Depends on

- [`ssc_tactile_glove_description`](../ssc_tactile_glove_description)
- [`ssc_tactile_glove_ros2_control`](../ssc_tactile_glove_ros2_control)
- `state_interfaces_broadcaster` (ros2_controllers ≥ 6.2.0)

## License

Apache-2.0 — © Renesas Electronics Corporation.
