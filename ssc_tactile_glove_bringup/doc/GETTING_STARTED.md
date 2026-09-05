# Getting Started with the Renesas SSC Tactile Glove

A developer's guide to the `renesas_ssc` package family: what it is, how to
build and run it, and how to debug it against the real RAA2S470XEVB board.

Paths written as `<workspace>/…` are relative to the root of this ROS 2
workspace (e.g. `/home/ubuntu/ros2_ws`).

If you just want to launch it, jump to [§3 Running](#3-running).
If something doesn't work, jump to [§6 Debugging](#6-debugging).

---

## 1. What is this?

The **Renesas SSC Tactile Glove** is a wearable capacitive impedance sensor
built around the **RAA2S470XEVB** board. It exposes **7 tactile pads** (pinky,
ring, middle, index, thumb, palm, aux). Each pad measures the complex
admittance of the body-coupled sense path and reports an `(I, Q)` pair; the
driver turns that into `amplitude = hypot(I, Q)` and a binary `contact` flag.

It is **not** a force sensor. It reports *"the human body is touching this pad
with this much coupling strength"*. See the package READMEs for the physics
model.

### The 3 packages

| Package | Role |
|---------|------|
| `<workspace>/src/ssc_tactile_glove_description` | Minimal URDF/xacro model of the glove (`glove_base` attachment frame only). Used by robot_state_publisher and downstream URDF composition. |
| `<workspace>/src/ssc_tactile_glove_ros2_control` | `hardware_interface::SensorInterface` plugin. Opens the serial port, replays the RICBox init sequence, polls measurement frames, and publishes 4 state interfaces per pad (`amplitude`, `contact`, `i`, `q`) → 28 state interfaces in total. |
| `<workspace>/src/ssc_tactile_glove_bringup` | Glue: launch file, controller-manager config, a `state_interfaces_broadcaster` publishing all 28 values, Foxglove bridge, and a calibration utility. |

### Data flow

```
┌────────────────┐  USB/UART  ┌──────────────────────┐ state ifs ┌────────────────────────────┐ topics ┌───────────────┐
│ RAA2S470XEVB   │ ─────────► │ ssc_tactile_glove_hw │ ────────► │ tactile_glove_state_bcast  │ ─────► │ Foxglove / app│
│ (7 cap. pads)  │  115200    │ (ros2_control plugin)│           │ (StateInterfacesBroadcaster)│       │               │
└────────────────┘  8N1       └──────────────────────┘           └────────────────────────────┘        └───────────────┘
```

Published topics (both under `/tactile_glove_state_broadcaster/`):

- `names` — `control_msgs/Keys` (transient-local) — the list of 28 interface names.
- `values` — `control_msgs/Float64Values` — the 28 doubles at ~50 Hz, **in the same order as `names`**.

---

## 2. Building

This is a **cross-compiled** workspace for the RZV2H target.

```bash
# From the workspace root
cd <workspace>

# Build all three SSC packages (release)
cross-colcon-build --packages-select \
    ssc_tactile_glove_description \
    ssc_tactile_glove_ros2_control \
    ssc_tactile_glove_bringup

# Or build everything
cross-colcon-build
```

Debug build (for `gdbserver`):

```bash
CMAKE_BUILD_TYPE=Debug cross-colcon-build
```

Use the VS Code tasks instead when possible:

- **ROS2: Build Release** (default build task)
- **ROS2: Build Debug**
- **ROS2: Clean All**

---

## 3. Running

### 3.1 On the target (real hardware)

1. Plug the RAA2S470XEVB into the target via USB. It should enumerate as
   `/dev/ttyUSB0` (check with `dmesg | tail` or `ls /dev/ttyUSB*`).
2. Make sure the user can open the serial device (`dialout` group on most
   distros) — the default target user on RZV2H already has it.
3. Deploy the built workspace to the target:
   - VS Code task: **ROS2: Deploy to Target**
4. Launch:
   - VS Code task: **ROS2: Launch Package LaunchFile** (reads
     `LAUNCH_PACKAGE_NAME` / `LAUNCH_FILE_NAME` from
     `<workspace>/.vscode/settings.json`), **or** SSH in and run:

     ```bash
     ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py
     ```

### 3.2 On the host (mock hardware — no board needed)

Useful for developing upper layers or tests. Values will be zero, but all
topics, QoS, and interface names match the real system:

```bash
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py \
    use_mock_hardware:=true
```

### 3.3 Common launch overrides

| Argument | Example | Effect |
|---|---|---|
| `serial_port` | `:=/dev/ttyUSB1` | Use a different UART device. |
| `use_mock_hardware` | `:=true` | Skip the hardware, use `mock_components/GenericSystem`. |
| `glove_calibration_file` | `:=$HOME/my_glove_calibration.yaml` | Load per-user calibrated thresholds. |
| `init_sequence_file` | `:=/path/to/ric_box.log` | Override the board init capture. |

### 3.4 Visualizing in Foxglove

The launch file already starts `foxglove_bridge` on port `8765`.

1. Open Foxglove Studio.
2. Connect to `ws://<target-ip>:8765`.
3. Import the shipped layout
   `<workspace>/src/ssc_tactile_glove_bringup/config/foxglove/ssc_tactile_glove.json`
   via **Layout → Import from file…** — it comes pre-wired to the broadcaster
   topics so you can start inspecting data immediately.
4. Or build your own by adding panels for:
   - `/tactile_glove_state_broadcaster/values` (Plot or Raw Messages).
   - `/tactile_glove_state_broadcaster/names` (Raw Messages, once — transient-local).
   - `/robot_description` + 3D panel if you want to inspect the minimal frame tree.

---

## 4. Calibration

**Every glove + every user + every grounding situation needs a calibration
pass.** The shipped `amp_refs.default.yaml` is taken from the reference GUI
demo and is only a starting point.

### 4.1 What calibration does today

It samples **rest-state** amplitudes (no one touching the glove), per pad, for
a duration, and writes:

```
pad_<name>_amp_ref = max(amplitude) + margin
```

into a YAML file. That threshold is the **lower bound** used by the `contact`
check in the plugin.

> ℹ️ The **upper bound** (`amp_upper_limit`, default `10000.0`) is currently a
> hand-picked constant inherited from the reference demo — the calibrator does
> **not** measure it. See the "How do we determine `amp_upper_limit`?" note in
> `<workspace>/src/ssc_tactile_glove_ros2_control/README.md`.

### 4.2 Workflow

1. **Bring up** the glove against real hardware (the calibrator needs a live
   broadcaster):
   ```bash
   ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py
   ```
2. Place the glove flat on a non-conductive surface, hands off, and run the
   calibrator in another shell:
   ```bash
   ros2 run ssc_tactile_glove_bringup ssc_tactile_glove_calibrate.py \
       --duration 10 \
       --output $HOME/my_glove_calibration.yaml
   ```
3. Stop the launch (Ctrl-C) and re-launch with the new file:
   ```bash
   ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py \
       glove_calibration_file:=$HOME/my_glove_calibration.yaml
   ```

Useful flags: `--duration`, `--margin`, `--amp-upper-limit`, `--topic-prefix`,
`--output`. See [`ssc_tactile_glove_bringup/README.md`](../README.md).

### 4.3 When to recalibrate

- Different user.
- Different glove / different fabric / different electrode wiring.
- Target moved to a different grounding environment (battery → mains, or vice
  versa).
- Ambient temperature / humidity changed noticeably.
- `contact` no longer triggers reliably, or triggers when nobody is touching.

---

## 5. Consuming the data in your node

The broadcaster publishes all 28 interfaces in a single `Float64Values` message
at ~50 Hz. Use the transient-local `names` topic to map indices → semantic
names.

### Interface naming

Each sensor produces 4 interfaces:

- `<sensor_name>/amplitude`
- `<sensor_name>/contact`
- `<sensor_name>/i`
- `<sensor_name>/q`

where `<sensor_name>` is one of `pad_pinky`, `pad_ring`, `pad_middle`,
`pad_index`, `pad_thumb`, `pad_palm`, `pad_aux` (prefixed by the xacro `name`
argument if not default).

### Minimal Python consumer

```python
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from control_msgs.msg import Keys, Float64Values


class TactileConsumer(Node):
    def __init__(self):
        super().__init__('tactile_consumer')
        self.idx = {}
        tl = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            Keys, '/tactile_glove_state_broadcaster/names',
            self._on_names, tl,
        )
        self.create_subscription(
            Float64Values, '/tactile_glove_state_broadcaster/values',
            self._on_values, 50,
        )

    def _on_names(self, msg):
        self.idx = {name: i for i, name in enumerate(msg.keys)}

    def _on_values(self, msg):
        if not self.idx:
            return
        contacts = [
            (pad, msg.values[self.idx[f'pad_{pad}/contact']] > 0.5)
            for pad in ('pinky', 'ring', 'middle', 'index', 'thumb', 'palm', 'aux')
        ]
        active = [p for p, c in contacts if c]
        if active:
            self.get_logger().info(f'touched: {active}')
```

### Which channel do I use?

| Interface | Use for |
|---|---|
| `contact` | App logic / gesture triggers (touched yes/no). |
| `amplitude` | Relative "engagement" — normalize as `(amp − ref) / (upper − ref)`. Do not treat as Newtons. |
| `i`, `q` | Diagnostics, calibration, custom demodulation. Usually not consumed by end apps. |

---

## 6. Debugging

### 6.1 Is the board enumerated?

On the target:

```bash
ls -l /dev/ttyUSB*
dmesg | tail -20
```

You should see the RAA2S470XEVB USB-serial adapter (typically FTDI or CP210x).
If not: bad cable, bad power on the eval board, or the USB host port is dead.

### 6.2 Is the launch healthy?

While `ssc_tactile_glove.launch.py` is running, check:

```bash
# All 3 nodes up?
ros2 node list
# expect: /controller_manager  /robot_state_publisher  /foxglove_bridge

# Controller loaded and active?
ros2 control list_controllers
# expect: tactile_glove_state_broadcaster  state_interfaces_broadcaster/StateInterfacesBroadcaster  active

# All hardware interfaces available?
ros2 control list_hardware_interfaces | grep pad_
# expect: 28 lines ending in /amplitude, /contact, /i, /q
```

### 6.3 Is data flowing?

```bash
ros2 topic hz /tactile_glove_state_broadcaster/values
# expect: ~50 Hz

ros2 topic echo --once /tactile_glove_state_broadcaster/names
ros2 topic echo --once /tactile_glove_state_broadcaster/values
```

All-zero values with real hardware almost always means the init sequence
didn't finish — look at `controller_manager` stdout for
`"Replayed N init frames"`.

### 6.4 `contact` never fires

In priority order:

1. **Grounding.** Connect the target to a grounded source (USB to a mains-grounded
   PC, or a proper PSU). A fully floating setup drastically reduces coupling.
2. **Calibrate for the current user/environment** (see §4).
3. **`amp_upper_limit` too low.** If amplitudes are clipping above the limit,
   `contact` won't fire (it requires `amp < amp_upper_limit`). Raise it in the
   YAML.
4. **Wrong pad.** Pad channel order is fixed to
   `pinky, ring, middle, index, thumb, palm, aux` = channels `0..6`. If the
   physical label on your glove is different, adjust the calibration YAML, not
   the code.

### 6.5 `contact` fires spuriously at rest

1. Margin too tight. Re-run calibrator with `--margin 100` (default 50).
2. Nearby hand/body proximity without touch can still couple. Keep a few cm
   distance from the glove during calibration.
3. Thermal drift over long runs — recalibrate.

### 6.6 Serial errors in the log

- `failed to open serial port`: permissions (dialout group) or wrong
  `serial_port` arg.
- `init sequence file not found`: the launch couldn't resolve the shipped
  `ric_box_settings.log`. Make sure the `ssc_tactile_glove_ros2_control`
  package was installed (`install/` contains `config/ric_box_settings.log`).
- `timeout waiting for end-of-frame`: wiring/power issue on the board, or
  baud rate mismatch (driver is hardcoded to 115200 8N1; the board must match).

### 6.7 Stepping through the driver with GDB

For line-level debugging of `ssc_tactile_glove_hardware_interface.cpp`:

1. Build debug: VS Code task **ROS2: Build Debug**.
2. Set `NODE_PACKAGE_NAME` / `NODE_EXECUTABLE_NAME` (or `LAUNCH_*`) in
   `<workspace>/.vscode/settings.json`.
3. Run the **GDB for ROS2 Launch** (or **Run**) launch configuration. VS Code
   will auto-deploy, start `gdbserver` on the target, and attach.
4. Set breakpoints in
   `<workspace>/src/ssc_tactile_glove_ros2_control/src/ssc_tactile_glove_hardware_interface.cpp`
   — most
   useful spots:
   - `on_init()` — hardware params parsed.
   - `on_activate()` — init-sequence replay.
   - `read()` / `parse_measurements()` — per-cycle data path.

### 6.8 Observing raw I/Q while a human touches the glove

The fastest sanity check:

```bash
# Pick a pad (e.g. index):
ros2 topic echo --once /tactile_glove_state_broadcaster/names \
  | grep -n 'pad_index'
# note the indices for .../amplitude, .../i, .../q

# Then stream values and watch that index:
ros2 topic echo /tactile_glove_state_broadcaster/values
```

Touching/releasing the index pad should produce a clear step in `amplitude`
(and in at least one of `i`, `q`). If it doesn't, the pad electrode, the
cable, or the board channel is dead.

---

## 7. Where things live

```
<workspace>/src/
├── ssc_tactile_glove_description/                ← URDF / xacro only
│   └── urdf/ssc_tactile_glove_macro.xacro
├── ssc_tactile_glove_ros2_control/               ← the C++ plugin
│   ├── include/.../ssc_tactile_glove_hardware_interface.hpp
│   ├── src/ssc_tactile_glove_hardware_interface.cpp
│   ├── urdf/ssc_tactile_glove_macro.ros2_control.xacro
│   ├── hardware_interface_plugin.xml
│   └── config/ric_box_settings.log
└── ssc_tactile_glove_bringup/                    ← launch + config + tools + docs
    ├── doc/GETTING_STARTED.md                   ← you are here
    ├── launch/ssc_tactile_glove.launch.py
    ├── urdf/ssc_tactile_glove.urdf.xacro
    ├── config/controller_manager.yaml
    ├── config/controller_manager_mock.yaml
    ├── config/amp_refs.default.yaml
    └── scripts/ssc_tactile_glove_calibrate.py
```

---

## 8. Further reading

- Per-package READMEs:
  - `<workspace>/src/ssc_tactile_glove_description/README.md`
  - `<workspace>/src/ssc_tactile_glove_ros2_control/README.md`
  - `<workspace>/src/ssc_tactile_glove_bringup/README.md`
- `ros2_control` concepts: <https://control.ros.org/>
- `state_interfaces_broadcaster`: ros2_controllers ≥ 6.2.0.

---

## License

Apache-2.0 — © Renesas Electronics Corporation.
