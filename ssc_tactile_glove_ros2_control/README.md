# ssc_tactile_glove_ros2_control

[ros2_control](https://control.ros.org/) `SensorInterface` hardware plugin for the **Renesas SSC Tactile Glove** (RAA2S470XEVB, 7 capacitive pads).

Talks to the board over a USB-serial port at 115200 8N1, or directly to the Tenaci sensor IC over Linux spidev. It replays the RICBox initialization sequence, polls measurement frames, and exposes each pad's state as 4 `double` state interfaces.

## Exposed interfaces

For each of the 7 pads (`pad_pinky`, `pad_ring`, `pad_middle`, `pad_index`, `pad_thumb`, `pad_palm`, `pad_aux`):

| Interface | Description |
|-----------|-------------|
| `amplitude` | `hypot(I, Q)` — overall signal magnitude. |
| `contact`   | `1.0` when `pad_<name>_amp_ref < amplitude < amp_upper_limit`, else `0.0`. |
| `i` | Raw in-phase component (int16 as double). |
| `q` | Raw quadrature component (int16 as double). |

28 state interfaces total.

## Hardware parameters

Set via `<param>` tags inside `<ros2_control><hardware>`:

| Name | Default | Description |
|------|---------|-------------|
| `transport` | `serial` | Backend selection: `serial` or `spi`. |
| `serial_port` | `/dev/ttyUSB0` | Serial device path. |
| `init_sequence_file` | `""` | Path to the RICBox settings log (see `config/ric_box_settings.log`). |
| `spi_device` | `/dev/spidev1.0` | Linux spidev path for direct Tenaci access. |
| `spi_speed_hz` | `7500000` | Direct-SPI speed, matching the captured RICBox HS-SPI speed index 0. |
| `spi_mode` | `0` | Linux spidev mode. The RICBox mode byte `0x0a` maps to SPI mode 0 with MSB-first transfer in the firmware driver. |
| `amp_upper_limit` | `10000.0` | Upper amplitude bound for `contact`. |
| `pad_<name>_amp_ref` | `0.0` | Per-pad rest-amplitude reference (contact threshold). |

## Contents

| Path | Purpose |
|------|---------|
| `include/ssc_tactile_glove_ros2_control/ssc_tactile_glove_hardware_interface.hpp` | Plugin class declaration. |
| `src/ssc_tactile_glove_hardware_interface.cpp` | Termios serial I/O, init-sequence replay, frame de-escape, I/Q parsing. |
| `urdf/ssc_tactile_glove_macro.ros2_control.xacro` | `<ros2_control>` macro wiring the plugin (supports `use_mock_hardware:=true`). |
| `hardware_interface_plugin.xml` | pluginlib export descriptor. |
| `config/ric_box_settings.log` | Shipped RICBox initialization capture used on `on_activate()`. |

## Use in a URDF

```xml
<xacro:include filename="$(find ssc_tactile_glove_ros2_control)/urdf/ssc_tactile_glove_macro.ros2_control.xacro"/>

<xacro:ssc_tactile_glove_ros2_control
  name="ssc_tactile_glove"
  serial_port="/dev/ttyUSB0"
  init_sequence_file="$(find ssc_tactile_glove_ros2_control)/config/ric_box_settings.log"
  use_mock_hardware="false"/>
```

For end-to-end bring-up (controller_manager + broadcaster) see the [`ssc_tactile_glove_bringup`](../ssc_tactile_glove_bringup) package.

## Protocol notes

- Frames are wrapped as `0x02 … 0x04`, with `0x1B` escaping `0x02`, `0x04`, and `0x1B` itself.
- Measurement read command: `0x02 0x00 0x01 '#' 0x04`.
- Response payload offsets 44..71 carry 14 big-endian int16 values (`I_SB, I_EB, Q_SB, Q_EB` per channel).

## License

Apache-2.0 — © Renesas Electronics Corporation.
