# renesas_ssc

ROS 2 Jazzy packages for the Renesas SSC tactile glove, a 7-pad capacitive tactile sensor based on the RAA2S470XEVB evaluation board. The glove is read through a ros2_control `SensorInterface` over serial or SPI.

## Packages

| Package | Description |
|---|---|
| [ssc_tactile_glove_ros2_control](ssc_tactile_glove_ros2_control/README.md) | ros2_control `SensorInterface` plugin for the RAA2S470X sensor (serial and SPI transports) |
| [ssc_tactile_glove_description](ssc_tactile_glove_description/README.md) | URDF and xacro description of the glove and its pads |
| [ssc_tactile_glove_bringup](ssc_tactile_glove_bringup/README.md) | Launch file that starts the controller manager, `state_interfaces_broadcaster`, and `foxglove_bridge` |

## Build

```bash
colcon build --packages-up-to ssc_tactile_glove_bringup
```

## Launch

```bash
# Real hardware over serial
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py

# Real hardware over SPI
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py transport:=spi

# Mock hardware
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py use_mock_hardware:=true
```

Common launch arguments are `transport` (`serial` or `spi`, default `serial`), `serial_port` (default `/dev/ttyUSB0`), `spi_device` (default `/dev/spidev1.0`), and `use_mock_hardware` (default `false`). See [ssc_tactile_glove_bringup](ssc_tactile_glove_bringup/README.md) for all arguments.

## License

Apache-2.0
