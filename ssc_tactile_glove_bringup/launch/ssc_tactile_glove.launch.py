#!/usr/bin/env python3
# ********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
# ********************************************************************************************************************

"""
Launch file for the Renesas SSC tactile glove (7-pad RAA2S470X sensor).

Starts:
- ros2_control_node with the SSC tactile-glove hardware interface
- robot_state_publisher (minimal URDF attachment frame)
- state_interfaces_broadcaster publishing all 28 pad state interfaces
- foxglove_bridge for visualization

Usage:
  # Real hardware
  ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py

  # Mock hardware (no serial device required)
  ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py use_mock_hardware:=true

  # Override AMP_REF calibration
  ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py \
       glove_calibration_file:=/path/to/my_glove.yaml
"""

import os
from typing import List

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PAD_NAMES = ['pinky', 'ring', 'middle', 'index', 'thumb', 'palm', 'aux']


def _load_amp_refs(path: str) -> dict:
    if not path or not os.path.isfile(path):
        return {}
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    return data if isinstance(data, dict) else {}


def launch_setup(context, *args, **kwargs) -> List[Node]:
    transport_value = LaunchConfiguration('transport').perform(context)
    serial_port_value = LaunchConfiguration('serial_port').perform(context)
    use_mock_hardware_value = LaunchConfiguration('use_mock_hardware').perform(context)
    glove_calibration_file_value = LaunchConfiguration('glove_calibration_file').perform(context)
    init_sequence_file_value = LaunchConfiguration('init_sequence_file').perform(context)
    spi_device_value = LaunchConfiguration('spi_device').perform(context)
    spi_speed_hz_value = LaunchConfiguration('spi_speed_hz').perform(context)
    spi_mode_value = LaunchConfiguration('spi_mode').perform(context)

    pkg_share = get_package_share_directory('ssc_tactile_glove_bringup')
    ros2_control_share = get_package_share_directory('ssc_tactile_glove_ros2_control')

    if not glove_calibration_file_value:
        glove_calibration_file_value = os.path.join(pkg_share, 'config', 'amp_refs.default.yaml')
    amp_refs = _load_amp_refs(glove_calibration_file_value)

    if not init_sequence_file_value:
        init_sequence_file_value = os.path.join(
            ros2_control_share, 'config', 'ric_box_settings.log'
        )

    robot_description_xacro = os.path.join(pkg_share, 'urdf', 'ssc_tactile_glove.urdf.xacro')

    mappings = {
        'transport': transport_value,
        'serial_port': serial_port_value,
        'init_sequence_file': init_sequence_file_value,
        'spi_device': spi_device_value,
        'spi_speed_hz': spi_speed_hz_value,
        'spi_mode': spi_mode_value,
        'amp_upper_limit': str(amp_refs.get('amp_upper_limit', 10000.0)),
        'use_mock_hardware': use_mock_hardware_value,
    }
    for pad in PAD_NAMES:
        mappings[f'pad_{pad}_amp_ref'] = str(amp_refs.get(f'pad_{pad}_amp_ref', 0.0))

    robot_description_raw = xacro.process_file(
        robot_description_xacro, mappings=mappings
    ).toxml()
    robot_description = {'robot_description': robot_description_raw}

    if use_mock_hardware_value.lower() == 'true':
        controller_config = os.path.join(pkg_share, 'config', 'controller_manager_mock.yaml')
    else:
        controller_config = os.path.join(pkg_share, 'config', 'controller_manager.yaml')

    foxglove_bridge_launch = os.path.join(
        get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml'
    )

    nodes: List[Node] = [
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            name='controller_manager',
            output='screen',
            parameters=[robot_description, controller_config],
            arguments=['--ros-args', '--log-level', 'rclcpp:=error'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            name='tactile_glove_state_broadcaster_spawner',
            output='screen',
            arguments=[
                'tactile_glove_state_broadcaster',
                '--controller-manager',
                '/controller_manager',
            ],
        ),
        IncludeLaunchDescription(FrontendLaunchDescriptionSource(foxglove_bridge_launch)),
    ]
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'transport',
            default_value='serial',
            description='Backend used to talk to the Tenaci sensor: '
                        '"serial" goes through the EVB MCU over USB-CDC; '
                        '"spi" talks directly to the Tenaci IC over Linux spidev.',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial port of the RAA2S470XEVB tactile-glove board (transport=serial).',
        ),
        DeclareLaunchArgument(
            'spi_device',
            default_value='/dev/spidev1.0',
            description='Linux spidev character device (transport=spi).',
        ),
        DeclareLaunchArgument(
            'spi_speed_hz',
            default_value='7500000',
            description='Maximum SPI clock frequency in Hz (transport=spi).',
        ),
        DeclareLaunchArgument(
            'spi_mode',
            default_value='0',
            description='SPI mode 0..3 (CPOL/CPHA combinations, transport=spi).',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='If true, use mock_components/GenericSystem instead of the real sensor.',
        ),
        DeclareLaunchArgument(
            'glove_calibration_file',
            default_value='',
            description='YAML file with amp_upper_limit and pad_<name>_amp_ref entries. '
                        'Defaults to the shipped amp_refs.default.yaml.',
        ),
        DeclareLaunchArgument(
            'init_sequence_file',
            default_value='',
            description='Path to the RICBox init log (defaults to the shipped ric_box_settings.log).',
        ),
        OpaqueFunction(function=launch_setup),
    ])
