#!/usr/bin/env python3
# ********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
# ********************************************************************************************************************

"""
Tactile glove AMP_REF calibration utility.

Subscribes to the `state_interfaces_broadcaster` outputs:
  - <prefix>/names   (control_msgs/msg/KeyValues or control_msgs/msg/InterfaceValue names, transient local)
  - <prefix>/values  (control_msgs/msg/InterfaceValue / Float64Values)

Records the per-pad amplitude readings over a configurable window and writes a
YAML file suitable for the launch argument `glove_calibration_file:=<path>`.

Typical use:

  # Leave the glove in its rest state (no contact) for the whole recording.
  ros2 run ssc_tactile_glove_bringup ssc_tactile_glove_calibrate.py \
      --duration 10 --output ~/my_glove_calibration.yaml

The recorded reference is the mean resting amplitude plus a small guard band
(safety margin) so that any real pressure reliably exceeds the reference.
"""

import argparse
import os
import sys
import time
from typing import Dict, List, Optional

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

PAD_NAMES = ['pinky', 'ring', 'middle', 'index', 'thumb', 'palm', 'aux']


def _import_message_types():
    """Import broadcaster message types with best-effort fallback for version skew."""
    try:
        from control_msgs.msg import InterfaceValue as ValuesMsg  # noqa: F401
    except ImportError:
        ValuesMsg = None
    try:
        from control_msgs.msg import KeyValues as NamesMsg  # noqa: F401
    except ImportError:
        NamesMsg = None

    # state_interfaces_broadcaster (6.2+) publishes control_msgs/Float64Values for
    # values and control_msgs/Keys for names. Try those first.
    try:
        from control_msgs.msg import Float64Values as _Values
        ValuesMsg = _Values
    except ImportError:
        pass
    try:
        from control_msgs.msg import Keys as _Keys
        NamesMsg = _Keys
    except ImportError:
        pass

    if ValuesMsg is None or NamesMsg is None:
        raise ImportError(
            'Could not import control_msgs message types for state_interfaces_broadcaster. '
            'Ensure ros2_controllers >= 6.2.0 is installed.'
        )
    return NamesMsg, ValuesMsg


class AmpRefCalibrator(Node):
    def __init__(self, topic_prefix: str, duration: float, margin: float):
        super().__init__('ssc_tactile_glove_calibrator')
        self._duration = duration
        self._margin = margin
        self._names: List[str] = []
        self._samples: Dict[str, List[float]] = {f'pad_{p}': [] for p in PAD_NAMES}
        self._start_time: Optional[float] = None

        NamesMsg, ValuesMsg = _import_message_types()

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.create_subscription(
            NamesMsg, f'{topic_prefix}/names', self._names_cb, latched_qos
        )
        self.create_subscription(
            ValuesMsg, f'{topic_prefix}/values', self._values_cb, 50
        )
        self.get_logger().info(
            f'Recording amplitude samples from "{topic_prefix}/values" for {duration:.1f}s...'
        )

    def _names_cb(self, msg) -> None:
        # control_msgs/Keys exposes `.keys`; KeyValues exposes `.names`.
        self._names = list(getattr(msg, 'keys', getattr(msg, 'names', [])))
        self.get_logger().info(f'Received {len(self._names)} interface names.')

    def _values_cb(self, msg) -> None:
        if not self._names:
            return
        values = list(getattr(msg, 'values', []))
        if len(values) != len(self._names):
            return

        if self._start_time is None:
            self._start_time = time.monotonic()

        for name, value in zip(self._names, values):
            # Accept names like "pad_pinky/amplitude" or "<prefix>pad_pinky/amplitude".
            if '/amplitude' not in name:
                continue
            base = name.split('/amplitude', 1)[0]
            for pad in PAD_NAMES:
                if base.endswith(f'pad_{pad}'):
                    self._samples[f'pad_{pad}'].append(float(value))
                    break

    def elapsed(self) -> float:
        return 0.0 if self._start_time is None else time.monotonic() - self._start_time

    def finished(self) -> bool:
        return self._start_time is not None and self.elapsed() >= self._duration

    def summarise(self) -> Dict[str, float]:
        refs: Dict[str, float] = {}
        for pad in PAD_NAMES:
            samples = self._samples[f'pad_{pad}']
            if not samples:
                self.get_logger().warn(f'No samples captured for pad_{pad}; using 0.')
                refs[f'pad_{pad}_amp_ref'] = 0.0
                continue
            mean_val = sum(samples) / len(samples)
            max_val = max(samples)
            # Reference = max resting amplitude + margin.
            refs[f'pad_{pad}_amp_ref'] = round(max_val + self._margin, 1)
            self.get_logger().info(
                f'pad_{pad}: n={len(samples)}, mean={mean_val:.1f}, '
                f'max={max_val:.1f}, amp_ref={refs[f"pad_{pad}_amp_ref"]:.1f}'
            )
        return refs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=10.0,
                        help='Seconds to record (keep glove in rest state).')
    parser.add_argument('--margin', type=float, default=50.0,
                        help='Guard band added to max resting amplitude.')
    parser.add_argument('--amp-upper-limit', type=float, default=10000.0,
                        help='Upper amplitude limit written to the output YAML.')
    parser.add_argument('--topic-prefix', type=str, default='/tactile_glove_state_broadcaster',
                        help='Broadcaster topic prefix.')
    parser.add_argument('--output', type=str,
                        default=os.path.expanduser('~/ssc_tactile_glove_calibration.yaml'),
                        help='Output YAML path.')
    args = parser.parse_args(argv)

    rclpy.init()
    node = AmpRefCalibrator(args.topic_prefix, args.duration, args.margin)

    try:
        while rclpy.ok() and not node.finished():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    refs = node.summarise()
    output = {'amp_upper_limit': float(args.amp_upper_limit), **refs}

    try:
        with open(args.output, 'w') as f:
            yaml.safe_dump(output, f, sort_keys=False)
        node.get_logger().info(f'Wrote AMP_REF calibration to {args.output}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1:])
