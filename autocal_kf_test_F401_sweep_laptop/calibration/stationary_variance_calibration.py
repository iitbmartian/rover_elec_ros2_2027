#!/usr/bin/env python3
"""
NEW (autocal_kf_test_F411_now, 2026-12-10): "as automatic as possible"
measurement-noise calibration for ALL THREE EKF sensor inputs (mag,
quad, gyro) from a SINGLE stationary session and a SINGLE terminal
command - the multi-sensor extension of mag_noise_logger.py's own
"hold still and log" technique, requested explicitly so the user
doesn't have to run three separate loggers and hand-transcribe three
numbers into three separate `ros2 param set`/debug_cli calls.

Unlike mag_noise_logger.py (report-only, the operator decides what to
do with the number), this ALSO applies the result automatically via
the existing TUNE_EKF mechanism (same `/can/tune_ekf` topic debug_cli.py's
`tune` subcommand and wheel_teleop_node.py's own `tune_ekf_*` params
already use - no new CAN frame, no new message type) - pass --no-apply
to only report, same as mag_noise_logger.py always does.

Reads ONLY from /wheel_kf_state (wheel_teleop_node.py's own existing
telemetry topic - raw_mag_deg/raw_quad_deg/raw_gyro_deg_s, see
STATE_FIELDS there) - no direct CAN/can_interfaces dependency at all,
unlike mag_noise_logger.py/mag_calibration_sweep.py (which read the
real bridge's encoder_data_<id> directly). Requires wheel_teleop_node
to already be running.

Does NOT drive the wheel at all (no DriveCommand published) - purely
passive logging, same as mag_noise_logger.py. Applied R values go
through TUNE_EKF - CHANGED (2026-12-10, later): these now ALSO persist
to flash (debounced ~2s after the last change), same as the zero
reference, PROVIDED a zero reference is already known on the STM32 at
the time (Step 5a in STEPS.md, or a flash warm start) - otherwise they
still take effect immediately but are NOT saved, and reset to the
firmware's EKF_R_*_DEFAULT on the next reboot; re-run this after any
reboot in that case. See track.md for the full persistence design.

Usage:
    source /opt/ros/humble/setup.bash
    source ~/kf_test_f411_now_ws/install/setup.bash   # or wherever this
                                                       # sandbox's ros2_ws is built
    ros2 run wheel_node_test_kf_f411 wheel_teleop_node &   # must already be running
    python3 stationary_variance_calibration.py --duration 10
    # to only measure/report, without touching the live EKF:
    python3 stationary_variance_calibration.py --duration 10 --no-apply
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

try:
    from wheel_node_test_kf_f411.wheel_teleop_node import STATE_FIELDS, COUNTS_PER_REV
except ImportError:
    sys.exit(
        'Could not import wheel_node_test_kf_f411.wheel_teleop_node - source this sandbox\'s '
        'own ros2_ws (colcon build && source install/setup.bash) first.'
    )

from mag_noise_logger import wraparound_mean_std  # same-directory import, see fit_mag_bias_harmonics.py

IDX_RAW_MAG = STATE_FIELDS.index('raw_mag_deg')
IDX_RAW_QUAD = STATE_FIELDS.index('raw_quad_deg')
IDX_RAW_GYRO = STATE_FIELDS.index('raw_gyro_deg_s')

# Same unit conversion mobility_peripherals.h's EKF_RAD_TO_COUNT2 does (deg^2 -> raw-AS5600-count^2,
# and identically for the rate units, deg/s squared -> counts/s squared - both domains share the
# same COUNTS_PER_REV/360 linear scale factor, so one constant covers both).
DEG2_TO_COUNT2 = (COUNTS_PER_REV / 360.0) ** 2

# Mirrors mobility_peripherals.h's TUNE_EKF indices exactly (see its own comment) - only the
# three R_* entries this script ever sends.
TUNE_EKF_INDEX = {'r_mag': 2, 'r_gyro': 3, 'r_quad': 4}


class StationaryVarianceNode(Node):

    def __init__(self):
        super().__init__('stationary_variance_calibration')
        self.mag_samples_deg = []
        self.quad_samples_deg = []
        self.gyro_samples_deg_s = []
        self.timestamps = []
        self.create_subscription(Float32MultiArray, '/wheel_kf_state', self._on_state, 50)
        self.pub_tune_ekf = self.create_publisher(Float32MultiArray, '/can/tune_ekf', 10)

    def _on_state(self, msg):
        d = msg.data
        self.mag_samples_deg.append(d[IDX_RAW_MAG])
        self.quad_samples_deg.append(d[IDX_RAW_QUAD])
        self.gyro_samples_deg_s.append(d[IDX_RAW_GYRO])
        self.timestamps.append(time.time())

    def send_tune(self, param_name, value):
        index = TUNE_EKF_INDEX[param_name]
        self.pub_tune_ekf.publish(Float32MultiArray(data=[float(index), value]))


def plain_variance(samples):
    """Ordinary (non-circular) sample variance - correct for a RATE, which never wraps around
    a revolution the way an absolute angle does."""
    n = len(samples)
    if n < 2:
        return 0.0
    mean = sum(samples) / n
    return sum((s - mean) ** 2 for s in samples) / n


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=10.0,
                         help='Seconds to log for (default 10.0).')
    parser.add_argument('--no-apply', action='store_true',
                         help="Report only - don't send TUNE_EKF (same as mag_noise_logger.py's "
                              'always-report-only behavior).')
    args = parser.parse_args()

    rclpy.init()
    node = StationaryVarianceNode()
    print(f'Logging /wheel_kf_state (mag+quad+gyro together) for {args.duration}s - '
          'hold the wheel COMPLETELY STILL for the whole duration.')

    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0.0, end - time.monotonic()))
    finally:
        pass

    n = len(node.mag_samples_deg)
    if n < 2:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(f'Only {n} sample(s) received on /wheel_kf_state - is wheel_teleop_node running?')

    mag_mean, mag_var_deg2, mag_std, _ = wraparound_mean_std(node.mag_samples_deg)
    quad_mean, quad_var_deg2, quad_std, _ = wraparound_mean_std(node.quad_samples_deg)
    gyro_var_deg2_s2 = plain_variance(node.gyro_samples_deg_s)
    gyro_std = math.sqrt(gyro_var_deg2_s2)

    r_mag = mag_var_deg2 * DEG2_TO_COUNT2
    r_quad = quad_var_deg2 * DEG2_TO_COUNT2
    r_gyro = gyro_var_deg2_s2 * DEG2_TO_COUNT2

    duration_actual = node.timestamps[-1] - node.timestamps[0]
    rate_hz = n / duration_actual if duration_actual > 0 else float('nan')
    print(f'\n--- {n} samples over {duration_actual:.1f}s (~{rate_hz:.1f} Hz) ---')
    print(f'{"sensor":<8}{"mean":>14}{"std":>12}{"variance":>16}{"R (counts^2)":>16}')
    print(f'{"mag":<8}{f"{mag_mean:.3f}deg":>14}{f"{mag_std:.3f}deg":>12}'
          f'{f"{mag_var_deg2:.3f}deg^2":>16}{r_mag:>16.2f}')
    print(f'{"quad":<8}{f"{quad_mean:.3f}deg":>14}{f"{quad_std:.3f}deg":>12}'
          f'{f"{quad_var_deg2:.3f}deg^2":>16}{r_quad:>16.2f}')
    print(f'{"gyro":<8}{"n/a":>14}{f"{gyro_std:.3f}deg/s":>12}'
          f'{f"{gyro_var_deg2_s2:.3f}(deg/s)^2":>16}{r_gyro:>16.2f}')
    print('\n(R values above are what this script sends via TUNE_EKF if NOT run with --no-apply - '
          'compare against EKF_R_MAG_DEFAULT/EKF_R_GYRO_DEFAULT/EKF_R_QUAD_DEFAULT in '
          'mobility_peripherals.h to sanity-check how far off the untuned defaults are.)')

    if not args.no_apply:
        node.send_tune('r_mag', r_mag)
        node.send_tune('r_gyro', r_gyro)
        node.send_tune('r_quad', r_quad)
        rclpy.spin_once(node, timeout_sec=0.2)
        print('\nApplied via TUNE_EKF. If a zero reference is already known on the STM32, this '
              'now also persists to flash (~2s after this script exits) and survives a reset/'
              'power-off. If no zero reference exists yet, this is runtime-only - re-run after '
              'the next reboot.')
    else:
        print('\n--no-apply: NOT sent - reported only.')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
