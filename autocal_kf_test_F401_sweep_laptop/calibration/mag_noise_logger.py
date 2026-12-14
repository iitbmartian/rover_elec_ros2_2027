#!/usr/bin/env python3
"""
Automated magnetic-encoder bias/variance logger - the quick, no-
protractor-needed companion to mag_calibration_sweep.py /
fit_mag_bias_harmonics.py.

Answers the ORIGINAL question this whole bias-correction effort started
from: "take sensor readings and compute their mean, check if the mean
matches the true value (0 bias), and characterize the variance" - for
ONE stationary wheel position at a time (no sweep, no protractor - just
hold the wheel still and log). Useful for:
  - a quick sanity check right after ZERO_CAL (mean should read ~0 if
    the calibration took, i.e. --reference-deg 0, the default)
  - characterizing noise (variance/std) at any particular position,
    to sanity-check the EKF_R_MAG value against the sensor's actual
    measurement noise (R should be in the same ballpark as the
    variance observed here - see CALIBRATION.md)
  - logging the SAME position repeatedly over a session to check for
    drift (temperature, connector wiggle, etc.) - not automated here,
    just run it again and compare reports

Does NOT drive the wheel at all (no DriveCommand published) - purely
passive logging. Run wheel_teleop_node's zero_calibrate first if you want
"mean should read ~0" to be a meaningful check; otherwise the reported
bias is just "mean - --reference-deg", informational either way.

Usage:
    source /opt/ros/humble/setup.bash
    source ~/iitbmartian_hasCANstuff/install/setup.bash   # the REAL can_interfaces
    python3 mag_noise_logger.py --duration 10
    # or, to log a specific number of samples instead of a fixed duration:
    python3 mag_noise_logger.py --n-samples 500
    # to check against a known non-zero true angle instead of 0:
    python3 mag_noise_logger.py --duration 10 --reference-deg 45.0
    # to dump every raw sample for your own offline analysis:
    python3 mag_noise_logger.py --duration 10 --out mag_noise_log.jsonl
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node

try:
    from can_interfaces.msg import MobilityDataFL
except ImportError:
    sys.exit(
        'Could not import can_interfaces.msg.MobilityDataFL - source the REAL can_interfaces '
        '(iitbmartian_hasCANstuff, NOT rover_ws\'s) after a colcon build.'
    )

COUNTS_PER_REV = 4096.0


def raw_count_to_deg(raw_count):
    return (raw_count % COUNTS_PER_REV) * 360.0 / COUNTS_PER_REV


class MagNoiseLoggerNode(Node):

    def __init__(self, args):
        super().__init__('mag_noise_logger')
        self.args = args
        self.samples_deg = []
        self.timestamps = []
        self.create_subscription(MobilityDataFL, args.encoder_topic, self._on_encoder, 50)

    def _on_encoder(self, msg):
        self.samples_deg.append(raw_count_to_deg(float(msg.explicit_mag_fl)))
        self.timestamps.append(time.time())


def wraparound_mean_std(samples_deg):
    """Same technique as mag_calibration_sweep.py's sample() - averaging
    angles directly (e.g. mean of 359 and 1) is wrong near the 0/360
    wrap; go via the unit circle instead."""
    sin_sum = sum(math.sin(math.radians(a)) for a in samples_deg)
    cos_sum = sum(math.cos(math.radians(a)) for a in samples_deg)
    mean_deg = math.degrees(math.atan2(sin_sum, cos_sum)) % 360.0
    deviations = [((a - mean_deg + 180) % 360) - 180 for a in samples_deg]
    n = len(deviations)
    variance = sum(d * d for d in deviations) / n if n > 1 else 0.0
    std = math.sqrt(variance)
    return mean_deg, variance, std, deviations


def signed_bias_deg(mean_deg, reference_deg):
    """Wrapped signed (mean - reference) - e.g. mean=359, reference=0
    should report -1, not +359."""
    return ((mean_deg - reference_deg + 180) % 360) - 180


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--encoder-topic', default='encoder_data_FL',
                         help='Real bridge topic for FL raw sensor data (default encoder_data_FL)')
    parser.add_argument('--duration', type=float, default=None,
                         help='Seconds to log for (mutually exclusive with --n-samples).')
    parser.add_argument('--n-samples', type=int, default=None,
                         help='Number of samples to log (mutually exclusive with --duration).')
    parser.add_argument('--reference-deg', type=float, default=0.0,
                         help='The angle this position is supposed to be (default 0.0 - run '
                              'zero_calibrate first for this default to mean anything).')
    parser.add_argument('--out', default=None,
                         help='Optional JSON-Lines file to dump every raw sample to.')
    args = parser.parse_args()

    if args.duration is None and args.n_samples is None:
        args.duration = 10.0  # a sensible default if neither was given
    if args.duration is not None and args.n_samples is not None:
        sys.exit('--duration and --n-samples are mutually exclusive - pick one.')

    rclpy.init()
    node = MagNoiseLoggerNode(args)
    print(f'Logging raw magnetic encoder data on {args.encoder_topic} - '
          'hold the wheel COMPLETELY STILL for the duration of this run.')

    try:
        if args.duration is not None:
            print(f'Logging for {args.duration}s...')
            end = time.monotonic() + args.duration
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=max(0.0, end - time.monotonic()))
        else:
            print(f'Logging until {args.n_samples} samples are collected...')
            while len(node.samples_deg) < args.n_samples:
                rclpy.spin_once(node, timeout_sec=1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    n = len(node.samples_deg)
    if n < 2:
        sys.exit(f'Only {n} sample(s) received - check --encoder-topic and that the real CAN '
                 'bridge (can_controller/mobility_can) is actually running.')

    mean_deg, variance, std, deviations = wraparound_mean_std(node.samples_deg)
    bias = signed_bias_deg(mean_deg, args.reference_deg)
    rate_hz = n / (node.timestamps[-1] - node.timestamps[0]) if node.timestamps[-1] != node.timestamps[0] else float('nan')

    print(f'\n--- {n} samples over {node.timestamps[-1] - node.timestamps[0]:.1f}s '
          f'(~{rate_hz:.1f} Hz) ---')
    print(f'mean reading:        {mean_deg:.4f} deg')
    print(f'reference (true):    {args.reference_deg:.4f} deg')
    print(f'BIAS (mean - ref):   {bias:+.4f} deg'
          + ('  <-- run zero_calibrate if this is large and reference_deg=0' if abs(bias) > 1.0
             and args.reference_deg == 0.0 else ''))
    print(f'std deviation:       {std:.4f} deg')
    print(f'VARIANCE:            {variance:.4f} deg^2')
    print(f'min/max deviation:   {min(deviations):+.4f} / {max(deviations):+.4f} deg (from mean)')
    print('\nFor EKF_R_MAG sanity-checking: R should be in the same ballpark as the variance '
          'above (converted to EKF_COUNTS_PER_REV^2 units - see mobility_peripherals.h\'s '
          'EKF_RAD_TO_COUNT2). A measured R wildly smaller than this variance means the filter '
          'trusts the sensor more than its actual noise warrants.')

    if args.out:
        with open(args.out, 'w') as f:
            for t, a in zip(node.timestamps, node.samples_deg):
                f.write(json.dumps({'timestamp': t, 'raw_deg': a}) + '\n')
        print(f'\nWrote {n} raw samples to {args.out}')


if __name__ == '__main__':
    main()
