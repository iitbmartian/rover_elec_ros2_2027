#!/usr/bin/env python3
"""
Interactive magnetic-encoder calibration sweep for wheel_node_test_kf_F411
(FL, STM32-EKF test rig) - same UX as
`rover_mobility_review/calibration/mag_bias_sweep.py` (automates
everything except reading the true angle off a protractor), adapted to
this rig's own unit convention (plain degrees throughout - see
harmonics_bias.py's module docstring for why this is a SEPARATE
convention from rover_mobility's raw_mag/LUT pipeline, not reused here).

Each step: jogs the wheel with a small open-loop PWM burst via the REAL
bridge's DriveCommand/drive_command topic (NOT /can/explicit_topic,
which has no subscriber - see wheel_node_test_fixed's track.md "fix #3"
for the full story; this sandbox's drive_command publish was written
correctly from the start, no retrofit needed),
stops, settles, samples+averages the raw AS5600 reading (converted
straight to degrees: raw_deg = raw_count * 360/4096) over a short
window, then prompts for the protractor reading. Logs every
(true_angle_deg, raw_deg_mean, raw_deg_std) point to a JSON-Lines file,
direction-tagged (forward then backward, for the hysteresis check) -
ready for fit_mag_bias_harmonics.py.

IMPORTANT - stop wheel_teleop_node (or at least its /joy input) before
running this: both publish a DriveCommand on the same `drive_command`
topic and will fight each other otherwise. See CALIBRATION.md for the
full step-by-step procedure (physical rig setup, how to read the
protractor consistently, how many steps, etc.) - this is just the tool.

Usage:
    source /opt/ros/humble/setup.bash
    source ~/iitbmartian_hasCANstuff/install/setup.bash   # the REAL can_interfaces
    python3 mag_calibration_sweep.py --out sweep_fl.jsonl --steps 24
"""
import argparse
import json
import statistics
import sys
import time

import rclpy
from rclpy.node import Node

try:
    from can_interfaces.msg import DriveCommand, MobilityDataFL
except ImportError:
    sys.exit(
        'Could not import can_interfaces.msg.{DriveCommand,MobilityDataFL} - source the '
        'REAL can_interfaces (iitbmartian_hasCANstuff, NOT rover_ws\'s) after a colcon '
        'build, same as running wheel_teleop_node itself.'
    )

# can_controller/mobility_can.py's own fixed node order, written out
# literally the same as its `nodes = [arb.FR, arb.FL, arb.BR, arb.BL]`
# (NOT WHEEL_ORDER's order - see wheel_teleop_node.py's own note).
BRIDGE_WHEEL_ORDER = ['FR', 'FL', 'BR', 'BL']
FL_BRIDGE_INDEX = BRIDGE_WHEEL_ORDER.index('FL')
COUNTS_PER_REV = 4096.0


def to_pwm_bytes(pwm):
    pwm_count = max(-127, min(127, int(round(pwm * 127))))
    return int(pwm_count > 0), abs(pwm_count)


def raw_count_to_deg(raw_count):
    return (raw_count % COUNTS_PER_REV) * 360.0 / COUNTS_PER_REV


class MagCalibrationSweepNode(Node):

    def __init__(self, args):
        super().__init__('mag_calibration_sweep')
        self.args = args
        self._latest_raw_deg = None
        self._collecting = False
        self._samples = []
        self.create_subscription(MobilityDataFL, args.encoder_topic, self._on_encoder, 10)
        self.pub_drive_command = self.create_publisher(DriveCommand, args.pwm_topic, 10)

    def _on_encoder(self, msg):
        self._latest_raw_deg = raw_count_to_deg(float(msg.explicit_mag_fl))
        if self._collecting:
            self._samples.append(self._latest_raw_deg)

    def _publish_pwm(self, pwm):
        cmd = DriveCommand()
        cmd.explicit_direction = [False, False, False, False]
        cmd.explicit_pwm = [0, 0, 0, 0]
        cmd.drive_direction = [False, False, False, False]
        cmd.drive_pwm = [0, 0, 0, 0]
        d, m = to_pwm_bytes(pwm)
        cmd.explicit_direction[FL_BRIDGE_INDEX] = bool(d)
        cmd.explicit_pwm[FL_BRIDGE_INDEX] = m
        self.pub_drive_command.publish(cmd)

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while True:
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            rclpy.spin_once(self, timeout_sec=remaining)

    def jog(self, direction):
        self._publish_pwm(direction * self.args.jog_pwm)
        self._spin_for(self.args.jog_duration)
        self._publish_pwm(0.0)
        self._spin_for(self.args.settle_time)

    def sample(self):
        self._samples = []
        self._collecting = True
        self._spin_for(self.args.sample_time)
        self._collecting = False
        if not self._samples:
            raise RuntimeError(
                'No CAN telemetry received during the sample window - check '
                '--encoder-topic and that the real CAN bridge '
                '(can_controller/mobility_can) is actually running.'
            )
        # Wraparound-safe averaging: angles near the 0/360 boundary would
        # otherwise average incorrectly (e.g. 359 and 1 averaging to 180,
        # not 0) - average via the unit-circle mean instead.
        import math
        sin_sum = sum(math.sin(math.radians(a)) for a in self._samples)
        cos_sum = sum(math.cos(math.radians(a)) for a in self._samples)
        mean_deg = math.degrees(math.atan2(sin_sum, cos_sum)) % 360.0
        deviations = [((a - mean_deg + 180) % 360) - 180 for a in self._samples]
        std_deg = statistics.pstdev(deviations) if len(deviations) > 1 else 0.0
        return {'raw_deg_mean': mean_deg, 'raw_deg_std': std_deg, 'raw_deg_n': len(self._samples)}


def prompt_true_angle(node, reading):
    while True:
        raw = input(
            '  Read the protractor and enter the TRUE angle (degrees, 0-360 or signed - '
            'just be consistent), "r" to resample, or "s" to skip this point: '
        ).strip()
        if raw.lower() == 'r':
            reading.update(node.sample())
            print(f"  resampled: raw_deg={reading['raw_deg_mean']:.2f} "
                  f"(std={reading['raw_deg_std']:.2f}, n={reading['raw_deg_n']})")
            continue
        if raw.lower() == 's':
            return None
        try:
            return float(raw)
        except ValueError:
            print('  not a number, try again.')


def run_sweep(node, direction, n_steps, out_fh):
    label = 'forward' if direction > 0 else 'backward'
    for step in range(n_steps):
        node.jog(direction)
        reading = node.sample()
        print(f"\nStep {step + 1}/{n_steps} ({label}): raw_deg={reading['raw_deg_mean']:.2f} "
              f"(std={reading['raw_deg_std']:.2f}, n={reading['raw_deg_n']})")
        true_angle = prompt_true_angle(node, reading)
        if true_angle is None:
            print('  skipped.')
            continue
        record = {
            'direction': 'fwd' if direction > 0 else 'bwd',
            'true_angle_deg': true_angle,
            'timestamp': time.time(),
            **reading,
        }
        out_fh.write(json.dumps(record) + '\n')
        out_fh.flush()


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--encoder-topic', default='encoder_data_FL',
                         help='Real bridge topic for FL raw sensor data (default encoder_data_FL)')
    parser.add_argument('--pwm-topic', default='drive_command',
                         help='DriveCommand topic (default drive_command, the real bridge\'s own)')
    parser.add_argument('--out', required=True, help='Output JSON-Lines file (appended to).')
    parser.add_argument('--steps', type=int, default=24,
                         help='Jog steps per direction (default 24 - see CALIBRATION.md for why '
                              'more than the production tool\'s default 20: the real range is '
                              '~330deg, and the harmonics fit benefits from denser coverage).')
    parser.add_argument('--jog-pwm', type=float, default=0.25, help='PWM magnitude per jog (0-1).')
    parser.add_argument('--jog-duration', type=float, default=0.2, help='Seconds per jog burst.')
    parser.add_argument('--settle-time', type=float, default=0.4, help='Seconds to settle after.')
    parser.add_argument('--sample-time', type=float, default=1.5, help='Seconds to average.')
    return parser


def main():
    args = build_arg_parser().parse_args()
    rclpy.init()
    node = MagCalibrationSweepNode(args)
    print('Calibrating the FL wheel\'s magnetic encoder (wheel_node_test_kf_F411).')
    print('Make sure wheel_teleop_node (or at least its /joy input) is stopped - this tool '
          'drives drive_command directly and will fight it otherwise.')
    input('Press enter once the wheel is at a safe, known starting position '
          '(ideally near one limit switch, to maximize sweep coverage)... ')

    try:
        with open(args.out, 'a') as out_fh:
            print('\n=== FORWARD sweep ===')
            run_sweep(node, +1, args.steps, out_fh)
            print('\n=== BACKWARD sweep (for the hysteresis check) ===')
            run_sweep(node, -1, args.steps, out_fh)
    finally:
        node._publish_pwm(0.0)
        node.destroy_node()
        rclpy.shutdown()

    print(f'\nDone. Wrote points to {args.out}.')
    print(f'Next: python3 fit_mag_bias_harmonics.py {args.out} -o mag_bias_harmonics_fl.yaml')


if __name__ == '__main__':
    main()
