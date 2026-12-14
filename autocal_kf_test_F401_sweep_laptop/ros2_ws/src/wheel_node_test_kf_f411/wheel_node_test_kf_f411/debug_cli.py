"""
debug_cli.py - direct, no-node-running-required debugging tools for
wheel_node_test_kf_f411. Talks to the SAME topics wheel_teleop_node.py
itself uses (drive_command, /can/zero_cal, /can/harmonics_sweep_ctrl,
/can/tune_ekf, encoder_data_<id>, ls_<id>, /can/fused_data, /can/imu_diag,
/can/set_wheel_id) - does NOT need wheel_teleop_node running at all for
any of these (fused_data_can_bridge.py must be running, though - it's
the thing that actually owns the raw CAN socket).

wheel_node_test_kf_f411 has no control loop to bypass (there's no PID,
no IK, no target - just joystick->pwm teleop and the STM32's own EKF
running independently), so these subcommands are less about isolating
a control bug and more about raw sensor/actuator diagnostics
standalone, without a joystick plugged in at all:

  1. `monitor` while physically rotating the wheel BY HAND (motor
     unpowered/uncommanded) - confirms raw mag/quad/gyro/accel
     telemetry and the EKF's fused estimate are all actually arriving
     and changing, with no ROS joystick driver needed.
  2. `pwm --value 0.3 --hold 2` (then negative, then `--random`) - drive
     the wheel directly without a joystick.
  3. `tune --param r_mag --value 0.5` / `--param mag_trust --value 0` -
     live EKF Q/R and sensor-trust-to-zero, standalone.
  4. `zero` - re-zero without `ros2 param set`.
  5. `axis --axis y` - change which IMU gyro axis feeds the EKF
     (ported from wheel_node_test_kf_F401).
  6. `wheel --id FR` - change this board's wheel identity at runtime
     (ported from wheel_node_test_kf_F401). Use `--wheel` (global,
     before the subcommand) to tell THIS cli which wheel it's currently
     talking to, same as wheel_teleop_node's own `wheel_id` param.

Usage:
    ros2 run wheel_node_test_kf_f411 debug_cli monitor
    ros2 run wheel_node_test_kf_f411 debug_cli pwm --value 0.3 --hold 2
    ros2 run wheel_node_test_kf_f411 debug_cli pwm --random --hold 2
    ros2 run wheel_node_test_kf_f411 debug_cli zero
    ros2 run wheel_node_test_kf_f411 debug_cli tune --param r_mag --value 0.5
    ros2 run wheel_node_test_kf_f411 debug_cli axis --axis y
    ros2 run wheel_node_test_kf_f411 debug_cli --wheel FL wheel --id FR
"""
import argparse
import random
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, Float32MultiArray, Int8MultiArray, Int32

from wheel_node_test_kf_f411_interfaces.msg import FusedDataFL, ImuDiagFL
from can_interfaces.msg import DriveCommand, MobilityDataFL

# Must match wheel_teleop_node.py's own BRIDGE_WHEEL_ORDER/WHEEL_NAME_TO_ID
# and TUNE_EKF_INDEX exactly - this tool talks to the same real bridge.
BRIDGE_WHEEL_ORDER = ['FR', 'FL', 'BR', 'BL']
WHEEL_NAME_TO_ID = {'FR': 1, 'FL': 2, 'BR': 3, 'BL': 4}
# 5/6/7 are "decrease confidence to 0" (nonzero=trusted, 0.0=untrusted).
# 8/9 (ported from wheel_node_test_kf_F401) = gyro_axis_select, gyro_accel_alpha.
TUNE_EKF_INDEX = {
    'q_theta': 0, 'q_omega': 1, 'r_mag': 2, 'r_gyro': 3, 'r_quad': 4,
    'mag_trust': 5, 'gyro_trust': 6, 'quad_trust': 7,
    'gyro_axis_select': 8, 'gyro_accel_alpha': 9,
}
AXIS_NAME_TO_INDEX = {'x': 0, 'y': 1, 'z': 2}


def _wrap_deg(x):
    """Wrap to [-180, 180) for display - identical to wheel_teleop_node.py's
    own _wrap_deg()/live_wheel_plot.py's _wrap_signed_deg(), restated here
    rather than imported, same as those modules (2026-12-07)."""
    return ((x + 180.0) % 360.0) - 180.0


def _to_pwm_bytes(pwm):
    """Identical to wheel_teleop_node.py's own."""
    pwm_count = max(-127, min(127, int(round(pwm * 127))))
    return int(pwm_count > 0), abs(pwm_count)


class DebugCliNode(Node):

    def __init__(self, wheel_id):
        super().__init__('wheel_debug_cli')
        self.wheel_id = wheel_id
        self.bridge_index = BRIDGE_WHEEL_ORDER.index(wheel_id)

        self.pub_drive_command = self.create_publisher(DriveCommand, 'drive_command', 10)
        self.pub_zero_cal = self.create_publisher(Empty, '/can/zero_cal', 10)
        self.pub_harmonics_sweep = self.create_publisher(Int32, '/can/harmonics_sweep_ctrl', 10)  # NEW
        self.pub_tune_ekf = self.create_publisher(Float32MultiArray, '/can/tune_ekf', 10)
        self.pub_set_wheel_id = self.create_publisher(Int32, '/can/set_wheel_id', 10)  # NEW
        self.create_subscription(
            MobilityDataFL, f'encoder_data_{wheel_id}', self._on_encoder, 10)
        self.create_subscription(
            Int8MultiArray, f'ls_{wheel_id.lower()}', self._on_limit_switch, 10)
        self.create_subscription(FusedDataFL, '/can/fused_data', self._on_fused, 10)
        self.create_subscription(ImuDiagFL, '/can/imu_diag', self._on_imu_diag, 10)  # NEW

    def _on_encoder(self, msg):
        print(f'[encoder_data_{self.wheel_id}] mag={msg.explicit_mag_fl}  quad={msg.explicit_quad_fl}')

    def _on_limit_switch(self, msg):
        print(f'[ls_{self.wheel_id.lower()}]           left={msg.data[0]}  right={msg.data[1]}')

    def _on_fused(self, msg):
        # theta is a position - wrapped to [-180, 180) for display (2026-12-07,
        # see _wrap_deg's own comment). omega/raw_gyro are rates, not angles -
        # nothing to wrap.
        theta_deg = _wrap_deg(msg.fused_theta_fl * 360.0 / 4096.0)
        omega_deg_s = msg.fused_omega_fl * 360.0 / 4096.0
        raw_gyro_deg_s = msg.raw_gyro_fl * 360.0 / 4096.0
        print(f'[fused_data]      theta={theta_deg:+7.2f}deg  omega={omega_deg_s:+7.2f}deg/s  '
              f'raw_gyro={raw_gyro_deg_s:+7.2f}deg/s  as_ok={msg.as_ok_fl}  bno_ok={msg.bno_ok_fl}')

    def _on_imu_diag(self, msg):
        # NEW (ported from wheel_node_test_kf_F401)
        fused_rate_deg_s = msg.fused_rate_fl * 360.0 / 4096.0
        print(f'[imu_diag]        accel_a={msg.accel_axis_a_fl:+6d}  accel_b={msg.accel_axis_b_fl:+6d}  '
              f'fused_rate={fused_rate_deg_s:+7.2f}deg/s')

    def publish_pwm(self, pwm):
        direction, magnitude = _to_pwm_bytes(pwm)
        cmd = DriveCommand()
        cmd.explicit_direction = [False, False, False, False]
        cmd.explicit_pwm = [0, 0, 0, 0]
        cmd.drive_direction = [False, False, False, False]
        cmd.drive_pwm = [0, 0, 0, 0]
        cmd.explicit_direction[self.bridge_index] = bool(direction)
        cmd.explicit_pwm[self.bridge_index] = magnitude
        self.pub_drive_command.publish(cmd)

    def send_zero_cal(self):
        self.pub_zero_cal.publish(Empty())

    def send_harmonics_sweep_ctrl(self, cmd):
        self.pub_harmonics_sweep.publish(Int32(data=0 if cmd == 'start' else 1))

    def send_tune(self, param_name, value):
        index = TUNE_EKF_INDEX[param_name]
        self.pub_tune_ekf.publish(Float32MultiArray(data=[float(index), value]))

    def send_axis(self, axis_name):
        # NEW (ported from wheel_node_test_kf_F401):
        # just TUNE_EKF index 8 under a friendlier name.
        self.send_tune('gyro_axis_select', float(AXIS_NAME_TO_INDEX[axis_name]))

    def send_wheel_id(self, new_id):
        # NEW (ported from wheel_node_test_kf_F401)
        self.pub_set_wheel_id.publish(Int32(data=WHEEL_NAME_TO_ID[new_id]))


def cmd_pwm(node, args):
    if args.random:
        pwm = random.uniform(-1.0, 1.0)
    elif args.value is not None:
        pwm = args.value
    else:
        sys.exit('pwm: specify --value <float, -1..1> or --random')
    pwm = max(-1.0, min(1.0, pwm))
    print(f'Sending pwm={pwm:+.3f} for {args.hold}s (repeating at 20Hz - the STM32 stops the '
          f'motor if no command arrives for 200ms, CMD_TTL_MS, so a single one-shot publish '
          f'would only move the wheel for a fraction of a second).')
    end = time.monotonic() + args.hold
    while time.monotonic() < end:
        node.publish_pwm(pwm)
        rclpy.spin_once(node, timeout_sec=0.05)
    node.publish_pwm(0.0)
    print('Stopped (sent pwm=0.0). Did the wheel move? Check `monitor` or live_wheel_plot '
          'for whether fused_theta/mag actually changed.')


def cmd_monitor(node, _args):
    print(f'Listening on encoder_data_{node.wheel_id}, ls_{node.wheel_id.lower()}, '
          f'/can/fused_data, /can/imu_diag - Ctrl-C to stop.')
    print('Try rotating the wheel BY HAND now (motor unpowered/uncommanded) and watch for '
          'mag/fused_theta to change - if they DON\'T, the problem is upstream of the motor '
          '(sensor/wiring/CAN-decode), not a control-loop or motor-driver issue.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


def cmd_zero(node, args):
    node.send_zero_cal()
    rclpy.spin_once(node, timeout_sec=0.2)
    print('Sent ZERO_CAL.')


def cmd_harmonics(node, args):
    node.send_harmonics_sweep_ctrl(args.cmd)
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Sent HARMONICS_SWEEP_CTRL ({args.cmd}).')


def cmd_tune(node, args):
    node.send_tune(args.param, args.value)
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Sent TUNE_EKF {args.param} = {args.value}')


def cmd_axis(node, args):
    # NEW (ported from wheel_node_test_kf_F401)
    node.send_axis(args.axis)
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Sent TUNE_EKF gyro_axis_select = {AXIS_NAME_TO_INDEX[args.axis]} ({args.axis.upper()})')


def cmd_wheel(node, args):
    # NEW (ported from wheel_node_test_kf_F401)
    node.send_wheel_id(args.id)
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Sent SET_WHEEL_ID = {WHEEL_NAME_TO_ID[args.id]} ({args.id}). '
          f'Remember fused_data_can_bridge.py and wheel_teleop_node also need their own '
          f'wheel_id updated to match (ros2 param set /fused_data_can_bridge wheel_id {args.id}, '
          f'ros2 param set /wheel_teleop_node wheel_id {args.id}) - this command only '
          f'retargets the BOARD, not any other node.')


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--wheel', default='FL', choices=BRIDGE_WHEEL_ORDER,
                         help='which wheel this cli instance talks to (default FL)')
    sub = parser.add_subparsers(dest='subcommand', required=True)

    p_pwm = sub.add_parser('pwm', help='send an open-loop PWM directly (bypasses the teleop control entirely)')
    p_pwm.add_argument('--value', type=float, default=None, help='PWM in [-1, 1]')
    p_pwm.add_argument('--random', action='store_true', help='pick a random PWM in [-1, 1]')
    p_pwm.add_argument('--hold', type=float, default=2.0, help='seconds to hold (default 2.0)')
    p_pwm.set_defaults(func=cmd_pwm)

    p_monitor = sub.add_parser('monitor', help='print raw sensor/fused/imu-diag data live')
    p_monitor.set_defaults(func=cmd_monitor)

    p_zero = sub.add_parser('zero', help='send ZERO_CAL directly')
    p_zero.set_defaults(func=cmd_zero)

    p_harmonics = sub.add_parser('harmonics', help='start/stop the manual harmonics-bias sweep directly')
    p_harmonics.add_argument('cmd', choices=['start', 'stop'])
    p_harmonics.set_defaults(func=cmd_harmonics)

    p_tune = sub.add_parser('tune', help='send TUNE_EKF directly, no reflash needed')
    p_tune.add_argument('--param', required=True, choices=list(TUNE_EKF_INDEX))
    p_tune.add_argument('--value', type=float, required=True)
    p_tune.set_defaults(func=cmd_tune)

    p_axis = sub.add_parser('axis', help='change which IMU gyro axis feeds the EKF (NEW)')
    p_axis.add_argument('--axis', required=True, choices=list(AXIS_NAME_TO_INDEX))
    p_axis.set_defaults(func=cmd_axis)

    p_wheel = sub.add_parser('wheel', help="change this board's wheel identity at runtime (NEW)")
    p_wheel.add_argument('--id', required=True, choices=BRIDGE_WHEEL_ORDER)
    p_wheel.set_defaults(func=cmd_wheel)

    return parser


def main(args=None):
    argv = sys.argv if args is None else args
    rclpy.init(args=argv)
    cli_args = remove_ros_args(args=argv)[1:]  # [1:] drops the program name, same as sys.argv[1:]
    parsed = build_arg_parser().parse_args(cli_args)

    node = DebugCliNode(parsed.wheel)
    try:
        parsed.func(node, parsed)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
