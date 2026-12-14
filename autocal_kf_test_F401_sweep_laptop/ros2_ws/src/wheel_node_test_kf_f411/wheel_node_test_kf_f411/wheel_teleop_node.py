"""
wheel_teleop_node.py - wheel_node_test_kf_f411: a MUCH simpler sibling
of wheel_node_test_fixed, built for exactly one purpose - testing the
STM32-side Kalman filter itself, in isolation, with nothing else in the
loop to confound the picture.

"All that should exist is me, the kf, and the wheel" (verbatim from the
request this package was built for):
    - Joystick -> directly mapped to a motor PWM. NO IK (no VroomVroom -
      that's swerve geometry, irrelevant to testing one wheel's own
      sensor fusion), NO target angle, NO error, NO PID, NO bang-bang.
      Just `pwm = joystick_axis * pwm_scale`, published straight to the
      real bridge's `drive_command` - a human driving the wheel
      open-loop, by hand, while the KF watches.
    - The STM32's EKF runs exactly as it does in wheel_node_test_fixed
      (same firmware family, same TUNE_EKF/trust-to-zero mechanism) -
      this node only ever OBSERVES its output, never closes a loop
      around it.
    - Every raw/fused/diagnostic value this rig can get its hands on is
      cached and republished on one topic (`/wheel_kf_state`) for
      `live_wheel_plot.py` to plot.

NEW (ported from wheel_node_test_kf_F401):
gyro+accelerometer complementary-filter fusion for the rate
measurement (TUNE_EKF indices 8/9: gyro_axis_select, gyro_accel_alpha),
and runtime wheel-identity switching (`wheel_id` param) - re-subscribes
this node's own encoder/limit-switch topics AND re-targets the
drive_command bridge index AND tells fused_data_can_bridge.py (which
owns the raw CAN socket) to retarget too, all together, on change.

Zero-reference calibration (`zero_calibrate`), live EKF tuning
(`tune_ekf_*` - Q/R, trust-to-zero, axis, alpha), and the optional
harmonics bias correction (`mag_bias_harmonics_path`) are ALL kept.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Empty, Float32MultiArray, Int8MultiArray, Int32
from sensor_msgs.msg import Joy

from wheel_node_test_kf_f411_interfaces.msg import FusedDataFL, ImuDiagFL
from can_interfaces.msg import DriveCommand, MobilityDataFL

# AS5600's native 12-bit range - the on-chip EKF's unit space. Every
# angle this node works with is in THIS space throughout.
COUNTS_PER_REV = 4096.0

# NEW (2026-12-07): the steering motor's own TIM3 quadrature encoder -
# same constant/derivation as the firmware's EKF_QUAD_COUNTS_PER_REV
# (28 CPR at the motor shaft, x4 quad decode, through the motor's own
# INTERNAL 19.2:1 gearbox to the motor's output shaft, then a SEPARATE,
# EXTERNAL 30:1 reduction - steering linkage/gear, outside the motor -
# to the actual WHEEL/output-steering shaft. The two gear stages are in
# series, so they multiply: 28 * 19.2 * 30 = 16128 counts per WHEEL
# revolution. CHANGED 2026-12-08, twice: first wrongly replaced the
# internal 19.2:1 with the external 30:1 as if they were alternatives
# (537.6 -> 840) - corrected to COMPOUND them instead (840 -> 16128),
# since they're two gear stages in series, not two measurements of the
# same one). Used ONLY to convert the raw TIM3 tick count into a
# degrees-per-revolution value for display/logging - see _on_encoder()
# below. Not the EKF's own zero reference (that's firmware-internal,
# ekf_quad_zero_offset) - same "raw sensor telemetry, no bias/offset
# correction applied" convention as raw_mag_deg.
QUAD_COUNTS_PER_REV = 16128.0

# can_controller/mobility_can.py's OWN fixed node order, written out
# literally the same as its `nodes = [arb.FR, arb.FL, arb.BR, arb.BL]` -
# what actually matters for the outgoing DriveCommand.
BRIDGE_WHEEL_ORDER = ['FR', 'FL', 'BR', 'BL']
# Must match mobility_peripherals.h's node ids exactly (see fused_data_can_bridge.py's own copy).
WHEEL_NAME_TO_ID = {'FR': 1, 'FL': 2, 'BR': 3, 'BL': 4}

# TUNE_EKF's param_index byte - must match mobility_peripherals.c's
# ekf_tune() switch exactly. 5/6/7 are "decrease confidence to 0" for a
# given sensor (nonzero=trusted, 0.0=untrusted). NEW (ported from F411):
# 8=gyro_axis_select (0=X,1=Y,2=Z), 9=gyro_accel_alpha.
TUNE_EKF_INDEX = {
    'q_theta': 0, 'q_omega': 1, 'r_mag': 2, 'r_gyro': 3, 'r_quad': 4,
    'mag_trust': 5, 'gyro_trust': 6, 'quad_trust': 7,
    'gyro_axis_select': 8, 'gyro_accel_alpha': 9,
}


def _wrap_deg(x):
    """Wrap to [-180, 180)."""
    return ((x + 180.0) % 360.0) - 180.0


def _predict_harmonics_bias_deg(theta_deg, coeffs):
    """Evaluates a fitted calibration/fit_mag_bias_harmonics.py
    coefficients dict ({'order', 'a0', 'a': [...], 'b': [...]}) at
    theta_deg - restated here (not sys.path-imported) since
    calibration/ lives outside ros2_ws."""
    theta_rad = math.radians(theta_deg)
    total = coeffs['a0']
    for k in range(1, coeffs['order'] + 1):
        total += coeffs['a'][k - 1] * math.cos(k * theta_rad)
        total += coeffs['b'][k - 1] * math.sin(k * theta_rad)
    return total


def _to_pwm_bytes(pwm):
    """(direction(0/1), magnitude(0-127)) - same convention as
    rover_mobility's own _to_pwm_bytes."""
    pwm_count = max(-127, min(127, int(round(pwm * 127))))
    return int(pwm_count > 0), abs(pwm_count)


# /wheel_kf_state's field layout (Float32MultiArray.data) - "all data
# possible should be logged", one array, clearly indexed:
STATE_FIELDS = [
    'commanded_pwm',            # 0 - what THIS node is actually sending right now
    'raw_mag_deg',              # 1 - AS5600, via the real bridge's encoder_data_<id> (~2Hz)
    'raw_quad_deg',             # 2 - TIM3 quadrature, via the same real-bridge message (~2Hz) -
                                 # converted from raw ticks using QUAD_COUNTS_PER_REV, same
                                 # "raw sensor telemetry, no bias/offset correction" convention as [1]
    'raw_gyro_deg_s',           # 3 - BNO055, pre-fusion, SELECTED axis, via FUSED_DATA (~100Hz)
    'fused_theta_deg_raw',      # 4 - STM32 EKF's theta estimate, BEFORE any rpi5-side harmonics correction
    'fused_theta_deg_corrected',  # 5 - same, AFTER harmonics correction (identical to [4] if disabled)
    'fused_omega_deg_s',        # 6 - STM32 EKF's omega estimate (fed by the gyro+accel fused rate)
    'as_ok',                    # 7 - AS5600 health (1.0/0.0)
    'bno_ok',                   # 8 - BNO055 health (1.0/0.0)
    'ls_left',                  # 9 - limit switch, left (1.0/0.0)
    'ls_right',                 # 10 - limit switch, right (1.0/0.0)
    # NEW (ported from wheel_node_test_kf_F401):
    'accel_axis_a_raw',         # 11 - one of the 2 accel axes used for the complementary filter's tilt
    'accel_axis_b_raw',         # 12 - the other accel axis used for the tilt computation
    'fused_rate_deg_s',         # 13 - gyro+accel complementary-filtered rate (what feeds ekf_update_gyro())
]


class WheelTeleopNode(Node):

    def __init__(self):
        super().__init__('wheel_teleop_node')

        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('dt', 0.01)
        self.declare_parameter('joy_axis', 0)
        self.declare_parameter('joy_deadzone', 0.05)
        self.declare_parameter('pwm_scale', 1.0)

        # Zero-reference calibration trigger - set true to send ZERO_CAL
        # (operator must be physically at the "front"/zero position
        # first - see ekf_zero_calibrate()'s own comment in
        # mobility_peripherals.c); self-resets to false once sent.
        # CHANGED (autocal_kf_test_F411_now, 2026-12-09, reverted
        # 2026-12-10): briefly a STRING param carrying an 'l'/'r'
        # orientation byte - removed again, the limit switches are now a
        # fixed, symmetric +-135 degrees from zero for every wheel, so
        # there's nothing left to distinguish - see track.md.
        self.declare_parameter('zero_calibrate', False)

        # NEW (autocal_kf_test_F411_now, 2026-12-09): harmonics-bias sweep
        # control - set to 'start' (before manually jogging the wheel
        # through its full mechanical range via joystick) or 'stop'
        # (once that jog is done) - see HARMONICS_SWEEP_CTRL's own
        # comment in mobility_peripherals.h. Self-resets to '' once sent.
        self.declare_parameter('harmonics_sweep', '')

        # Live EKF tuning (Q/R + per-sensor trust-to-zero + axis/alpha).
        for name in TUNE_EKF_INDEX:
            self.declare_parameter(f'tune_ekf_{name}', float('nan'))
        self.pub_tune_ekf = self.create_publisher(Float32MultiArray, '/can/tune_ekf', 10)

        # NEW (ported from wheel_node_test_kf_F401):
        # runtime wheel-identity - see this module's own docstring.
        self.declare_parameter('wheel_id', 'FL')

        # Optional harmonics bias correction - see _load_harmonics().
        self.declare_parameter('mag_bias_harmonics_path', '')
        self._harmonics_coeffs = self._load_harmonics(
            self.get_parameter('mag_bias_harmonics_path').value)

        self.joy_topic = self.get_parameter('joy_topic').value
        self.dt = self.get_parameter('dt').value

        self.add_on_set_parameters_callback(self._on_set_parameters)

        # Cached latest values - ALL of them republished verbatim on
        # /wheel_kf_state every tick, see STATE_FIELDS above. None of
        # these feed any control math - there is none.
        self._commanded_pwm = 0.0
        self._raw_mag_deg = float('nan')
        self._raw_quad_deg = float('nan')
        self._raw_gyro_deg_s = float('nan')
        self._fused_theta_deg_raw = float('nan')
        self._fused_theta_deg_corrected = float('nan')
        self._fused_omega_deg_s = float('nan')
        self._as_ok = False
        self._bno_ok = False
        self._prev_ls = [0, 0]
        self._pending_zero = False
        self._pending_harmonics_cmd = None      # NEW (autocal_kf_test_F411_now) - 'start'/'stop'/None
        self._accel_axis_a_raw = float('nan')
        self._accel_axis_b_raw = float('nan')
        self._fused_rate_deg_s = float('nan')

        self._current_wheel_id = self.get_parameter('wheel_id').value
        self._bridge_index = BRIDGE_WHEEL_ORDER.index(self._current_wheel_id)

        self.create_subscription(Joy, self.joy_topic, self._on_joy, 10)
        self.create_subscription(FusedDataFL, '/can/fused_data', self._on_fused, 10)
        self.create_subscription(ImuDiagFL, '/can/imu_diag', self._on_imu_diag, 10)  # NEW

        self.pub_drive_command = self.create_publisher(DriveCommand, 'drive_command', 10)
        self.pub_zero_cal = self.create_publisher(Empty, '/can/zero_cal', 10)
        self.pub_harmonics_sweep = self.create_publisher(Int32, '/can/harmonics_sweep_ctrl', 10)  # NEW
        self.pub_set_wheel_id = self.create_publisher(Int32, '/can/set_wheel_id', 10)  # NEW
        self.pub_state = self.create_publisher(Float32MultiArray, '/wheel_kf_state', 10)

        self._encoder_sub = None
        self._limit_switch_sub = None
        self._resubscribe_wheel_topics(self._current_wheel_id)

        self._tick = 0
        self.create_timer(self.dt, self.loop)

        self.get_logger().info(
            f'wheel_teleop_node started: joy_topic={self.joy_topic}, dt={self.dt}, '
            f'joy_axis={self.get_parameter("joy_axis").value}, '
            f'pwm_scale={self.get_parameter("pwm_scale").value}, '
            f'wheel_id={self._current_wheel_id} - '
            f'NO IK, NO PID - pure joystick->pwm teleop for KF observation only.'
        )

    # ─────────────────────────────────────────────────────────────────────
    def _load_harmonics(self, path):
        """Loads a calibration/fit_mag_bias_harmonics.py output YAML, or
        None if path is '' (disabled)."""
        if not path:
            return None
        import yaml
        with open(path) as f:
            data = yaml.safe_load(f)
        for key in ('order', 'a0', 'a', 'b'):
            if key not in data:
                raise ValueError(f"mag_bias_harmonics_path ('{path}'): missing '{key}' - "
                                  f"not a valid fit_mag_bias_harmonics.py output file")
        self.get_logger().info(
            f"Loaded harmonics bias correction from {path}: order={data['order']}, "
            f"fit_rmse_deg={data.get('fit_rmse_deg', 'unknown')}"
        )
        return data

    def _resubscribe_wheel_topics(self, wheel_id):
        """NEW (ported from wheel_node_test_kf_F401):
        the REAL bridge's per-wheel encoder/limit-switch topics are named
        by wheel id (encoder_data_FL, ls_fl, ...) - these must be
        re-subscribed whenever wheel_id changes, since ROS subscriptions
        are bound to a fixed topic name at creation time."""
        if self._encoder_sub is not None:
            self.destroy_subscription(self._encoder_sub)
        if self._limit_switch_sub is not None:
            self.destroy_subscription(self._limit_switch_sub)
        self._encoder_sub = self.create_subscription(
            MobilityDataFL, f'encoder_data_{wheel_id}', self._on_encoder, 10)
        self._limit_switch_sub = self.create_subscription(
            Int8MultiArray, f'ls_{wheel_id.lower()}', self._on_limit_switch, 10)

    def _on_set_parameters(self, params):
        for p in params:
            if p.name == 'zero_calibrate' and p.value:
                self._pending_zero = True
            elif p.name == 'harmonics_sweep' and p.value:
                if p.value not in ('start', 'stop'):
                    return SetParametersResult(
                        successful=False, reason=f"harmonics_sweep must be 'start' or 'stop', got '{p.value}'")
                self._pending_harmonics_cmd = p.value
            elif p.name.startswith('tune_ekf_'):
                tune_name = p.name[len('tune_ekf_'):]
                if tune_name in TUNE_EKF_INDEX and not math.isnan(p.value):
                    index = TUNE_EKF_INDEX[tune_name]
                    self.pub_tune_ekf.publish(Float32MultiArray(data=[float(index), p.value]))
                    self.get_logger().info(f'sent TUNE_EKF {tune_name} (index={index}) = {p.value}')
            elif p.name == 'wheel_id':
                if p.value not in BRIDGE_WHEEL_ORDER:
                    return SetParametersResult(successful=False, reason=f"unknown wheel_id '{p.value}'")
                if p.value != self._current_wheel_id:
                    self._switch_wheel_id(p.value)
        return SetParametersResult(successful=True)

    def _switch_wheel_id(self, new_id):
        """NEW: re-targets EVERYTHING this node knows about a wheel id -
        the bridge index used for outgoing drive_command, the real
        bridge's per-wheel encoder/limit-switch subscriptions, AND tells
        fused_data_can_bridge.py (the only thing with a raw CAN socket)
        to send SET_WHEEL_ID and retarget itself to match."""
        old_id = self._current_wheel_id
        self._current_wheel_id = new_id
        self._bridge_index = BRIDGE_WHEEL_ORDER.index(new_id)
        self._resubscribe_wheel_topics(new_id)
        self.pub_set_wheel_id.publish(Int32(data=WHEEL_NAME_TO_ID[new_id]))
        self.get_logger().info(f'wheel_id: {old_id} -> {new_id}')

    def _on_joy(self, msg):
        axis = self.get_parameter('joy_axis').value
        if axis >= len(msg.axes):
            self.get_logger().warn(
                f'/joy message has only {len(msg.axes)} axes, expected index {axis} - using 0.0.')
            raw = 0.0
        else:
            raw = msg.axes[axis]
        deadzone = self.get_parameter('joy_deadzone').value
        if abs(raw) < deadzone:
            raw = 0.0
        pwm_scale = self.get_parameter('pwm_scale').value
        self._commanded_pwm = max(-1.0, min(1.0, raw * pwm_scale))

    def _on_fused(self, msg):
        theta_count = float(msg.fused_theta_fl)
        theta_deg_raw = (theta_count % COUNTS_PER_REV) * 360.0 / COUNTS_PER_REV
        self._fused_theta_deg_raw = theta_deg_raw

        if self._harmonics_coeffs is not None:
            bias_deg = _predict_harmonics_bias_deg(theta_deg_raw, self._harmonics_coeffs)
            self._fused_theta_deg_corrected = _wrap_deg(theta_deg_raw - bias_deg) % 360.0
        else:
            self._fused_theta_deg_corrected = theta_deg_raw

        self._fused_omega_deg_s = float(msg.fused_omega_fl) * 360.0 / COUNTS_PER_REV
        self._raw_gyro_deg_s = float(msg.raw_gyro_fl) * 360.0 / COUNTS_PER_REV
        self._as_ok = bool(msg.as_ok_fl)
        self._bno_ok = bool(msg.bno_ok_fl)

    def _on_imu_diag(self, msg):
        # NEW (ported from wheel_node_test_kf_F401):
        # accel_axis_*_fl are raw accelerometer LSB counts, not an angle
        # unit - plotted as-is (see live_wheel_plot.py's own panel for why).
        self._accel_axis_a_raw = float(msg.accel_axis_a_fl)
        self._accel_axis_b_raw = float(msg.accel_axis_b_fl)
        self._fused_rate_deg_s = float(msg.fused_rate_fl) * 360.0 / COUNTS_PER_REV

    def _on_encoder(self, msg):
        # Raw sensor telemetry only - no bias/offset correction applied
        # here, this is "what the sensor actually said" for comparison
        # against the STM32's own fused estimate above.
        raw_mag_count = float(msg.explicit_mag_fl)
        self._raw_mag_deg = (raw_mag_count % COUNTS_PER_REV) * 360.0 / COUNTS_PER_REV
        # NEW (2026-12-07): same ticks->degrees conversion as raw_mag_deg
        # above, just with the quadrature's own CPR - this used to be
        # published as a raw TIM3 tick count (easily in the thousands
        # across a few revolutions), which isn't an angle at all and
        # broke downstream wrapping/plotting. See QUAD_COUNTS_PER_REV.
        #
        # REMOVED (2026-12-10/autocal_kf_test_F411_final): a workaround used to live here for
        # can_controller/mobility_can.py (the REAL/shared bridge) decoding this field as a
        # SIGNED int16 while the firmware packed an UNSIGNED uint16_t TIM3 counter - any true
        # count >= 32768 arrived here as negative, and since 65536 wasn't a multiple of
        # QUAD_COUNTS_PER_REV (16128.0), reinterpreting it as negative shifted which 16128-tick
        # "lap" the modulo below landed in, producing a spurious angle jump every time the
        # counter crossed that boundary. Fixed at the ROOT instead: TIM3's hardware Period is
        # now 16127 (see mobility_peripherals.h's EKF_QUAD_COUNTS_PER_REV comment and
        # MX_TIM3_Init() in main.c), so the real count is NEVER >= 32768 again - the bridge's
        # signed-int16 reinterpretation can no longer trigger, making this workaround dead code.
        raw_quad_count = float(msg.explicit_quad_fl)
        self._raw_quad_deg = (raw_quad_count % QUAD_COUNTS_PER_REV) * 360.0 / QUAD_COUNTS_PER_REV

    def _on_limit_switch(self, msg):
        ls = [int(msg.data[0]), int(msg.data[1])]
        for i, side in enumerate(('LEFT', 'RIGHT')):
            if ls[i] != self._prev_ls[i]:
                state = 'PRESSED' if ls[i] else 'released'
                self.get_logger().warn(f'LIMIT SWITCH {side} {state}')
        self._prev_ls = ls

    def _send_zero_cal(self):
        self.pub_zero_cal.publish(Empty())

    def _send_harmonics_sweep_ctrl(self, cmd):
        self.pub_harmonics_sweep.publish(Int32(data=0 if cmd == 'start' else 1))

    # ─────────────────────────────────────────────────────────────────────
    def loop(self):
        if self._pending_zero:
            self._send_zero_cal()
            self.get_logger().info(
                f'sent ZERO_CAL - {self._current_wheel_id} wheel re-zeroing at its current position')
            self._pending_zero = False
            self.set_parameters([Parameter('zero_calibrate', Parameter.Type.BOOL, False)])

        if self._pending_harmonics_cmd is not None:
            cmd = self._pending_harmonics_cmd
            self._send_harmonics_sweep_ctrl(cmd)
            self.get_logger().info(f'sent HARMONICS_SWEEP_CTRL ({cmd})')
            self._pending_harmonics_cmd = None
            self.set_parameters([Parameter('harmonics_sweep', Parameter.Type.STRING, '')])

        # The ENTIRE "control law": republish whatever the joystick last
        # said, at this node's own steady rate (the STM32's CMD_TTL_MS=200
        # stops the motor if no command arrives within 200ms, so this
        # must keep repeating even when the joystick itself is quiet).
        direction, magnitude = _to_pwm_bytes(self._commanded_pwm)
        cmd = DriveCommand()
        cmd.explicit_direction = [False, False, False, False]
        cmd.explicit_pwm = [0, 0, 0, 0]
        cmd.drive_direction = [False, False, False, False]
        cmd.drive_pwm = [0, 0, 0, 0]
        cmd.explicit_direction[self._bridge_index] = bool(direction)
        cmd.explicit_pwm[self._bridge_index] = magnitude
        self.pub_drive_command.publish(cmd)

        # "All data possible should be logged" - republish every cached
        # raw/fused/diagnostic value verbatim, every tick.
        state = [
            self._commanded_pwm,
            self._raw_mag_deg,
            self._raw_quad_deg,
            self._raw_gyro_deg_s,
            self._fused_theta_deg_raw,
            self._fused_theta_deg_corrected,
            self._fused_omega_deg_s,
            1.0 if self._as_ok else 0.0,
            1.0 if self._bno_ok else 0.0,
            float(self._prev_ls[0]),
            float(self._prev_ls[1]),
            self._accel_axis_a_raw,
            self._accel_axis_b_raw,
            self._fused_rate_deg_s,
        ]
        self.pub_state.publish(Float32MultiArray(data=state))

        self._tick += 1
        if self._tick % 20 == 0:   # ~5Hz console readout at the default dt=0.01
            # NEW (2026-12-07): wrapped to [-180, 180) for display only -
            # the stored/published fields themselves stay in [0, 360),
            # same convention as live_wheel_plot.py's _wrap_signed_deg
            # (restated here rather than imported, same as that module).
            print(f'\rpwm={self._commanded_pwm:+5.2f}  raw_mag={_wrap_deg(self._raw_mag_deg):+7.2f}deg  '
                  f'fused_theta={_wrap_deg(self._fused_theta_deg_corrected):+7.2f}deg  '
                  f'raw_gyro={self._raw_gyro_deg_s:+7.2f}deg/s  '
                  f'fused_rate={self._fused_rate_deg_s:+7.2f}deg/s  '
                  f'fused_omega={self._fused_omega_deg_s:+7.2f}deg/s   ', end='', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = WheelTeleopNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
