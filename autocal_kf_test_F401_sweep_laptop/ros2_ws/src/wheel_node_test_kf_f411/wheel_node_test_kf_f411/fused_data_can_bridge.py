"""
fused_data_can_bridge.py - the ONLY node in this test that touches a raw
CAN socket directly. Everything else (wheel_teleop_node.py) only ever
sees ROS topics, same separation of concerns mobility_node.py itself
uses (it never opens a CAN socket either - something else outside this
repo already bridges its topics).

This bridge handles ONLY the NEW, additive CAN frames added for this
test family (see stm32_fl_kf_test_kf_F411's mobility_peripherals.h -
FUSED_DATA, ZERO_CAL, TUNE_EKF, and - NEW, ported from
wheel_node_test_kf_F411 - SET_WHEEL_ID and IMU_DIAG) - it does NOT
touch, replace, or depend on whatever already bridges the OLD frames
(MOTOR_DATA/SENSOR_DATA/SENSORS_CHECK/EXPLICIT_PWM/PWM_INTERRUPT) into
can_interfaces' topics; that existing bridge keeps doing exactly what
it already does, unmodified, side by side with this one on the same
physical bus.

NEW (wheel_node_test_kf_F411): runtime wheel-identity. This bridge's
`wheel_id` parameter says which physical board's frames it currently
decodes/targets - changing it is a TWO-STEP operation, done together by
`_on_set_wheel_id()` below:
  1. Send SET_WHEEL_ID to the board at its CURRENT (old) arbitration id,
     telling it to become the new id (see mobility_peripherals.h).
  2. Recompute this bridge's OWN arbitration ids from the new id, so it
     starts decoding/targeting the (now re-identified) board correctly.
Unlike wheel_node_test_kf_F411's zero-touch design (where CAN_Send/
CAN_ProcessRx run through can_controller's already-generic topics),
this bridge owns a raw CAN socket directly, so its own topics
(/can/fused_data, /can/imu_diag, /can/zero_cal, /can/harmonics_sweep_ctrl,
/can/tune_ekf, /can/set_wheel_id) are intentionally wheel-AGNOSTIC names - the
wheel_id parameter is the only thing that decides which physical board
they talk to, so wheel_teleop_node.py doesn't need to know this
bridge's internal arbitration-id math at all.

Requires python-can on a SocketCAN interface:
    pip install python-can --break-system-packages
    sudo ip link set can0 up type can bitrate 500000   # must match CANSPI.c's 500kbit/s
"""
import struct
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, Int32

from wheel_node_test_kf_f411 import calib_log
from wheel_node_test_kf_f411_interfaces.msg import FusedDataFL, ImuDiagFL

from can_interfaces.msg import CanMessage  # what can_controller (on the Pi) relays

# Must match mobility_peripherals.h's node ids exactly.
RPI, FR, FL, BR, BL = 0, 1, 2, 3, 4
WHEEL_NAME_TO_ID = {'FR': FR, 'FL': FL, 'BR': BR, 'BL': BL}

FUSED_DATA = 0b01011
ZERO_CAL = 0b01100      # bare trigger, no payload (briefly 1 data byte/orientation 2026-12-09 - 2026-12-10, removed again)
TUNE_EKF = 0b01101
SET_WHEEL_ID = 0b01110  # NEW (ported from wheel_node_test_kf_F401)
IMU_DIAG = 0b01111      # NEW (ported from wheel_node_test_kf_F401)
HARMONICS_SWEEP_CTRL = 0b10001  # NEW (autocal_kf_test_F411_now, 2026-12-09) - data0: 0=start, 1=stop
CALIB_STATUS = 0b10000
# NEW (autocal_kf_test_F401_NEW) - layouts in mobility_peripherals.h
RAW_DATA = 0b10010
PARAM_ECHO = 0b10101


def make_arbitration_id(node, msg):
    return (node << 5) | msg


class _Frame:
    def __init__(self, arbitration_id):
        self.arbitration_id = arbitration_id


class FusedDataCanBridge(Node):

    def __init__(self):
        super().__init__('fused_data_can_bridge')

        # NEW (wheel_node_test_kf_F411): which physical board this bridge
        # currently talks to - see this module's own docstring.
        self.declare_parameter('wheel_id', 'FL')

        wheel_name = self.get_parameter('wheel_id').value
        if wheel_name not in WHEEL_NAME_TO_ID:
            self.get_logger().error(f"wheel_id '{wheel_name}' is not one of {list(WHEEL_NAME_TO_ID)}")
            sys.exit(1)
        self._node_id = WHEEL_NAME_TO_ID[wheel_name]
        self._recompute_ids()

        self.can_tx = self.create_publisher(CanMessage, 'can_bus_to_controller', 200)
        self._last_theta = float('nan')
        self.pub_fused = self.create_publisher(FusedDataFL, '/can/fused_data', 10)
        self.pub_imu_diag = self.create_publisher(ImuDiagFL, '/can/imu_diag', 10)  # NEW
        # NEW (autocal_kf_test_F401_NEW): for zero_calibrate / autocalibrate
        self.pub_raw = self.create_publisher(Float32MultiArray, '/can/raw_data', 1000)
        self.pub_status = self.create_publisher(Float32MultiArray, '/can/calib_status', 10)
        self.pub_echo = self.create_publisher(Float32MultiArray, '/can/param_echo', 50)
        self._last_cal_state = None
        self.declare_parameter('log_dir', '')  # '' = calib_log's default
        self.create_subscription(Empty, '/can/zero_cal', self._on_zero_cal, 10)
        self.create_subscription(Int32, '/can/harmonics_sweep_ctrl', self._on_harmonics_sweep_ctrl, 10)  # NEW
        self.create_subscription(Float32MultiArray, '/can/tune_ekf', self._on_tune_ekf, 10)
        # NEW (wheel_node_test_kf_F411): Int32 payload = the NEW node id -
        # see this module's own docstring for the two-step sequence.
        self.create_subscription(Int32, '/can/set_wheel_id', self._on_set_wheel_id, 10)

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.create_subscription(CanMessage, 'can_messages_received', self._on_can, 2000)
        self.get_logger().info(
            f'fused_data_can_bridge using the Pi\'s can_controller topics, wheel_id={wheel_name} '
            f'(FUSED_DATA id={self.fused_data_id}, ZERO_CAL id={self.zero_cal_id}, '
            f'TUNE_EKF id={self.tune_ekf_id}, IMU_DIAG id={self.imu_diag_id}, '
            f'HARMONICS_SWEEP_CTRL id={self.harmonics_sweep_ctrl_id})'
        )

    def _recompute_ids(self):
        self.fused_data_id = make_arbitration_id(self._node_id, FUSED_DATA)
        self.zero_cal_id = make_arbitration_id(self._node_id, ZERO_CAL)
        self.tune_ekf_id = make_arbitration_id(self._node_id, TUNE_EKF)
        self.set_wheel_id_id = make_arbitration_id(self._node_id, SET_WHEEL_ID)
        self.imu_diag_id = make_arbitration_id(self._node_id, IMU_DIAG)
        self.harmonics_sweep_ctrl_id = make_arbitration_id(self._node_id, HARMONICS_SWEEP_CTRL)  # NEW
        self.calib_status_id = make_arbitration_id(self._node_id, CALIB_STATUS)
        self.raw_data_id = make_arbitration_id(self._node_id, RAW_DATA)
        self.param_echo_id = make_arbitration_id(self._node_id, PARAM_ECHO)

    def _send(self, arbitration_id, data):
        """One CAN frame, sent by can_controller on the Pi."""
        if self.can_tx.get_subscription_count() == 0:
            self.get_logger().warn('can_controller on the Pi is not visible - frame not sent '
                                   '(same ROS_DOMAIN_ID on both machines?)', throttle_duration_sec=2.0)
        self.can_tx.publish(CanMessage(nodeid=arbitration_id >> 5, msgtype=arbitration_id & 0x1F,
                                       data=[int(x) for x in data]))

    def _on_set_parameters(self, params):
        # Lets `ros2 param set /fused_data_can_bridge wheel_id FR` work
        # the same way _on_set_wheel_id does, WITHOUT sending SET_WHEEL_ID
        # (use that topic/debug_cli when the board itself also needs to
        # switch - this path is for pointing the bridge at a board that
        # is ALREADY the new id, e.g. after a reflash).
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'wheel_id':
                if p.value not in WHEEL_NAME_TO_ID:
                    return SetParametersResult(successful=False, reason=f"unknown wheel_id '{p.value}'")
                self._node_id = WHEEL_NAME_TO_ID[p.value]
                self._recompute_ids()
                self.get_logger().info(f'wheel_id -> {p.value} (no SET_WHEEL_ID sent - param-only retarget)')
        return SetParametersResult(successful=True)

    def _on_zero_cal(self, msg):
        self._send(self.zero_cal_id, [])
        self.get_logger().info('sent ZERO_CAL')

    def _on_harmonics_sweep_ctrl(self, msg):
        # NEW (autocal_kf_test_F411_now, 2026-12-09): msg.data is 0 (start)
        # or 1 (stop) - see HARMONICS_SWEEP_CTRL's own comment in
        # mobility_peripherals.h.
        self._send(self.harmonics_sweep_ctrl_id, [int(msg.data) & 0xFF])
        self.get_logger().info(f"sent HARMONICS_SWEEP_CTRL ({'start' if msg.data == 0 else 'stop'})")

    def _on_tune_ekf(self, msg):
        # Payload: data0 = param_index, data1-4 = new_value as a raw
        # little-endian float32 - both the rpi5 and the STM32 are
        # little-endian, so this is a plain struct.pack, no swapping.
        param_index, new_value = int(msg.data[0]), float(msg.data[1])
        payload = struct.pack('<Bf', param_index, new_value)
        self._send(self.tune_ekf_id, payload)
        self.get_logger().info(f'sent TUNE_EKF: param_index={param_index} value={new_value}')

    def _on_set_wheel_id(self, msg):
        # NEW (ported from wheel_node_test_kf_F401):
        # step 1 - tell the board (at its CURRENT id) to become the new
        # one; step 2 - retarget this bridge itself to that new id, so
        # its own arbitration ids (used for everything above AND the
        # _poll() decode below) are correct from here on.
        new_id = int(msg.data)
        self._send(self.set_wheel_id_id, [new_id & 0xFF])
        self._node_id = new_id
        self._recompute_ids()
        self.get_logger().info(f'sent SET_WHEEL_ID={new_id} and retargeted this bridge to it')

    def _on_can(self, frame_msg):
            frame = _Frame((frame_msg.nodeid << 5) | frame_msg.msgtype)
            data = bytes(x & 0xFF for x in frame_msg.data)
            if frame.arbitration_id == self.fused_data_id:
                self._handle_fused_data(data)
            elif frame.arbitration_id == self.imu_diag_id:
                self._handle_imu_diag(data)
            elif frame.arbitration_id == self.raw_data_id and len(data) == 8:
                self._handle_raw_data(data)
            elif frame.arbitration_id == self.calib_status_id and len(data) == 8:
                state, fail, coverage, rmse10 = struct.unpack('<BBfh', data)
                self.pub_status.publish(Float32MultiArray(
                    data=[float(state), float(fail), coverage, rmse10 / 10.0, float(self._node_id)]))
                self._log_cal_state(state, fail, coverage, rmse10 / 10.0)
            elif frame.arbitration_id == self.param_echo_id and len(data) >= 5:
                index, value = struct.unpack('<Bf', data[:5])
                self.pub_echo.publish(Float32MultiArray(data=[float(index), value]))
                self._log_echo(index, value)

    def _history(self, text):
        try:
            calib_log.history(calib_log.WHEEL_NAMES.get(self._node_id, f'node{self._node_id}'), text,
                              self.get_parameter('log_dir').value)
        except OSError as e:
            self.get_logger().warn(f'could not write calibration history: {e}')

    def _log_cal_state(self, state, fail, coverage, rmse):
        if state == self._last_cal_state:
            return
        previous, self._last_cal_state = self._last_cal_state, state
        if state == 4:
            self._history('harmonics sweep started')
        elif state == 5 and previous is not None:
            self._history(f'harmonics fit saved: coverage {coverage * 360.0 / 4096.0:.1f} deg, '
                          f'residual {rmse * 360.0 / 4096.0:.3f} deg rms')
        elif state == 6 and previous is not None:
            self._history(f'harmonics fit FAILED, reason {fail}')

    def _log_echo(self, index, value):
        names = ('q_theta', 'q_bias', 'r_mag', 'q_gyro', 'r_quad')
        if index < len(names):
            self._history(f'variance in use on STM32: {names[index]} = {value:.6g}')
        elif index in (0xF0, 0xF1):
            saved = 'saved to flash' if index == 0xF0 else 'FLASH WRITE FAILED'
            self._history(f'zero set: magnetic encoder reading {value:.0f} counts '
                          f'({value * 360.0 / 4096.0:.3f} deg), {saved}')
        elif index == 0xF2:
            self._history('zero calibration REFUSED: no valid magnetic encoder reading')

    def _handle_raw_data(self, data):
        """One frame per sensor round - layout in mobility_peripherals.h. Published as
        [raw_mag, raw_quad, gyro_counts_per_s, flags, seq, loop_passes, latest fused theta]."""
        w0, w1, u, seq, loops = struct.unpack('<HHhBB', data)
        flags = ((w1 >> 14) & 1) | (((w1 >> 15) & 1) << 1) | (((w0 >> 12) & 1) << 2) | (((w0 >> 13) & 7) << 3)
        self.pub_raw.publish(Float32MultiArray(data=[
            float(w0 & 0x0FFF), float(w1 & 0x3FFF), float(u), float(flags), float(seq),
            float(loops if loops < 128 else (loops - 128) * 16),
            self._last_theta]))

    def _handle_fused_data(self, data):
        # NEW (2026-12-05): frame grew from 5 to 7 bytes (raw gyro added)
        # - still accept a 5-byte frame from older firmware, defaulting
        # raw_gyro_fl to 0 in that case, rather than hard-failing.
        if len(data) < 5:
            self.get_logger().warn(f'FUSED_DATA frame too short ({len(data)} bytes) - dropped')
            return
        theta, omega = struct.unpack('<hh', data[0:4])
        quality = data[4]
        raw_gyro = struct.unpack('<h', data[5:7])[0] if len(data) >= 7 else 0
        self._last_theta = float(theta)
        msg = FusedDataFL()
        msg.fused_theta_fl = int(theta)
        msg.fused_omega_fl = int(omega)
        msg.as_ok_fl = bool(quality & 0x01)
        msg.bno_ok_fl = bool(quality & 0x02)
        msg.raw_gyro_fl = int(raw_gyro)
        self.pub_fused.publish(msg)

    def _handle_imu_diag(self, data):
        # NEW (ported from wheel_node_test_kf_F401)
        if len(data) < 8:
            self.get_logger().warn(f'IMU_DIAG frame too short ({len(data)} bytes) - dropped')
            return
        raw_gyro, accel_a, accel_b, fused_rate = struct.unpack('<hhhh', data[0:8])
        msg = ImuDiagFL()
        msg.raw_gyro_selected_fl = int(raw_gyro)
        msg.accel_axis_a_fl = int(accel_a)
        msg.accel_axis_b_fl = int(accel_b)
        msg.fused_rate_fl = int(fused_rate)
        self.pub_imu_diag.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FusedDataCanBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
