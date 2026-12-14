"""ROS side shared by zero_calibrate and autocalibrate: talks to
fused_data_can_bridge (which must be running)."""
import select
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, Int32

from wheel_node_test_kf_f411 import calib_log, kf_replay, wheels
from wheel_node_test_kf_f411_interfaces.msg import FusedDataFL, ImuDiagFL

ECHO_ZERO_OK, ECHO_ZERO_NOT_SAVED, ECHO_ZERO_NO_SENSOR = 0xF0, 0xF1, 0xF2


WHEEL_IDS = {name: node_id for node_id, name in calib_log.WHEEL_NAMES.items()}


class CalibLink(Node):

    def __init__(self, name):
        super().__init__(name)
        self.latest_raw = None
        self.status = None      # [cal_state, fail_reason, coverage_counts, rmse_counts, node_id]
        self.pub_set_wheel = self.create_publisher(Int32, '/can/set_wheel_id', 10)
        self.wall_offset = time.time() - time.monotonic()
        self.status_count = 0
        self.echoes = []
        self.recording = False
        self.raw_rows, self.fused_rows, self.imu_rows, self.state_rows = [], [], [], []
        self.create_subscription(Float32MultiArray, '/can/raw_data', self._on_raw, 1000)
        self.create_subscription(Float32MultiArray, '/can/calib_status', self._on_status, 50)
        self.create_subscription(Float32MultiArray, '/can/param_echo', self._on_echo, 50)
        self.create_subscription(FusedDataFL, '/can/fused_data', self._on_fused, 1000)
        self.create_subscription(ImuDiagFL, '/can/imu_diag', self._on_imu, 50)
        self.create_subscription(Float32MultiArray, '/wheel_kf_state', self._on_state, 1000)
        self.pub_zero = self.create_publisher(Empty, '/can/zero_cal', 10)
        self.pub_sweep = self.create_publisher(Int32, '/can/harmonics_sweep_ctrl', 10)
        self.pub_tune = self.create_publisher(Float32MultiArray, '/can/tune_ekf', 10)

    # raw_data: [raw_mag, raw_quad, gyro_counts_per_s, flags, seq, loop_passes, live_theta]
    def _on_raw(self, msg):
        self.latest_raw = list(msg.data)
        if self.recording:
            self.raw_rows.append([time.monotonic()] + self.latest_raw)

    def _on_status(self, msg):
        self.status = list(msg.data)
        self.status_count += 1

    def _on_echo(self, msg):
        self.echoes.append((int(msg.data[0]), float(msg.data[1])))

    def _on_fused(self, msg):
        if self.recording:
            self.fused_rows.append([time.monotonic(), msg.fused_theta_fl, msg.raw_gyro_fl])

    def _on_imu(self, msg):
        if self.recording:
            self.imu_rows.append([time.monotonic(), msg.accel_axis_a_fl, msg.accel_axis_b_fl])

    def _on_state(self, msg):
        if self.recording:
            d = msg.data
            self.state_rows.append([time.monotonic(), d[0], d[9], d[10]])

    def wheel_name(self):
        if not self.wait_for(lambda: self.status is not None, 2.0):
            return 'unknown'
        return calib_log.WHEEL_NAMES.get(int(self.status[4]), 'unknown')

    def set_node_param(self, node, name, value):
        """Set a string parameter on another node. False if that node isn't there."""
        client = self.create_client(SetParameters, f'/{node}/set_parameters')
        if not client.wait_for_service(timeout_sec=2.0):
            return False
        request = SetParameters.Request(parameters=[Parameter(name, Parameter.Type.STRING, value).to_parameter_msg()])
        future = client.call_async(request)
        self.wait_for(future.done, 3.0)
        return future.done() and future.result().results[0].successful

    def _board_answers_as(self, wheel, timeout):
        self.status = None
        return self.wait_for(
            lambda: self.status is not None and calib_log.WHEEL_NAMES.get(int(self.status[4])) == wheel,
            timeout)

    def select_wheel(self, wheel):
        """Point the bridge, the teleop node and (only if nothing already answers
        as `wheel`) the board at this wheel. Returns False if no board answers."""
        previous = self.wheel_name()
        if previous != wheel:
            if not self.set_node_param('fused_data_can_bridge', 'wheel_id', wheel):
                return False
            if not self._board_answers_as(wheel, 2.0):
                # no board has that id yet (they all boot as FL): rename the one we were on
                self.set_node_param('fused_data_can_bridge', 'wheel_id',
                                    previous if previous != 'unknown' else 'FL')
                self.spin_for(0.2)
                self.pub_set_wheel.publish(Int32(data=WHEEL_IDS[wheel]))
                if not self._board_answers_as(wheel, 4.0):
                    return False
        if not self.set_node_param('wheel_teleop_node', 'wheel_id', wheel):
            print('  (wheel_teleop_node is not running: the joystick will not drive this wheel)')
        self.spin_for(0.5)
        return True

    def send_zero(self, wheel):
        """Make the STM32 use (and store) this wheel's hardcoded zero.
        Returns (ok, message)."""
        value = wheels.MAG_ZERO_RAW[wheel]
        if not self.wait_for(lambda: self.status is not None and int(self.status[0]) != 0, 10.0):
            return False, 'the STM32 is still in its 5 s boot wait, or sends no status'
        no_answer = False
        for _ in range(5):
            self.echoes.clear()
            self.send_tune(wheels.TUNE_INDEX_MAG_ZERO, value)
            codes = (ECHO_ZERO_OK, ECHO_ZERO_NOT_SAVED, ECHO_ZERO_NO_SENSOR)
            if self.wait_for(lambda: any(e[0] in codes for e in self.echoes), 2.0):
                code = next(e[0] for e in self.echoes if e[0] in codes)
                if code == ECHO_ZERO_NO_SENSOR:  # one failed I2C round: try again
                    no_answer = True
                    self.spin_for(0.2)
                    continue
                text = f'zero for wheel {wheel} = {value} counts (hardcoded)'
                if code == ECHO_ZERO_NOT_SAVED:
                    text += ' - WARNING: in use, but the flash write failed'
                return True, text
        if no_answer:
            return False, 'the AS5600 does not answer on I2C (wiring / power)'
        return False, 'the STM32 did not answer - is the firmware of this package flashed?'

    def wait_enter(self, prompt):
        """Like input(), but telemetry keeps being received (and recorded) meanwhile."""
        print(prompt, end='', flush=True)
        while not select.select([sys.stdin], [], [], 0.0)[0]:
            rclpy.spin_once(self, timeout_sec=0.02)
        return sys.stdin.readline().strip()

    def drain(self):
        """Process everything already queued, so what follows is fresh."""
        self.spin_for(0.3)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=max(0.0, min(0.05, end - time.monotonic())))

    def wait_for(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if condition():
                return True
        return False

    def connect(self, wheel):
        """Select `wheel` on the bridge/teleop/board and wait for its data.
        Returns None, or what is wrong."""
        if not self.wait_for(lambda: self.pub_tune.get_subscription_count() > 0
                             and self.pub_zero.get_subscription_count() > 0, 10.0):
            return NOT_CONNECTED
        if not self.select_wheel(wheel):
            return f'No board answers as wheel {wheel}.\n{NOT_CONNECTED}'
        self.drain()
        self.latest_raw = None
        if not self.wait_for(lambda: self.latest_raw is not None, 15.0):
            return NOT_CONNECTED
        warning = kf_replay.magnet_warning([self.latest_raw[3]])
        if warning:
            print(warning.replace(' in 100% of samples', ''))
        return None

    def send_tune(self, index, value):
        self.pub_tune.publish(Float32MultiArray(data=[float(index), float(value)]))

    def tune_verified(self, index, value, tries=5):
        """Send one variance and wait for the STM32 to echo it back."""
        want = float(np.float32(value))
        for _ in range(tries):
            self.echoes.clear()
            self.send_tune(index, value)
            if self.wait_for(lambda: any(i == index and abs(v - want) <= 1e-5 * max(1.0, abs(want))
                                         for i, v in self.echoes), 1.0):
                return True
        return False


NOT_CONNECTED = (
    'No data from the board. Check: (1) `ros2 topic hz /can_messages_received` on this laptop '
    'shows messages - if not, can_controller on the Pi, can0, Wi-Fi or ROS_DOMAIN_ID=10 is the '
    'problem; (2) `ros2 launch wheel_node_test_kf_f411 wheel_kf_test.launch.py` is running here; '
    '(3) the board is powered (10 s or more) with this folder\'s firmware. Power-cycling the '
    'board puts its wheel id back to FL.')
