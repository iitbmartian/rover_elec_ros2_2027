"""arm_calibrate: harmonic + encoder offset calibration of the shoulder/elbow ODrives over CAN.

Uses only CANSimple through can_controller, plus arm_brakes (over the arm_brake_commands topic) to
release the brake of the joint being calibrated. It never imports the odrive package.

Needs running:      can_controller, arm_brakes
Must NOT be running: odrive_can, arm_test, arm_ik, anything else publishing arm_brake_commands
(the node checks for these and refuses to start).

    ros2 launch arm_control arm_bringup.launch.py with_odrive_can:=false
    ros2 run arm_control arm_calibrate                                   # both joints
    ros2 run arm_control arm_calibrate --ros-args -p joints:="['elbow']"

For each joint, one at a time (the other joint's brake stays engaged):
  1. wait for heartbeat, request IDLE, clear errors
  2. release brake, wait until arm_brakes confirms it
  3. HARMONIC_CALIBRATION (axis state 15), wait for it to finish, check procedure_result
  4. ENCODER_OFFSET_CALIBRATION (axis state 7), same
  5. engage brake
  6. save_configuration (CAN Reboot with action=1, firmware >= 0.6.9); the ODrive reboots
  7. wait for the heartbeat to come back; optionally verify it can enter closed loop
     (velocity mode, input_vel 0, brake engaged) and go back to IDLE
On any failure or Ctrl-C: request IDLE on the joint, engage brakes, exit non-zero.

The motor moves during calibration (several motor turns for harmonic calibration). With the brake
released and the axis IDLE between steps, gravity can move the arm: support it or park it so the
joint is not loaded.
"""
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from can_interfaces.msg import CanMessage
from general_interfaces.msg import ArmBrake, ArmBrakeState
import can_controller.arbitration_id as arb
import can_controller.odrive_protocol as odp

JOINTS = {'shoulder': (0, arb.BLDC1), 'elbow': (1, arb.BLDC2)}
FORBIDDEN_NODES = ('ODrive_CAN', 'arm_test', 'Arm_IK')


class CalibrationError(Exception):
    pass


class ArmCalibrate(Node):
    def __init__(self):
        super().__init__('arm_calibrate')
        self.declare_parameter('joints', ['shoulder', 'elbow'])
        self.declare_parameter('harmonic', True)
        self.declare_parameter('encoder_offset', True)
        self.declare_parameter('save', True)
        self.declare_parameter('verify_closed_loop', True)
        self.declare_parameter('harmonic_state', odp.AXIS_STATE_HARMONIC_CALIBRATION)
        self.declare_parameter('step_timeout_s', 60.0)
        self.declare_parameter('start_timeout_s', 3.0)
        self.declare_parameter('heartbeat_timeout_s', 0.5)
        self.declare_parameter('reboot_timeout_s', 15.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.joints = list(p('joints'))
        for j in self.joints:
            if j not in JOINTS:
                raise ValueError(f"unknown joint '{j}', use {list(JOINTS)}")
        self.do_harmonic = p('harmonic')
        self.do_offset = p('encoder_offset')
        self.do_save = p('save')
        self.do_verify = p('verify_closed_loop')
        self.harmonic_state = p('harmonic_state')
        self.step_timeout = p('step_timeout_s')
        self.start_timeout = p('start_timeout_s')
        self.hb_timeout = p('heartbeat_timeout_s')
        self.reboot_timeout = p('reboot_timeout_s')

        self.fb = {nid: odp.AxisFeedback(nid) for _, nid in JOINTS.values()}
        self.brake_state = None
        self.brake_state_time = 0.0
        self.brake_cmd = [True, True]   # re-published at 10 Hz (arm_brakes treats releases as a lease)
        self.lock = threading.Lock()

        self.can_pub = self.create_publisher(CanMessage, 'can_bus_to_controller_1', 10)
        self.brake_pub = self.create_publisher(ArmBrake, 'arm_brake_commands', 10)
        self.create_subscription(CanMessage, 'can_messages_received_1', self.can_cb, 100)
        self.create_subscription(ArmBrakeState, 'arm_brake_state', self.brake_state_cb, 10)
        self.create_timer(0.1, self.publish_brakes)

        self.result = None   # set by the worker: True / False

    # ------------------------------------------------------------ plumbing
    def can_cb(self, msg):
        fb = self.fb.get(msg.nodeid)
        if fb is not None:
            with self.lock:
                fb.update(msg)

    def brake_state_cb(self, msg):
        with self.lock:
            self.brake_state, self.brake_state_time = msg, time.monotonic()

    def publish_brakes(self):
        with self.lock:
            b = ArmBrake()
            b.brake1, b.brake2 = self.brake_cmd
        self.brake_pub.publish(b)

    def send(self, node_id, msgtype_data):
        msgtype, data = msgtype_data
        m = CanMessage()
        m.nodeid, m.msgtype, m.data = node_id, msgtype, data
        self.can_pub.publish(m)

    def snapshot(self, nid):
        with self.lock:
            fb = self.fb[nid]
            return (fb.alive(self.hb_timeout), fb.axis_state, fb.axis_error,
                    fb.procedure_result, fb.heartbeat_count, fb.describe())

    def wait_for(self, what, cond, timeout, poll=0.05):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not rclpy.ok():
                raise CalibrationError('interrupted')
            if cond():
                return
            time.sleep(poll)
        raise CalibrationError(f'timed out after {timeout:.1f} s waiting for {what}')

    # ---------------------------------------------------------- pre-checks
    def preflight(self):
        log = self.get_logger()
        time.sleep(1.5)   # let ROS graph discovery settle
        names = self.get_node_names()
        bad = [n for n in FORBIDDEN_NODES if n in names]
        if bad:
            raise CalibrationError(f'stop these nodes first, they also command the ODrives: {bad}')
        others = self.count_publishers('arm_brake_commands') - 1
        if others > 0:
            raise CalibrationError(f'{others} other publisher(s) on arm_brake_commands; stop them first')
        if 'CAN_Controller' not in names:
            raise CalibrationError('can_controller is not running')
        if 'Arm_Brakes' not in names:
            raise CalibrationError('arm_brakes is not running (needed to release the brakes)')
        log.info('preflight OK')

    # ------------------------------------------------------------- brakes
    def set_brake(self, idx, engaged, timeout=8.0):
        with self.lock:
            self.brake_cmd[idx] = engaged
        self.publish_brakes()

        def confirmed():
            with self.lock:
                b, t = self.brake_state, self.brake_state_time
            if b is None or time.monotonic() - t > 0.5:
                return False
            conn = b.brake1_connected if idx == 0 else b.brake2_connected
            eng = b.brake1_engaged if idx == 0 else b.brake2_engaged
            return conn and eng == engaged
        self.wait_for(f"brake {'engage' if engaged else 'release'} confirmation from arm_brakes",
                      confirmed, timeout)

    # -------------------------------------------------------------- steps
    def go_idle(self, nid):
        self.send(nid, odp.set_axis_state(odp.AXIS_STATE_IDLE))
        self.wait_for('IDLE', lambda: self.snapshot(nid)[1] == odp.AXIS_STATE_IDLE, 3.0)

    def run_procedure(self, nid, name, state):
        log = self.get_logger()
        _, _, _, _, hb_before, _ = self.snapshot(nid)
        log.info(f'{name}: requesting {odp.state_name(state)}')
        self.send(nid, odp.set_axis_state(state))

        # started = we saw the state, or BUSY, in a heartbeat sent after the request
        def started():
            alive, st, err, res, hb, _ = self.snapshot(nid)
            return hb > hb_before + 1 and (st == state or res == odp.PROCEDURE_RESULT_BUSY)
        try:
            self.wait_for(f'{odp.state_name(state)} to start', started, self.start_timeout)
        except CalibrationError:
            raise CalibrationError(f'{odp.state_name(state)} did not start: {self.snapshot(nid)[5]}')

        t0 = time.monotonic()

        def finished():
            alive, st, err, res, hb, _ = self.snapshot(nid)
            if not alive:
                raise CalibrationError('heartbeat lost during calibration')
            return st != state and res != odp.PROCEDURE_RESULT_BUSY
        self.wait_for(f'{odp.state_name(state)} to finish', finished, self.step_timeout, poll=0.1)
        time.sleep(0.25)   # one more heartbeat so procedure_result is final
        alive, st, err, res, hb, desc = self.snapshot(nid)
        if res != odp.PROCEDURE_RESULT_SUCCESS or err:
            raise CalibrationError(f'{odp.state_name(state)} failed: {desc}')
        log.info(f'{name}: {odp.state_name(state)} OK ({time.monotonic() - t0:.1f} s)')

    def save_and_reboot(self, nid, name):
        log = self.get_logger()
        log.info(f'{name}: saving configuration (ODrive reboots)')
        self.send(nid, odp.reboot(odp.REBOOT_ACTION_SAVE))

        # heartbeats are every 100 ms; a gap of > 0.3 s means the ODrive went down for the reboot
        def went_down():
            with self.lock:
                t = self.fb[nid].last_heartbeat
            return t is None or time.monotonic() - t > 0.3
        try:
            self.wait_for('ODrive to reboot (heartbeat gap)', went_down, 5.0, poll=0.02)
        except CalibrationError:
            raise CalibrationError('ODrive did not reboot after the save request; save over CAN needs '
                                   'firmware >= 0.6.9. Calibration NOT saved.')
        self.wait_for('ODrive to come back (heartbeat)', lambda: self.snapshot(nid)[0], self.reboot_timeout)
        log.info(f'{name}: back up after save: {self.snapshot(nid)[5]}')

    def verify(self, nid, name):
        log = self.get_logger()
        self.send(nid, odp.clear_errors())
        self.send(nid, odp.set_controller_mode(odp.CONTROL_MODE_VELOCITY))
        self.send(nid, odp.set_input_vel(0.0))
        self.send(nid, odp.set_axis_state(odp.AXIS_STATE_CLOSED_LOOP_CONTROL))
        try:
            self.wait_for('closed loop', lambda: self.snapshot(nid)[1] == odp.AXIS_STATE_CLOSED_LOOP_CONTROL, 3.0)
        except CalibrationError:
            raise CalibrationError(f'could not enter closed loop after save: {self.snapshot(nid)[5]}. '
                                   f'If NOT_CALIBRATED, the save did not stick (firmware < 0.6.9?)')
        time.sleep(0.5)
        self.go_idle(nid)
        log.info(f'{name}: closed-loop check OK, calibration is persistent')

    def calibrate_joint(self, name):
        log = self.get_logger()
        idx, nid = JOINTS[name]
        log.info(f'===== {name} (node {nid}) =====')
        self.wait_for(f'{name} heartbeat', lambda: self.snapshot(nid)[0], 3.0)
        self.go_idle(nid)
        self.send(nid, odp.clear_errors())
        time.sleep(0.3)

        self.set_brake(idx, engaged=False)
        if self.do_harmonic:
            self.run_procedure(nid, name, self.harmonic_state)
        if self.do_offset:
            self.run_procedure(nid, name, odp.AXIS_STATE_ENCODER_OFFSET_CALIBRATION)
        self.set_brake(idx, engaged=True)

        if self.do_save:
            self.save_and_reboot(nid, name)
            # arm_brakes reconnects on its own after the reboot; wait until it holds the brake again
            self.set_brake(idx, engaged=True, timeout=30.0)
            if self.do_verify:
                self.verify(nid, name)
        else:
            log.warning(f'{name}: save:=false, calibration will be lost on power cycle')

    # --------------------------------------------------------------- main
    def run(self):
        log = self.get_logger()
        current = None
        try:
            self.preflight()
            for j in self.joints:
                current = j
                self.calibrate_joint(j)
            log.info(f'calibration finished OK for {self.joints}')
            self.result = True
        except CalibrationError as e:
            log.error(f'calibration FAILED ({current}): {e}')
            self.result = False
        except Exception as e:
            log.error(f'calibration crashed ({current}): {e!r}')
            self.result = False
        finally:
            self.cleanup(current)

    def cleanup(self, current):
        if current is not None and self.result is not True:
            try:
                self.send(JOINTS[current][1], odp.set_axis_state(odp.AXIS_STATE_IDLE))
            except Exception:
                pass
        with self.lock:
            self.brake_cmd = [True, True]
        try:
            for _ in range(5):
                self.publish_brakes()
                time.sleep(0.05)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmCalibrate()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().error('interrupted: idling axis and engaging brakes')
        for _, nid in JOINTS.values():
            node.send(nid, odp.set_axis_state(odp.AXIS_STATE_IDLE))
        node.cleanup(None)
        node.result = False
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if node.result else 1)


if __name__ == '__main__':
    main()
