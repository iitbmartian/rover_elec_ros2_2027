"""odrive_can: shoulder + elbow ODrives over CANSimple, through can_controller.

Node IDs come from arbitration_id: BLDC1 = 6 (shoulder), BLDC2 = 5 (elbow).

Topics
  sub  arm_position_commands (BLDCPositionCommand)  joint rad / rad/s, see the msg file
  pub  arm_bldc_status       (BLDCStatus)           readiness + measured joint pos/vel
Services
  ~/rearm (std_srvs/Trigger)  clear errors and re-enter closed loop after a fault

Behaviour
  * Arming (at startup, and after ~/rearm): every `arm_retry_s` until the axis reports
    CLOSED_LOOP_CONTROL with no errors: clear errors, velocity mode, input_vel 0, request closed loop.
    Starting in velocity mode with 0 velocity means the arm just holds where it is.
  * Commands are only forwarded while EVERY active axis is ready. If any armed axis drops out of
    closed loop, reports an error or its heartbeat goes silent for `heartbeat_timeout_s`, it is
    marked faulted, the other axis is sent velocity 0, and nothing moves until ~/rearm is called.
    (No automatic re-arm: a fault usually needs a human to look at it.)
  * In velocity mode, if no command arrives for `cmd_timeout_s`, velocity 0 is sent, so a crashed
    or stopped commander can't leave the arm moving.
  * Do NOT run this while arm_calibrate is running; it would fight over the axis state.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger
from can_interfaces.msg import CanMessage, BLDCPositionCommand, BLDCStatus
import can_controller.arbitration_id as arb
import can_controller.odrive_protocol as odp

import struct

JOINT_NAMES = ('shoulder', 'elbow')

# BLDCPositionCommand is in joint radians / rad-s. The ODrives work in motor turns, so every
# outgoing value is converted with:
#   motor_turns = direction * joint_rad * gear_ratio / (2*pi) + zero_offset_turns
# gear_ratio = motor turns per joint turn (shoulder 100:1, elbow 50:1). zero_offset/direction
# assume ODrive position 0 == URDF joint 0 with the same positive direction until calibrated.


class ODriveCan(Node):
    def __init__(self):
        super().__init__("ODrive_CAN")

        # 1 = bldc1 (shoulder), 2 = bldc2 (elbow). Set e.g. [1] to run with only one ODrive.
        self.declare_parameter('active_axes', [1, 2])
        self.declare_parameter('gear_ratios', [100.0, 50.0])       # [shoulder, elbow]
        self.declare_parameter('zero_offsets_turns', [0.0, 0.0])   # motor turns at joint 0
        self.declare_parameter('directions', [1.0, 1.0])           # +1 / -1
        self.declare_parameter('heartbeat_timeout_s', 0.5)          # ODrive heartbeat is every 100 ms
        self.declare_parameter('cmd_timeout_s', 0.3)
        self.declare_parameter('arm_retry_s', 1.0)
        self.declare_parameter('rate_hz', 20.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        active = set(p('active_axes'))
        self.active = [1 in active, 2 in active]
        if not any(self.active):
            raise ValueError("active_axes must contain 1 and/or 2")
        self.gear_ratios = list(p('gear_ratios'))
        self.zero_offsets = list(p('zero_offsets_turns'))
        self.directions = list(p('directions'))
        self.hb_timeout = p('heartbeat_timeout_s')
        self.cmd_timeout = p('cmd_timeout_s')
        self.arm_retry = p('arm_retry_s')

        self.nodes = [arb.BLDC1, arb.BLDC2]
        self.fb = [odp.AxisFeedback(n) for n in self.nodes]
        # 'arming' -> 'armed' -> 'fault' (-> 'arming' via ~/rearm); inactive axes stay 'off'
        self.state = ['arming' if a else 'off' for a in self.active]
        self.last_arm_attempt = [0.0, 0.0]
        self.control_mode = [None, None]
        self.last_cmd_time = None
        self.last_vel_sent = [0.0, 0.0]
        self.timed_out = True

        self.can_bus = self.create_publisher(CanMessage, 'can_bus_to_controller_1', 50)
        self.create_subscription(CanMessage, 'can_messages_received_1', self.received_callback, 100)
        self.create_subscription(BLDCPositionCommand, 'arm_position_commands', self.arm_position_command, 10)
        self.status_pub = self.create_publisher(BLDCStatus, 'arm_bldc_status', 10)
        self.create_service(Trigger, '~/rearm', self.rearm_callback)
        self.create_timer(1.0 / p('rate_hz'), self.supervisor)

        for i in range(2):
            if self.active[i]:
                self.get_logger().info(f"{JOINT_NAMES[i]}: ODrive node {self.nodes[i]}, waiting for heartbeat")

    # ------------------------------------------------------------------ helpers
    def send(self, i, msgtype_data):
        msgtype, data = msgtype_data
        m = CanMessage()
        m.nodeid = self.nodes[i]
        m.msgtype = msgtype
        m.data = data
        self.can_bus.publish(m)

    def axis_ready(self, i):
        fb = self.fb[i]
        return (fb.alive(self.hb_timeout)
                and fb.axis_state == odp.AXIS_STATE_CLOSED_LOOP_CONTROL
                and fb.axis_error == 0)

    def accepting(self):
        return all(self.state[i] == 'armed' for i in range(2) if self.active[i])

    def joint_to_motor_turns(self, i, rad):
        return self.directions[i] * rad * self.gear_ratios[i] / (2 * math.pi) + self.zero_offsets[i]

    def joint_to_motor_turns_per_s(self, i, rad_s):
        return self.directions[i] * rad_s * self.gear_ratios[i] / (2 * math.pi)

    def motor_turns_to_joint(self, i, turns):
        return (turns - self.zero_offsets[i]) * 2 * math.pi / (self.gear_ratios[i] * self.directions[i])

    def motor_turns_per_s_to_joint(self, i, turns_s):
        return turns_s * 2 * math.pi / (self.gear_ratios[i] * self.directions[i])

    def set_control_mode(self, i, mode):
        # only sent when the commanded mode changes, so position <-> velocity switching is free
        if self.control_mode[i] != mode:
            self.send(i, odp.set_controller_mode(mode))
            self.control_mode[i] = mode

    def send_vel(self, i, vel_turns):
        self.set_control_mode(i, odp.CONTROL_MODE_VELOCITY)
        self.send(i, odp.set_input_vel(vel_turns))
        self.last_vel_sent[i] = vel_turns

    def zero_all(self):
        for i in range(2):
            if self.active[i] and self.fb[i].alive(self.hb_timeout):
                self.send_vel(i, 0.0)

    # ----------------------------------------------------------------- commands
    def arm_position_command(self, msg):
        if not self.accepting():
            self.get_logger().warning("ignoring arm command: not all active ODrives are ready",
                                      throttle_duration_sec=2.0)
            return
        self.last_cmd_time = time.monotonic()
        self.timed_out = False

        for i, (pos, vel) in enumerate(((msg.pos1, msg.vel1), (msg.pos2, msg.vel2))):
            if not self.active[i]:
                continue
            vel_turns = self.joint_to_motor_turns_per_s(i, vel)

            if msg.pos_vel:
                # position control: Set_Input_Pos '<fhh' = pos [turns], Vel_FF, Torque_FF.
                # Vel_FF is int16 scaled by input_vel_scale (1000 -> 0.001 turns/s per LSB);
                # placo gives no torque, so Torque_FF = 0.
                self.set_control_mode(i, odp.CONTROL_MODE_POSITION)
                vel_ff = max(-32768, min(32767, round(vel_turns * 1000)))
                self.send(i, (arb.set_input_pos,
                              list(struct.pack('<fhh', self.joint_to_motor_turns(i, pos), vel_ff, 0))))
                self.last_vel_sent[i] = 0.0
            else:
                self.send_vel(i, vel_turns)

    # --------------------------------------------------------------- supervisor
    def supervisor(self):
        now = time.monotonic()
        log = self.get_logger()

        for i in range(2):
            if not self.active[i]:
                continue
            fb = self.fb[i]
            name = f"{JOINT_NAMES[i]} (node {self.nodes[i]})"

            if self.state[i] == 'arming':
                if not fb.alive(self.hb_timeout):
                    log.warning(f"{name}: no heartbeat", throttle_duration_sec=5.0)
                elif self.axis_ready(i):
                    self.state[i] = 'armed'
                    log.info(f"{name}: in closed-loop velocity control")
                elif now - self.last_arm_attempt[i] >= self.arm_retry:
                    self.last_arm_attempt[i] = now
                    if fb.axis_error:
                        log.warning(f"{name}: clearing errors {odp.decode_errors(fb.axis_error)}")
                        self.send(i, odp.clear_errors())
                    self.control_mode[i] = None           # force the mode frame to be resent
                    self.send_vel(i, 0.0)
                    self.send(i, odp.set_axis_state(odp.AXIS_STATE_CLOSED_LOOP_CONTROL))
                    log.info(f"{name}: requesting closed loop ({fb.describe()})", throttle_duration_sec=5.0)

            elif self.state[i] == 'armed' and not self.axis_ready(i):
                self.state[i] = 'fault'
                reason = fb.describe() if fb.alive(self.hb_timeout) else 'heartbeat lost'
                log.error(f"{name}: FAULT, {reason}. Stopping all joints. "
                          f"Fix it, then: ros2 service call /ODrive_CAN/rearm std_srvs/srv/Trigger")
                self.zero_all()

        # stop moving if the commander went quiet (velocity mode only; position mode holds)
        if self.accepting() and not self.timed_out and (
                self.last_cmd_time is None or now - self.last_cmd_time > self.cmd_timeout):
            self.timed_out = True
            if any(v != 0.0 for v in self.last_vel_sent):
                log.warning("no arm command for %.2f s, sending velocity 0" % self.cmd_timeout)
            for i in range(2):
                if self.active[i] and self.control_mode[i] == odp.CONTROL_MODE_VELOCITY:
                    self.send_vel(i, 0.0)

        self.publish_status()

    def publish_status(self):
        s = BLDCStatus()
        acc = self.accepting()
        for i, suffix in enumerate(('1', '2')):
            fb = self.fb[i]
            setattr(s, 'ready' + suffix, bool(self.active[i] and acc and self.axis_ready(i)))
            setattr(s, 'alive' + suffix, bool(fb.alive(self.hb_timeout)))
            setattr(s, 'axis_state' + suffix, int(fb.axis_state))
            setattr(s, 'axis_error' + suffix, int(fb.axis_error))
            setattr(s, 'procedure_result' + suffix, int(fb.procedure_result))
            setattr(s, 'pos' + suffix, float(self.motor_turns_to_joint(i, fb.pos_turns)))
            setattr(s, 'vel' + suffix, float(self.motor_turns_per_s_to_joint(i, fb.vel_turns)))
        self.status_pub.publish(s)

    def rearm_callback(self, request, response):
        for i in range(2):
            if self.active[i]:
                self.state[i] = 'arming'
                self.last_arm_attempt[i] = 0.0
        self.timed_out = True
        response.success = True
        response.message = 're-arming; watch arm_bldc_status / the log for closed loop'
        self.get_logger().info("re-arm requested")
        return response

    def received_callback(self, msg: CanMessage):
        for fb in self.fb:
            if fb.update(msg):
                return

    def shutdown(self):
        self.get_logger().info("shutting down: velocity 0 to all ODrives")
        try:
            self.zero_all()
            time.sleep(0.1)  # let the frames get out
        except Exception as e:
            self.get_logger().error(f"could not send stop on shutdown: {e!r}")


def main(args=None):
    # keep the context alive on Ctrl-C so shutdown() can still publish the velocity-0 frames
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ODriveCan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
