"""arm_test: send constant joint-velocity setpoints to the shoulder and elbow.

Velocities are JOINT rad/s (odrive_can converts them to motor turns/s with gear_ratios/directions).

Run (with can_controller, odrive_can and arm_brakes up, see arm_bringup.launch.py):
    ros2 run arm_control arm_test --ros-args -p shoulder_vel:=0.1 -p elbow_vel:=0.0
Change while running:
    ros2 param set /arm_test shoulder_vel -0.1
    ros2 param set /arm_test elbow_vel 0.05
    ros2 param set /arm_test shoulder_vel 0.0      # stop (brake engages after engage_delay_s)

Per joint, every tick:
  * ODrive not ready (from arm_bldc_status)        -> velocity 0, brake ENGAGED immediately
  * setpoint != 0 and ODrive ready                 -> ask arm_brakes to RELEASE; velocity is held at
                                                      0 until arm_brake_state confirms the release,
                                                      then the setpoint is sent
  * setpoint == 0                                  -> velocity 0 now, brake ENGAGED once the joint has
                                                      been commanded 0 for engage_delay_s
  * status/brake feedback older than feedback_timeout_s is treated as "not ready"/"not released".
Ctrl-C: velocity 0, wait engage_delay_s, engage both brakes, exit.
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult

from can_interfaces.msg import BLDCPositionCommand, BLDCStatus
from general_interfaces.msg import ArmBrake, ArmBrakeState

JOINTS = ('shoulder', 'elbow')


class ArmTest(Node):
    def __init__(self):
        super().__init__('arm_test')
        self.declare_parameter('shoulder_vel', 0.0)      # rad/s, adjustable live
        self.declare_parameter('elbow_vel', 0.0)         # rad/s, adjustable live
        self.declare_parameter('max_vel', 0.5)           # rad/s, setpoints above this are rejected
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('engage_delay_s', 0.3)
        self.declare_parameter('feedback_timeout_s', 0.5)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.max_vel = float(p('max_vel'))
        self.engage_delay = float(p('engage_delay_s'))
        self.fb_timeout = float(p('feedback_timeout_s'))
        self.setpoint = [0.0, 0.0]
        for i, j in enumerate(JOINTS):
            v = float(p(f'{j}_vel'))
            if abs(v) > self.max_vel:
                raise ValueError(f'{j}_vel {v} exceeds max_vel {self.max_vel}')
            self.setpoint[i] = v

        self.status = None
        self.status_time = 0.0
        self.brake = None
        self.brake_time = 0.0
        self.last_moving = [0.0, 0.0]      # last time joint i had a non-zero setpoint and was allowed to move
        self.brake_cmd = [True, True]      # True = engaged

        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.cmd_pub = self.create_publisher(BLDCPositionCommand, 'arm_position_commands', 10)
        self.brake_pub = self.create_publisher(ArmBrake, 'arm_brake_commands', 10)
        self.create_subscription(BLDCStatus, 'arm_bldc_status', self.status_cb, 10)
        self.create_subscription(ArmBrakeState, 'arm_brake_state', self.brake_cb, 10)
        self.create_timer(1.0 / p('rate_hz'), self.tick)
        self.create_timer(1.0, self.report)
        self.get_logger().info(f'setpoints: shoulder {self.setpoint[0]} rad/s, elbow {self.setpoint[1]} rad/s')

    def on_set_parameters(self, params):
        for prm in params:
            if prm.name in ('shoulder_vel', 'elbow_vel'):
                v = float(prm.value)
                if abs(v) > self.max_vel:
                    return SetParametersResult(successful=False, reason=f'|{v}| > max_vel {self.max_vel}')
        for prm in params:
            if prm.name in ('shoulder_vel', 'elbow_vel'):
                i = JOINTS.index(prm.name.split('_')[0])
                self.setpoint[i] = float(prm.value)
                self.get_logger().info(f'{JOINTS[i]} setpoint -> {self.setpoint[i]} rad/s')
        return SetParametersResult(successful=True)

    def status_cb(self, msg):
        self.status, self.status_time = msg, time.monotonic()

    def brake_cb(self, msg):
        self.brake, self.brake_time = msg, time.monotonic()

    def joint_ready(self, i, now):
        if self.status is None or now - self.status_time > self.fb_timeout:
            return False
        return bool(self.status.ready1 if i == 0 else self.status.ready2)

    def brake_released(self, i, now):
        b = self.brake
        if b is None or now - self.brake_time > self.fb_timeout:
            return False
        conn, eng = (b.brake1_connected, b.brake1_engaged) if i == 0 else (b.brake2_connected, b.brake2_engaged)
        return conn and not eng

    def tick(self):
        now = time.monotonic()
        vel_out = [0.0, 0.0]
        for i in range(2):
            ready = self.joint_ready(i, now)
            sp = self.setpoint[i]
            if not ready:
                self.brake_cmd[i] = True
                if sp != 0.0:
                    self.get_logger().warning(f'{JOINTS[i]}: ODrive not ready, holding brake',
                                              throttle_duration_sec=3.0)
            elif sp != 0.0:
                self.brake_cmd[i] = False
                if self.brake_released(i, now):
                    vel_out[i] = sp
                    self.last_moving[i] = now
                else:
                    self.get_logger().info(f'{JOINTS[i]}: waiting for brake release',
                                           throttle_duration_sec=2.0)
            elif now - self.last_moving[i] >= self.engage_delay:
                self.brake_cmd[i] = True
        self.publish(vel_out, self.brake_cmd)

    def publish(self, vel, brakes):
        cmd = BLDCPositionCommand()
        cmd.pos_vel = False
        cmd.vel1, cmd.vel2 = float(vel[0]), float(vel[1])
        if self.status is not None:   # informational only (RViz bridge)
            cmd.pos1, cmd.pos2 = self.status.pos1, self.status.pos2
        self.cmd_pub.publish(cmd)
        b = ArmBrake()
        b.brake1, b.brake2 = bool(brakes[0]), bool(brakes[1])
        self.brake_pub.publish(b)

    def report(self):
        now = time.monotonic()
        parts = []
        for i in range(2):
            meas = '?'
            if self.status is not None and now - self.status_time < self.fb_timeout:
                meas = f'{(self.status.vel1 if i == 0 else self.status.vel2):+.3f}'
            parts.append(f'{JOINTS[i]}: sp {self.setpoint[i]:+.3f} meas {meas} rad/s '
                         f'ready={self.joint_ready(i, now)} brake={"REL" if self.brake_released(i, now) else "ENG"}')
        self.get_logger().info(' | '.join(parts))

    def stop(self):
        self.get_logger().info('stopping: velocity 0, then engaging brakes')
        t_end = time.monotonic() + self.engage_delay
        while time.monotonic() < t_end:
            self.publish([0.0, 0.0], self.brake_cmd)   # keep current brake lease while decelerating
            time.sleep(0.05)
        for _ in range(5):
            self.publish([0.0, 0.0], [True, True])
            time.sleep(0.05)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception as e:
            node.get_logger().error(f'stop failed: {e!r}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
