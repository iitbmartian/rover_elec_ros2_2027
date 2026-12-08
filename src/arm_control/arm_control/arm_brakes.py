"""arm_brakes: the ONLY process that uses the odrive python package. It just drives the brake GPIO.

Everything else (velocity, axis state, calibration) goes over CANSimple through can_controller.
Do not run anything else that imports odrive / runs odrivetool while this node is up.

Topics
  sub  arm_brake_commands (general_interfaces/ArmBrake)       brake1 = shoulder, brake2 = elbow
  pub  arm_brake_state    (general_interfaces/ArmBrakeState)  what is actually applied (10 Hz)
  pub  can_bus_to_controller / sub can_messages_received      only for serial-number discovery

Behaviour
  * Safe default: every brake is ENGAGED until someone asks for it to be released.
  * A release is a lease: it only lasts `release_timeout_s` after the last ArmBrake message that
    asked for it. Commanders (arm_test, arm_calibrate) re-publish continuously, so if they die the
    brakes re-engage on their own. Set release_timeout_s:=0.0 to disable (one-shot releases).
  * Each ODrive has its own worker thread. A missing ODrive never blocks the other one.
  * Serial numbers: if `serials` has '' for a joint, the serial is discovered by sending a CAN
    Address request to that joint's node id (via can_controller) and is logged so you can pin it.
    After connecting, axis0.config.can.node_id is checked against the expected node id.
  * The desired GPIO level is re-written every `keepalive_s`. That doubles as a link check: if it
    fails (e.g. ODrive rebooted after save_configuration), the node reconnects and re-applies.
"""
import threading
import time

import odrive
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from can_interfaces.msg import CanMessage
from general_interfaces.msg import ArmBrake, ArmBrakeState
import can_controller.arbitration_id as arb
import can_controller.odrive_protocol as odp

JOINT_NAMES = ('shoulder', 'elbow')

# the odrive package's discovery is not something we want two threads doing at once
_find_lock = threading.Lock()


class ArmBrakes(Node):
    def __init__(self):
        super().__init__('Arm_Brakes')

        self.declare_parameter('node_ids', [arb.BLDC1, arb.BLDC2])   # [shoulder, elbow]
        self.declare_parameter('serials', ['', ''])                  # '' = discover over CAN
        self.declare_parameter('interface', 'can:can0')
        self.declare_parameter('brake_gpio', 6)                      # G06
        self.declare_parameter('engaged_level', True)                # GPIO level that ENGAGES the brake
        self.declare_parameter('release_timeout_s', 1.0)
        self.declare_parameter('keepalive_s', 0.25)
        self.declare_parameter('connect_timeout', 3.0)               # s, per find_sync attempt
        self.declare_parameter('retry_period', 1.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.node_ids = list(p('node_ids'))
        self.serials = [s.strip().upper() for s in p('serials')]
        self.interface = p('interface')
        self.brake_gpio = p('brake_gpio')
        self.engaged_level = p('engaged_level')
        self.release_timeout = p('release_timeout_s')
        self.keepalive = p('keepalive_s')
        self.connect_timeout = p('connect_timeout')
        self.retry_period = p('retry_period')

        self.lock = threading.Lock()
        self.discovered = [None, None]          # serial strings found over CAN
        self.desired_engaged = [True, True]
        self.release_until = [0.0, 0.0]         # monotonic time a release lease expires
        self.applied = [None, None]             # last level written successfully (engaged bool)
        self.last_ok = [0.0, 0.0]               # monotonic time of last successful GPIO write
        self.wake = [threading.Event(), threading.Event()]
        self.fb = [odp.AxisFeedback(n) for n in self.node_ids]

        self.can_bus = self.create_publisher(CanMessage, 'can_bus_to_controller', 10)
        self.create_subscription(CanMessage, 'can_messages_received', self.can_callback, 100)
        self.create_subscription(ArmBrake, 'arm_brake_commands', self.brake_command_callback, 10)
        self.state_pub = self.create_publisher(ArmBrakeState, 'arm_brake_state', 10)
        self.create_timer(0.1, self.publish_state)
        self.create_timer(1.0, self.request_addresses)

        self.get_logger().info(
            f"brake GPIO {self.brake_gpio}, engaged level {self.engaged_level}, "
            f"node ids shoulder={self.node_ids[0]} elbow={self.node_ids[1]}")
        for i in range(2):
            threading.Thread(target=self.worker, args=(i,), daemon=True).start()

    # ------------------------------------------------------------- discovery
    def request_addresses(self):
        for i in range(2):
            if not self.serials[i] and self.discovered[i] is None:
                m = CanMessage()
                m.nodeid = self.node_ids[i]
                m.msgtype = arb.address_odr
                m.rtr = True
                m.data = []
                self.can_bus.publish(m)

    def can_callback(self, msg):
        if msg.msgtype != arb.address_odr:
            return
        for i, fb in enumerate(self.fb):
            if fb.update(msg) and fb.serial is not None:
                s = odp.serial_to_str(fb.serial)
                with self.lock:
                    new = self.discovered[i] != s
                    self.discovered[i] = s
                if new:
                    self.get_logger().info(
                        f"{JOINT_NAMES[i]}: node {self.node_ids[i]} reports serial {s} "
                        f"(decimal {fb.serial}). Pin it with -p serials:=\"['..','..']\" to skip discovery")

    def serial_for(self, i):
        with self.lock:
            return self.serials[i] or self.discovered[i]

    # -------------------------------------------------------------- commands
    def brake_command_callback(self, msg):
        now = time.monotonic()
        with self.lock:
            for i, engaged in enumerate((msg.brake1, msg.brake2)):
                self.desired_engaged[i] = bool(engaged)
                if not engaged:
                    self.release_until[i] = now + self.release_timeout
        for e in self.wake:
            e.set()

    def target_engaged(self, i):
        with self.lock:
            if self.desired_engaged[i]:
                return True
            if self.release_timeout > 0.0 and time.monotonic() > self.release_until[i]:
                return True   # lease expired
            return False

    # ---------------------------------------------------------------- worker
    def worker(self, i):
        log = self.get_logger()
        name = f"{JOINT_NAMES[i]} (node {self.node_ids[i]})"
        while rclpy.ok():
            serial = self.serial_for(i)
            if not serial:
                log.info(f"{name}: waiting for serial number over CAN (is can_controller running?)",
                         throttle_duration_sec=10.0)
                time.sleep(0.5)
                continue

            odrv = self.connect(i, name, serial)
            if odrv is None:
                time.sleep(self.retry_period)
                continue

            self.drive_gpio(i, name, odrv)   # returns when the link fails
            with self.lock:
                self.applied[i] = None
            log.error(f"{name}: lost ODrive {serial}, reconnecting")
            time.sleep(self.retry_period)

    def connect(self, i, name, serial):
        log = self.get_logger()
        try:
            with _find_lock:
                odrv = odrive.find_sync(serial, interfaces=[self.interface], timeout=self.connect_timeout)
        except TimeoutError:
            log.info(f"{name}: ODrive {serial} not found on {self.interface} yet, retrying",
                     throttle_duration_sec=10.0)
            return None
        except Exception as e:
            log.error(f"{name}: error connecting to ODrive {serial}: {e!r}", throttle_duration_sec=5.0)
            return None

        try:
            node_id = int(odrv.axis0.config.can.node_id)
        except Exception as e:
            log.error(f"{name}: connected to {serial} but could not read node_id: {e!r}")
            return None
        if node_id != self.node_ids[i]:
            log.error(f"{name}: ODrive {serial} has CAN node_id {node_id}, expected {self.node_ids[i]}. "
                      f"Not using it for this brake. Check the serials parameter.")
            with self.lock:
                if self.discovered[i] == serial:
                    self.discovered[i] = None
            return None
        log.info(f"{name}: ODrive {serial} connected")
        return odrv

    def drive_gpio(self, i, name, odrv):
        log = self.get_logger()
        while rclpy.ok():
            engaged = self.target_engaged(i)
            level = engaged if self.engaged_level else not engaged
            try:
                ok = odrv.set_gpio(self.brake_gpio, level)
            except Exception as e:
                log.error(f"{name}: set_gpio failed: {e!r}")
                return
            if ok is False:
                log.error(f"{name}: set_gpio({self.brake_gpio}, {level}) returned False")
                return
            with self.lock:
                if self.applied[i] != engaged:
                    log.info(f"{name}: brake {'ENGAGED' if engaged else 'RELEASED'}")
                self.applied[i] = engaged
                self.last_ok[i] = time.monotonic()
            self.wake[i].wait(self.keepalive)
            self.wake[i].clear()

    # ----------------------------------------------------------------- state
    def publish_state(self):
        now = time.monotonic()
        s = ArmBrakeState()
        with self.lock:
            # a worker stuck inside an odrive call stops refreshing last_ok -> reported disconnected
            conn = [self.applied[i] is not None and now - self.last_ok[i] < 4 * self.keepalive + 0.5
                    for i in range(2)]
            s.brake1_connected, s.brake2_connected = conn
            s.brake1_engaged = bool(self.applied[0]) if conn[0] else True
            s.brake2_engaged = bool(self.applied[1]) if conn[1] else True
        self.state_pub.publish(s)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmBrakes()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # make the workers write ENGAGED one last time before we go
        with node.lock:
            node.desired_engaged = [True, True]
        for e in node.wake:
            e.set()
        time.sleep(3 * node.keepalive)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
