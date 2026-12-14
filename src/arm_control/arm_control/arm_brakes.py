"""arm_brakes: the only process that uses the odrive python package (run it with ~/odrive_venv).

brake1 = shoulder (CAN node 6), brake2 = elbow (CAN node 5), on can1. Each ODrive has its own thread,
so a missing ODrive never blocks the other one. GPIO 6 HIGH = brake released, LOW = engaged.
  * Brakes are engaged until someone asks for a release on arm_brake_commands.
  * A release only lasts release_timeout s after the last message asking for it.
  * If an ODrive is lost (e.g. it rebooted after a save), the thread reconnects.
  * Serial numbers are asked for over CAN (Address frame), unless given in the `serials` parameter.
Service arm_odrive_config (general_interfaces/OdriveConfig): write ODrive properties (config
upload, encoder selection, lock-in and ramp settings), optionally save_configuration().
"""
import json
import threading
import time

import odrive
from odrive.utils import restore_config
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from can_interfaces.msg import CanMessage
from general_interfaces.msg import ArmBrake, ArmBrakeState
from general_interfaces.srv import OdriveConfig
import can_controller.arbitration_id as arb

BRAKE_NAMES = ('brake 1 (shoulder)', 'brake 2 (elbow)')
find_lock = threading.Lock()  # one odrive.find_sync at a time


class ArmBrakes(Node):
    def __init__(self):
        super().__init__('Arm_Brakes')

        self.declare_parameter('serials', ['', ''])
        self.serials = list(self.get_parameter('serials').value)

        self.interface = 'can:can1'
        self.brake_gpio = 6
        self.release_timeout = 1.0
        self.connect_timeout = 3.0

        self.node_ids = [arb.BLDC1, arb.BLDC2]
        self.release_until = [0.0, 0.0]   # brake i is released while time.monotonic() < this
        self.connected = [False, False]
        self.engaged = [True, True]       # what is actually written to the GPIO
        self.odrv = [None, None]

        self.create_subscription(ArmBrake, 'arm_brake_commands', self.brake_command_callback, 10)
        self.state_pub = self.create_publisher(ArmBrakeState, 'arm_brake_state', 10)
        self.create_timer(0.1, self.publish_state)
        # own callback group: a slow config write must not hold up brake commands
        self.create_service(OdriveConfig, 'arm_odrive_config', self.config_callback,
                            callback_group=MutuallyExclusiveCallbackGroup())

        # serial discovery: an ODrive answers an Address request with its node ID + 6-byte serial
        self.can_pub = self.create_publisher(CanMessage, 'can_bus_to_controller_1', 10)
        self.create_subscription(CanMessage, 'can_messages_received_1', self.address_callback, 100)
        self.create_timer(1.0, self.request_serials)

        for i in range(2):
            threading.Thread(target=self.brake_loop, args=(i,), daemon=True).start()

    def brake_command_callback(self, msg):
        now = time.monotonic()
        for i, engage in enumerate((msg.brake1, msg.brake2)):
            self.release_until[i] = 0.0 if engage else now + self.release_timeout

    def request_serials(self):
        for i in range(2):
            if not self.serials[i]:
                self.can_pub.publish(CanMessage(nodeid=self.node_ids[i], msgtype=arb.address_odr, rtr=True))

    def address_callback(self, msg):
        if msg.msgtype != arb.address_odr or msg.rtr or len(msg.data) < 7 or msg.nodeid not in self.node_ids:
            return
        i = self.node_ids.index(msg.nodeid)
        if not self.serials[i]:
            serial = int.from_bytes(bytes(b & 0xFF for b in msg.data[1:7]), 'little')
            self.serials[i] = f'{serial:012X}'
            self.get_logger().info(f"Node {msg.nodeid} has serial {self.serials[i]}")

    def brake_loop(self, i):
        while rclpy.ok():
            odrv = self.connect(i)
            if odrv is None:
                time.sleep(1.0)
                continue

            last_write = 0.0
            try:
                while rclpy.ok():
                    engage = time.monotonic() >= self.release_until[i]
                    # write on change, and every 0.5 s anyway (re-applies after a reboot, checks the link)
                    if engage != self.engaged[i] or time.monotonic() - last_write > 0.5:
                        odrv.set_gpio(self.brake_gpio, not engage)  # HIGH = released
                        if engage != self.engaged[i]:
                            self.get_logger().info(f"{BRAKE_NAMES[i]}: {'engaged' if engage else 'released'}")
                        self.engaged[i] = engage
                        self.connected[i] = True
                        self.odrv[i] = odrv
                        last_write = time.monotonic()
                    time.sleep(0.02)
            except Exception as e:
                self.get_logger().error(f"{BRAKE_NAMES[i]}: lost ODrive ({e!r}), reconnecting")
            self.odrv[i] = None
            self.connected[i] = False
            self.engaged[i] = True

    def connect(self, i):
        serial = self.serials[i]
        if not serial:
            self.get_logger().info(f"{BRAKE_NAMES[i]}: waiting for serial over CAN", throttle_duration_sec=10.0)
            return None
        try:
            with find_lock:
                odrv = odrive.find_sync(serial, interfaces=[self.interface], timeout=self.connect_timeout)
            node_id = odrv.axis0.config.can.node_id
        except Exception as e:
            self.get_logger().info(f"{BRAKE_NAMES[i]}: ODrive {serial} not available yet ({e!r})",
                                   throttle_duration_sec=10.0)
            return None

        if node_id != self.node_ids[i]:
            self.get_logger().error(f"{BRAKE_NAMES[i]}: ODrive {serial} is CAN node {node_id}, "
                                    f"expected {self.node_ids[i]}. Not using it.")
            return None
        self.get_logger().info(f"{BRAKE_NAMES[i]}: ODrive {serial} connected")
        return odrv

    def config_callback(self, req, res):
        i = req.joint
        deadline = time.monotonic() + 15.0   # e.g. still reconnecting after a reboot
        while self.odrv[i] is None and time.monotonic() < deadline:
            time.sleep(0.1)
        odrv = self.odrv[i]
        if odrv is None:
            res.success, res.message = False, f'{BRAKE_NAMES[i]}: ODrive not connected'
            return res
        try:
            errors = restore_config(odrv, json.loads(req.config_json))   # keeps going past bad keys
        except Exception as e:
            res.success, res.message = False, f'write failed: {e!r}'
            return res
        if req.save:
            try:
                odrv.save_configuration()   # the ODrive reboots; brake_loop reconnects
            except Exception:
                pass
        res.success = not errors
        res.message = '; '.join(errors) if errors else 'ok' + (', saved' if req.save else '')
        log = self.get_logger().warning if errors else self.get_logger().info
        log(f'{BRAKE_NAMES[i]} config write: {res.message}')
        return res

    def publish_state(self):
        self.state_pub.publish(ArmBrakeState(
            brake1_connected=self.connected[0], brake1_engaged=self.engaged[0],
            brake2_connected=self.connected[1], brake2_engaged=self.engaged[1]))


def main(args=None):
    rclpy.init(args=args)
    node = ArmBrakes()

    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
