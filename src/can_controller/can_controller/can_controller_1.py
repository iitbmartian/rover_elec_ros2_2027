import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from can_interfaces.msg import CanMessage
import can_controller.arbitration_id as arb

import can
import threading
import queue
import time

# TODOS:
# note -> im always assuming that data on the can bus is little endian
# this node is agnostic of everything except the can bus now
# 1. The bus status thing doesn't really work I need to find a better way to do that.
# 2. absolutely cannot have all messages on one can bus topic- split it into multiple either at this level or remove the can messages received
# abstraction entirely and have everything run one level down.

# Parameters:
#   channel   (default can1)       -> use vcan0 for testing without hardware
#   interface (default socketcan)
#   stale_tx_s (default 0.2)       -> queued frames older than this are dropped instead of sent late
#
# SocketCAN lets several processes open the same interface, so this node and the one process
# that uses the odrive python package (arm_brakes) can both be on can1 at the same time.

# testing:
# ttl -> give commands and disconnect ros2 and it should stop
# heartbeat -> test heartbeat (stop everything when heartbeat stops)


class CAN_Controller(Node):
    def __init__(self):
        super().__init__('CAN_Controller_1')

        self.declare_parameter('channel', 'can1')
        self.declare_parameter('interface', 'socketcan')
        self.declare_parameter('stale_tx_s', 0.2)
        channel = self.get_parameter('channel').value
        interface = self.get_parameter('interface').value
        self.stale_tx = self.get_parameter('stale_tx_s').value

        while rclpy.ok():
            try:
                self.bus = can.interface.Bus(channel=channel, interface=interface)
                self.get_logger().info(f"initialized CAN node on {interface}:{channel}")
                break
            except (can.CanError, OSError) as e:
                self.get_logger().error(f"unable to start CAN on {channel}: {e}. retrying in 1 s")
                time.sleep(1.0)

        self.publisher_debug = self.create_publisher(Bool, 'bus_status_1', 10)
        self.can_bus = self.create_subscription(CanMessage, 'can_bus_to_controller_1', self.can_bus_callback, 50)
        self.can_received = self.create_publisher(CanMessage, 'can_messages_received_1', 50)

        self.can_queue = queue.PriorityQueue()
        self.queue_counter = 0
        self.tx_thread = threading.Thread(target=self.can_from_queue, daemon=True)
        self.tx_thread.start()
        self.rx_thread = threading.Thread(target=self.can_receiver, daemon=True)
        self.rx_thread.start()

    def can_bus_callback(self, msg: CanMessage):
        self.transmit_message(msg.nodeid, msg.msgtype, msg.data, rtr=msg.rtr)

    def transmit_message(self, node, msg_type, data, priority=5, rtr=False):
        arbid = arb.make_arbitration_id(node, msg_type)
        if rtr:
            message = can.Message(arbitration_id=arbid, is_extended_id=False, is_remote_frame=True, dlc=0)
        else:
            message = can.Message(arbitration_id=arbid, is_extended_id=False, data=[i & 0xFF for i in data])

        self.queue_counter += 1
        self.can_queue.put((priority, self.queue_counter, time.monotonic(), message))

    def can_from_queue(self):
        while rclpy.ok():
            try:
                priority, counter_no, t_queued, message = self.can_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            debug = Bool()

            try:
                # never send a command late: if the bus was stuck, old velocity commands would
                # otherwise be replayed in a burst once it recovers
                if time.monotonic() - t_queued > self.stale_tx:
                    self.get_logger().warning(
                        f"dropping stale frame on arb id {message.arbitration_id:#x}", throttle_duration_sec=2.0)
                    continue
                self.bus.send(message, timeout=0.05)
                debug.data = True
                self.publisher_debug.publish(debug)

            except can.CanError as e:
                debug.data = False
                self.publisher_debug.publish(debug)
                self.get_logger().error(
                    f"can't transmit {list(message.data)} on arb id {message.arbitration_id:#x}: {e}",
                    throttle_duration_sec=1.0)

            finally:
                self.can_queue.task_done()

    def can_receiver(self):
        while rclpy.ok():
            try:
                msg = self.bus.recv(timeout=0.5)
            except (can.CanError, OSError) as e:
                self.get_logger().error(f"CAN receive error: {e}", throttle_duration_sec=1.0)
                time.sleep(0.1)
                continue
            if msg is None or msg.is_error_frame or msg.is_extended_id:
                continue

            node, msgtype = arb.decode_id(msg.arbitration_id)

            can_message = CanMessage()
            can_message.nodeid = node
            can_message.msgtype = msgtype
            can_message.rtr = bool(msg.is_remote_frame)
            can_message.data = [] if msg.is_remote_frame else list(msg.data)

            self.can_received.publish(can_message)

    def destroy_node(self):
        self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CAN_Controller()

    try: rclpy.spin(node)
    except KeyboardInterrupt: pass

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
