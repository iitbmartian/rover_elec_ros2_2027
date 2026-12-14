"""
keyboard_joy.py - a minimal sensor_msgs/Joy publisher driven by raw
terminal keypresses, a drop-in replacement for `ros2 run joy joy_node`
when no physical joystick is available (e.g. a keyboard connected
directly to the rpi over SSH/console). wheel_teleop_node.py's own
_on_joy() reads ONLY msg.axes[joy_axis] (default index 0) into a
cached commanded_pwm, after deadzone + pwm_scale - this publishes
exactly that one float, nothing else; everything downstream
(drive_command publish, CMD_TTL_MS firmware safety timeout,
pwm_scale/joy_deadzone params) is unchanged, since wheel_teleop_node.py
itself is never touched.

Same "no control law, direct mapping" philosophy as the rest of this
package (mirrors ROS's own teleop_twist_keyboard UX): each key sets a
FIXED value, held until the next key changes it - not true analog, but
consistent with how a joystick's own full-deflection corners work too:
    a / Left arrow  -> axis = -1.0
    d / Right arrow -> axis = +1.0
    s / space       -> axis =  0.0  (stop)
    q               -> quit (publishes one final 0.0 first, as a
                       safety net, rather than relying on the firmware's
                       own CMD_TTL_MS watchdog to catch a frozen value)

Publishes continuously at publish_rate_hz (not just on keypress) -
necessary because wheel_teleop_node._on_joy() only updates a cached
value; a real joystick driver republishes continuously too, so this
mirrors that rather than wheel_teleop_node.py needing any change.

Usage (replaces `ros2 run joy joy_node` in STEPS.md's terminal D):
    ros2 run wheel_node_test_kf_f411 keyboard_joy
    # or override the published topic / axis slot / rate, if ever needed:
    ros2 run wheel_node_test_kf_f411 keyboard_joy --ros-args -p axis_index:=0 -p joy_topic:=/joy
"""
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


def _decode_escape_sequence(rest):
    """Decodes the 2 bytes following ESC in a common xterm arrow-key
    sequence ('\\x1b[D'/'\\x1b[C') into 'LEFT'/'RIGHT' - a pure helper
    so this mapping is testable without a real terminal. Anything else
    (other escape sequences, a short/incomplete read) maps to None."""
    if rest == '[D':
        return 'LEFT'
    if rest == '[C':
        return 'RIGHT'
    return None


def _key_to_axis(key, current):
    """The actual control law (such as it is): maps one decoded key to
    the new commanded axis value, or returns `current` unchanged for
    any key this node doesn't recognize. Pure/stateless - the real
    state (the currently-held value) lives in the caller, same pattern
    wheel_teleop_node.py's own _to_pwm_bytes() uses elsewhere in this
    package (testable math, separate from the I/O around it)."""
    if key in ('a', 'LEFT'):
        return -1.0
    if key in ('d', 'RIGHT'):
        return 1.0
    if key in ('s', ' '):
        return 0.0
    return current


class KeyboardJoyNode(Node):
    def __init__(self):
        super().__init__('keyboard_joy')
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('axis_index', 0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self._axis_index = self.get_parameter('axis_index').value
        self._value = 0.0
        self._pub = self.create_publisher(
            Joy, self.get_parameter('joy_topic').value, 10)
        rate = self.get_parameter('publish_rate_hz').value
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            'keyboard_joy ready - a/LEFT = -1.0, d/RIGHT = +1.0, '
            's/SPACE = stop, q = quit')

    def _publish(self):
        msg = Joy()
        msg.axes = [0.0] * (self._axis_index + 1)
        msg.axes[self._axis_index] = self._value
        self._pub.publish(msg)

    def set_value(self, value):
        self._value = value


def _read_key(fd):
    """Blocks for exactly one keypress (select() above already
    confirmed data is waiting) - reads an arrow-key escape sequence as
    one logical key ('LEFT'/'RIGHT'/None), or a plain character
    otherwise."""
    ch = sys.stdin.read(1)
    if ch == '\x1b':
        rest = sys.stdin.read(2)
        return _decode_escape_sequence(rest)
    return ch


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardJoyNode()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                key = _read_key(fd)
                if key == 'q':
                    break
                node.set_value(_key_to_axis(key, node._value))
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.set_value(0.0)
        node._publish()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
