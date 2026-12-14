"""arm_cmd: send one ArmCommand to odrive_can from the terminal (see ArmCommand.msg).

    ros2 run arm_control arm_cmd <shoulder|elbow|both> <cmd> [value] [current]

Streamed commands (free, open_loop, velocity, position) are repeated until Ctrl-C, then idle.
    arm_cmd elbow free                   # brake released (axis idle) until Ctrl-C
    arm_cmd both idle                    # brakes engaged
    arm_cmd shoulder open_loop 2 1.5     # lock-in spin 2 motor turn/s at 1.5 A (max 2 A)
    arm_cmd elbow velocity -10           # 10 deg/s counter-clockwise
    arm_cmd both zero                    # links are vertical now
    arm_cmd shoulder position 30
    arm_cmd elbow upload ~/Downloads/odrive_configs/elbow_wo_spi.json
    arm_cmd shoulder spi 1               # SPI encoder attached (0 = onboard)
    arm_cmd both kill
"""
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from general_interfaces.msg import ArmCommand

STREAMED = ('free', 'open_loop', 'velocity', 'position')


def main():
    argv = remove_ros_args(sys.argv)[1:]
    if len(argv) < 2:
        print(__doc__)
        sys.exit(1)
    msg = ArmCommand(joint=argv[0], cmd=argv[1])
    if msg.cmd == 'upload':
        with open(os.path.expanduser(argv[2])) as f:
            msg.text = f.read()
    else:
        msg.value = float(argv[2]) if len(argv) > 2 else 0.0
        msg.current = float(argv[3]) if len(argv) > 3 else 0.0

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_cmd')
    pub = node.create_publisher(ArmCommand, 'arm_cmd', 10)
    deadline = time.monotonic() + 3.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        time.sleep(0.05)
    if pub.get_subscription_count() == 0:
        print('odrive_can is not running (nobody subscribes to arm_cmd)')
    try:
        pub.publish(msg)
        while msg.cmd in STREAMED:
            time.sleep(0.1)
            pub.publish(msg)
    except KeyboardInterrupt:
        pub.publish(ArmCommand(joint=msg.joint, cmd='idle'))
    time.sleep(0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
