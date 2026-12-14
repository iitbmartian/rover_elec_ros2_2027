"""arm_gui: browser GUI for the shoulder/elbow. Open http://<this machine>:8080

Thin bridge between the page and odrive_can: the page posts ArmCommands, polls arm_status.
Streamed commands (free, open_loop, velocity, position) are repeated at 10 Hz while the page is
open. If the page stops polling for 1 s (tab closed, network gone), they are dropped, so odrive_can
idles the joints and engages the brakes.
"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node

from general_interfaces.msg import ArmCommand, ArmStatus

JOINTS = ('shoulder', 'elbow')
STREAMED = ('free', 'open_loop', 'velocity', 'position')


def plain(v):
    """msg field -> JSON-safe value (numpy arrays to lists, NaN to null)."""
    if hasattr(v, 'tolist'):
        v = v.tolist()
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    return None if isinstance(v, float) and math.isnan(v) else v


class ArmGui(Node):
    def __init__(self):
        super().__init__('arm_gui')
        self.declare_parameter('port', 8080)
        self.pub = self.create_publisher(ArmCommand, 'arm_cmd', 10)
        self.create_subscription(ArmStatus, 'arm_status', self.status_cb, 10)
        self.create_timer(0.1, self.stream)
        self.status = {}
        self.streams = {}          # joint -> ArmCommand being repeated
        self.last_poll = 0.0
        self.lock = threading.Lock()

    def status_cb(self, msg):
        d = {f: plain(getattr(msg, f)) for f in msg.get_fields_and_field_types()}
        d['time'] = time.monotonic()
        self.status = d

    def stream(self):
        with self.lock:
            if time.monotonic() - self.last_poll > 1.0:
                self.streams.clear()
            for msg in self.streams.values():
                self.pub.publish(msg)

    def command(self, d):
        msg = ArmCommand(joint=str(d.get('joint', '')), cmd=str(d.get('cmd', '')),
                         value=float(d.get('value') or 0.0), current=float(d.get('current') or 0.0),
                         text=str(d.get('text', '')))
        joints = JOINTS if msg.joint == 'both' or msg.cmd in ('kill', 'ramp') else (msg.joint,)
        with self.lock:
            for j in joints:
                if msg.cmd in STREAMED:
                    self.streams[j] = ArmCommand(joint=j, cmd=msg.cmd, value=msg.value, current=msg.current)
                elif msg.cmd not in ('zero', 'ramp'):
                    self.streams.pop(j, None)
        self.pub.publish(msg)

    def poll(self):
        with self.lock:
            self.last_poll = time.monotonic()
        s = dict(self.status)
        s['age'] = time.monotonic() - s['time'] if s else None
        return s


def make_handler(node, page):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, body, ctype='application/json'):
            body = body.encode()
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/status':
                self.reply(json.dumps(node.poll()))
            else:
                self.reply(page, 'text/html')

        def do_POST(self):
            d = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            node.command(d)
            self.reply('{}')

        def log_message(self, *args):
            pass
    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = ArmGui()
    with open(os.path.join(get_package_share_directory('arm_control'), 'web', 'gui.html')) as f:
        page = f.read()
    port = node.get_parameter('port').value
    server = ThreadingHTTPServer(('0.0.0.0', port), make_handler(node, page))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'GUI on http://0.0.0.0:{port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    server.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
