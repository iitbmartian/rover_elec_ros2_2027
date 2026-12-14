"""odrive_can: the only node that commands the shoulder (node 6) and elbow (node 5) ODrives.

CANSimple on can1 through can_controller_1. Brakes through arm_brakes (arm_brake_commands); the
settings CANSimple can't write (lock-in, ramp rate, encoder selection, config upload) go through
arm_brakes' arm_odrive_config service.

  sub arm_cmd     (general_interfaces/ArmCommand), see the msg file for the commands
  pub arm_status  (general_interfaces/ArmStatus), 10 Hz

Per joint, one mode at a time: idle | free | open_loop | velocity | position | calibrate | busy.
  * Brake released in free, open_loop (vel != 0), velocity (vel != 0), position and calibrate;
    engaged otherwise, immediately. Motion is only sent once arm_brakes confirms the release.
  * Streamed modes (free, open_loop, velocity, position) go back to idle if no command for 0.5 s.
  * If the axis drops out of the expected state, or reports an error: idle (axis IDLE, brake).
  * Angles are joint degrees from the vertical zero. With the onboard encoder the ODrive position
    is in motor turns (GEAR turns per joint turn) and the zero is forgotten whenever the ODrive
    reboots. With the SPI encoder (load side) the position is in joint turns and the zero is kept,
    also across restarts (~/.ros/arm_control.json).
"""
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from can_interfaces.msg import CanMessage
from general_interfaces.msg import ArmBrake, ArmBrakeState, ArmCommand, ArmStatus
from general_interfaces.srv import OdriveConfig
import can_controller.arbitration_id as arb
import can_controller.odrive_protocol as odp

JOINTS = ('shoulder', 'elbow')
NODE_IDS = (arb.BLDC1, arb.BLDC2)
GEAR = (100.0, 25.0)       # motor turns per joint turn
DIRECTION = (1.0, 1.0)     # set to -1.0 for a joint whose positive is not clockwise
OPEN_LOOP_MAX_CURRENT = 2.0
LOCKIN_ACCEL = 20.0        # turn/s^2, as in the saved configs
CMD_TIMEOUT = 0.5
STATE_GRACE = 1.0          # s allowed to reach the requested axis state
STATE_FILE = os.path.expanduser('~/.ros/arm_control.json')

SPI_CONFIG = {             # AS5047P on spi_encoder0 as the load encoder; commutation stays onboard
    'spi_encoder0.config.mode': 2,           # AMS_AS50XX
    'spi_encoder0.config.ncs_gpio': 12,
    'spi_encoder0.config.baudrate': 6750000,  # AS5047P max SCLK is 10 MHz
    'axis0.config.load_encoder': 5,           # SPI_ENCODER0
    'axis0.config.commutation_encoder': 13,   # ONBOARD_ENCODER0
}
ONBOARD_CONFIG = {
    'spi_encoder0.config.mode': 0,
    'axis0.config.load_encoder': 13,
    'axis0.config.commutation_encoder': 13,
}
STREAMED = ('free', 'open_loop', 'velocity', 'position')


class Abort(Exception):
    pass


class ODriveCan(Node):
    def __init__(self):
        super().__init__('ODrive_CAN')
        self.fb = [odp.AxisFeedback(n) for n in NODE_IDS]
        self.mode = ['idle', 'idle']
        self.value = [0.0, 0.0]
        self.current = [0.0, 0.0]
        self.last_cmd = [0.0, 0.0]
        self.entered = [0.0, 0.0]       # when the axis state for the mode was requested
        self.lockin_ready = [None, None]  # (value, current) written to the ODrive for open loop
        self.lockin_sent = [False, False]
        self.pos_sent = [None, None]     # last position target sent
        self.gen = [0, 0]                # bumped on every mode change; running jobs abort on it
        self.was_alive = [False, False]
        self.brake = None
        self.brake_time = 0.0
        self.brake_cmd = [True, True]
        self.message = ''

        self.spi, self.zero, self.ramp = [False, False], [None, None], 360.0
        try:
            with open(STATE_FILE) as f:
                s = json.load(f)
            self.spi, self.ramp = s['spi'], s['ramp']
            self.zero = [z if spi else None for z, spi in zip(s['zero'], self.spi)]
        except (OSError, ValueError, KeyError):
            pass

        self.can_pub = self.create_publisher(CanMessage, 'can_bus_to_controller_1', 50)
        self.brake_pub = self.create_publisher(ArmBrake, 'arm_brake_commands', 10)
        self.status_pub = self.create_publisher(ArmStatus, 'arm_status', 10)
        self.create_subscription(CanMessage, 'can_messages_received_1', self.can_cb, 200)
        self.create_subscription(ArmBrakeState, 'arm_brake_state', self.brake_cb, 10)
        self.create_subscription(ArmCommand, 'arm_cmd', self.cmd_cb, 10)
        self.config_cli = self.create_client(OdriveConfig, 'arm_odrive_config')
        self.create_timer(0.05, self.tick)
        self.create_timer(0.1, self.publish_status)

    # ------------------------------------------------------------------ helpers
    def log(self, text, error=False):
        self.message = text
        (self.get_logger().error if error else self.get_logger().info)(text)

    def send(self, i, msgtype_data):
        msgtype, data = msgtype_data
        self.can_pub.publish(CanMessage(nodeid=NODE_IDS[i], msgtype=msgtype, data=data))

    def ratio(self, i):
        return 1.0 if self.spi[i] else GEAR[i]

    def deg_to_turns(self, i, deg):
        return DIRECTION[i] * deg / 360.0 * self.ratio(i)

    def publish_brakes(self):
        self.brake_pub.publish(ArmBrake(brake1=self.brake_cmd[0], brake2=self.brake_cmd[1]))

    def brake_released(self, i):
        b = self.brake
        if b is None or time.monotonic() - self.brake_time > 0.5:
            return False
        return (b.brake1_connected and not b.brake1_engaged) if i == 0 else \
               (b.brake2_connected and not b.brake2_engaged)

    def save_state(self):
        os.makedirs(os.path.dirname(STATE_FILE), exist_ok=True)
        with open(STATE_FILE, 'w') as f:
            json.dump({'spi': self.spi, 'zero': self.zero, 'ramp': self.ramp}, f)

    def set_mode(self, i, mode):
        self.gen[i] += 1
        self.mode[i] = mode
        self.entered[i] = time.monotonic()
        self.lockin_ready[i] = None
        self.lockin_sent[i] = False
        self.pos_sent[i] = None

    def idle(self, i, reason=None):
        self.set_mode(i, 'idle')
        self.send(i, odp.set_axis_state(odp.AXIS_STATE_IDLE))
        self.brake_cmd[i] = True
        self.publish_brakes()
        if reason:
            self.log(f'{JOINTS[i]}: {reason}', error=True)

    # ------------------------------------------------------------------ input
    def can_cb(self, msg):
        for fb in self.fb:
            if fb.update(msg):
                return

    def brake_cb(self, msg):
        self.brake, self.brake_time = msg, time.monotonic()

    def cmd_cb(self, msg):
        if msg.cmd == 'kill':
            for i in range(2):
                self.idle(i)
            self.log('KILL: both axes IDLE, brakes engaged', error=True)
            return
        if msg.cmd == 'ramp':
            self.ramp = abs(msg.value)
            self.save_state()
            for i in range(2):
                self.apply_ramp(i)
            return
        joints = (0, 1) if msg.joint == 'both' else (JOINTS.index(msg.joint),) if msg.joint in JOINTS else ()
        if not joints:
            self.log(f"unknown joint '{msg.joint}'", error=True)
        for i in joints:
            self.command(i, msg)

    def command(self, i, msg):
        cmd, now = msg.cmd, time.monotonic()
        if cmd in STREAMED and cmd == self.mode[i]:   # same mode, new setpoint
            self.last_cmd[i] = now
            if cmd == 'open_loop' and (msg.value, msg.current) != (self.value[i], self.current[i]):
                self.send(i, odp.set_axis_state(odp.AXIS_STATE_IDLE))
                self.set_mode(i, 'open_loop')
                self.value[i], self.current[i] = msg.value, msg.current
                self.start_job(i, self.setup_lockin)
            self.value[i], self.current[i] = msg.value, msg.current
            return
        if self.mode[i] in ('calibrate', 'busy') and cmd in STREAMED:
            return   # ignore streamed commands until the job is done (idle/kill still work)

        self.value[i], self.current[i], self.last_cmd[i] = msg.value, msg.current, now
        if cmd == 'idle':
            self.idle(i)
        elif cmd == 'free':
            self.idle(i)
            self.set_mode(i, 'free')
        elif cmd == 'velocity':
            self.set_mode(i, 'velocity')
            self.send(i, odp.clear_errors())
            self.send(i, odp.set_input_vel(0.0))
            self.send(i, odp.set_controller_mode(odp.CONTROL_MODE_VELOCITY, odp.INPUT_MODE_VEL_RAMP))
            self.send(i, odp.set_axis_state(odp.AXIS_STATE_CLOSED_LOOP_CONTROL))
        elif cmd == 'position':
            if self.zero[i] is None:
                self.log(f'{JOINTS[i]}: set the vertical zero first', error=True)
                return
            self.set_mode(i, 'position')
            self.send(i, odp.clear_errors())
            self.send(i, odp.set_input_pos(self.fb[i].pos_turns))   # no jump when switching modes
            self.send(i, odp.set_controller_mode(odp.CONTROL_MODE_POSITION, odp.INPUT_MODE_TRAP_TRAJ))
            self.send(i, odp.set_axis_state(odp.AXIS_STATE_CLOSED_LOOP_CONTROL))
        elif cmd == 'open_loop':
            self.idle(i)
            self.set_mode(i, 'open_loop')
            self.start_job(i, self.setup_lockin)
        elif cmd == 'zero':
            if self.fb[i].last_encoder is None or now - self.fb[i].last_encoder > 0.5:
                self.log(f'{JOINTS[i]}: no encoder estimate from the ODrive, zero not set', error=True)
                return
            self.zero[i] = self.fb[i].pos_turns
            self.save_state()
            self.log(f'{JOINTS[i]}: vertical zero set at {self.zero[i]:.4f} turns')
        elif cmd == 'calibrate':
            self.start_job(i, self.calibrate, mode='calibrate')
        elif cmd == 'spi':
            self.start_job(i, self.set_encoder, mode='busy')
        elif cmd == 'upload':
            self.start_job(i, self.upload, mode='busy', arg=msg.text)
        else:
            self.log(f"unknown command '{cmd}'", error=True)

    # ------------------------------------------------------------------ control loop
    def tick(self):
        now = time.monotonic()
        for i in range(2):
            fb, m = self.fb[i], self.mode[i]
            alive = fb.alive(0.5)
            if self.was_alive[i] and not alive:
                if not self.spi[i]:
                    self.zero[i] = None
                if m not in ('idle', 'calibrate', 'busy'):
                    self.idle(i, 'heartbeat lost')
                elif not self.spi[i]:
                    self.log(f'{JOINTS[i]}: ODrive went away, vertical zero cleared')
            if alive and not self.was_alive[i]:
                self.apply_ramp(i)
            self.was_alive[i] = alive
            m = self.mode[i]

            if m in STREAMED and now - self.last_cmd[i] > CMD_TIMEOUT:
                self.idle(i, f'no {m} command for {CMD_TIMEOUT} s')
                continue

            moving = self.value[i] != 0.0
            self.brake_cmd[i] = not (m in ('free', 'position', 'calibrate') or
                                     (m in ('velocity', 'open_loop') and moving))
            released = self.brake_released(i)

            expected = {'velocity': odp.AXIS_STATE_CLOSED_LOOP_CONTROL,
                        'position': odp.AXIS_STATE_CLOSED_LOOP_CONTROL,
                        'open_loop': odp.AXIS_STATE_LOCKIN_SPIN if self.lockin_sent[i] else None}.get(m)
            if expected is not None and now - self.entered[i] > STATE_GRACE and \
                    (not alive or fb.axis_state != expected or fb.axis_error):
                self.idle(i, f'fault in {m}: {fb.describe() if alive else "no heartbeat"}')
                continue

            if m == 'velocity':
                vel = self.deg_to_turns(i, self.value[i]) if released else 0.0
                self.send(i, odp.set_input_vel(vel))
            elif m == 'position' and released and self.pos_sent[i] != self.value[i]:
                # trap_traj plans a smooth move to it; only sent when the target changes
                self.send(i, odp.set_input_pos(self.zero[i] + self.deg_to_turns(i, self.value[i])))
                self.pos_sent[i] = self.value[i]
            elif m == 'open_loop' and moving and released and not self.lockin_sent[i] and \
                    self.lockin_ready[i] == (self.value[i], self.current[i]):
                self.send(i, odp.set_axis_state(odp.AXIS_STATE_LOCKIN_SPIN))
                self.lockin_sent[i] = True
                self.entered[i] = now
        self.publish_brakes()

    def publish_status(self):
        s = ArmStatus(mode=list(self.mode), spi=list(self.spi), ramp_deg_s2=float(self.ramp),
                      message=self.message)
        for i, fb in enumerate(self.fb):
            k = DIRECTION[i] * 360.0 / self.ratio(i)
            s.alive[i] = fb.alive(0.5)
            s.odrive[i] = fb.describe()
            s.pos_turns[i] = fb.pos_turns
            s.angle_deg[i] = math.nan if self.zero[i] is None else (fb.pos_turns - self.zero[i]) * k
            s.vel_deg_s[i] = fb.vel_turns * k
        b = self.brake if self.brake is not None and time.monotonic() - self.brake_time < 0.5 else None
        if b is not None:
            s.brake_engaged = [b.brake1_engaged, b.brake2_engaged]
            s.brake_connected = [b.brake1_connected, b.brake2_connected]
        self.status_pub.publish(s)

    # ------------------------------------------------------------------ jobs (worker threads)
    def start_job(self, i, fn, mode=None, arg=None):
        """Run fn(i, gen[, arg]) on a thread. With a mode, the joint is in that mode while it runs and
        goes idle after. Any mode change (idle, kill, new command) aborts it."""
        if mode is not None:
            self.idle(i)
            self.set_mode(i, mode)
        gen = self.gen[i]

        def run():
            try:
                fn(i, gen) if arg is None else fn(i, gen, arg)
            except Abort as e:
                if self.gen[i] == gen:
                    self.idle(i, f'{fn.__name__} failed: {e}')
            except Exception as e:
                self.idle(i, f'{fn.__name__} crashed: {e!r}')
            else:
                if mode is not None and self.gen[i] == gen:
                    self.idle(i)
        threading.Thread(target=run, daemon=True).start()

    def wait_for(self, i, gen, what, cond, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if (gen is not None and self.gen[i] != gen) or not rclpy.ok():
                raise Abort('interrupted')
            if cond():
                return
            time.sleep(0.05)
        raise Abort(f'timed out waiting for {what} ({self.fb[i].describe()})')

    def write_config(self, i, gen, values, save=False, check=True):
        if not self.config_cli.wait_for_service(timeout_sec=2.0):
            raise Abort('arm_brakes (arm_odrive_config service) is not running')
        fut = self.config_cli.call_async(OdriveConfig.Request(joint=i, config_json=json.dumps(values), save=save))
        self.wait_for(i, gen, 'arm_brakes config write', fut.done, 60.0)
        res = fut.result()
        if check and not res.success:
            raise Abort(res.message)
        return res

    def apply_ramp(self, i):
        """Not tied to a mode (gen None): runs on every heartbeat (re)appearance and 'ramp' command."""
        def run():
            rate = self.ramp / 360.0 * self.ratio(i)
            try:
                self.write_config(i, None, {'axis0.controller.config.vel_ramp_rate': rate})
                self.log(f'{JOINTS[i]}: ramp {self.ramp:g} deg/s^2 = {rate:g} turn/s^2')
            except Abort as e:
                self.log(f'{JOINTS[i]}: could not set the ramp rate: {e}', error=True)
        threading.Thread(target=run, daemon=True).start()

    def setup_lockin(self, i, gen):
        vel = DIRECTION[i] * self.value[i]
        current = min(abs(self.current[i]), OPEN_LOOP_MAX_CURRENT)
        if vel == 0.0:
            return
        self.write_config(i, gen, {
            'axis0.config.general_lockin.current': current,
            'axis0.config.general_lockin.vel': vel,
            'axis0.config.general_lockin.accel': math.copysign(LOCKIN_ACCEL, vel),
            'axis0.config.general_lockin.finish_on_vel': False,
            'axis0.config.general_lockin.finish_on_distance': False,
        })
        if self.gen[i] == gen:
            self.lockin_ready[i] = (self.value[i], self.current[i])
            self.log(f'{JOINTS[i]}: open loop {vel:+g} turn/s at {current:g} A')

    def run_procedure(self, i, gen, state):
        hb_before = self.fb[i].heartbeat_count
        self.send(i, odp.set_axis_state(state))
        fb = self.fb[i]
        self.wait_for(i, gen, f'{odp.state_name(state)} to start', lambda: fb.heartbeat_count > hb_before + 1 and (
            fb.axis_state == state or fb.procedure_result == odp.PROCEDURE_RESULT_BUSY), 3.0)
        self.wait_for(i, gen, f'{odp.state_name(state)} to finish', lambda: fb.axis_state != state and
                      fb.procedure_result != odp.PROCEDURE_RESULT_BUSY, 60.0)
        time.sleep(0.25)   # one more heartbeat so procedure_result is final
        if fb.procedure_result != odp.PROCEDURE_RESULT_SUCCESS or fb.axis_error:
            raise Abort(f'{odp.state_name(state)}: {fb.describe()}')
        self.log(f'{JOINTS[i]}: {odp.state_name(state)} OK')

    def calibrate(self, i, gen):
        self.wait_for(i, gen, 'heartbeat', lambda: self.fb[i].alive(0.5), 3.0)
        self.send(i, odp.clear_errors())
        self.wait_for(i, gen, 'brake release', lambda: self.brake_released(i), 5.0)
        self.run_procedure(i, gen, odp.AXIS_STATE_HARMONIC_CALIBRATION)
        self.run_procedure(i, gen, odp.AXIS_STATE_ENCODER_OFFSET_CALIBRATION)
        self.idle(i)
        self.send(i, odp.reboot(odp.REBOOT_ACTION_SAVE))
        self.log(f'{JOINTS[i]}: calibration done, saved (ODrive reboots)')

    def set_encoder(self, i, gen):
        spi = self.value[i] != 0.0
        self.write_config(i, gen, SPI_CONFIG if spi else ONBOARD_CONFIG, save=True)
        self.spi[i], self.zero[i] = spi, None
        self.save_state()
        self.log(f'{JOINTS[i]}: {"SPI" if spi else "onboard"} encoder saved (ODrive reboots), set the zero again')

    def upload(self, i, gen, text):
        try:
            cfg = json.loads(text)
        except ValueError as e:
            raise Abort(f'bad JSON: {e}')
        cfg['axis0.config.can.node_id'] = NODE_IDS[i]   # never let a file change the node id
        cfg['axis0.commutation_mapper.config.offset_valid'] = True
        cfg['axis0.config.motor.phase_resistance_valid'] = True
        res = self.write_config(i, gen, cfg, save=True, check=False)   # bad keys are skipped, rest saved
        self.log(f'{JOINTS[i]}: config uploaded and saved (ODrive reboots)' +
                 ('' if res.success else f', with errors: {res.message}'), error=not res.success)
        self.spi[i] = cfg.get('axis0.config.load_encoder') == SPI_CONFIG['axis0.config.load_encoder']
        self.zero[i] = None
        self.save_state()

    def shutdown(self):
        for i in range(2):
            self.idle(i)
        time.sleep(0.1)


def main(args=None):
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


if __name__ == '__main__':
    main()
