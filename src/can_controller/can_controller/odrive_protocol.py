"""ODrive CANSimple helpers (firmware 0.6.x) used by odrive_can.

Arbitration id = node_id << 5 | cmd_id, which is exactly what arbitration_id.make_arbitration_id
builds, so ODrive frames go through can_controller like everything else.
"""
import struct
import time

import can_controller.arbitration_id as arb

# AxisState
AXIS_STATE_UNDEFINED = 0
AXIS_STATE_IDLE = 1
AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3
AXIS_STATE_MOTOR_CALIBRATION = 4
AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 7
AXIS_STATE_CLOSED_LOOP_CONTROL = 8
AXIS_STATE_LOCKIN_SPIN = 9
AXIS_STATE_HARMONIC_CALIBRATION = 15

AXIS_STATE_NAMES = {
    0: 'UNDEFINED', 1: 'IDLE', 2: 'STARTUP_SEQUENCE', 3: 'FULL_CALIBRATION_SEQUENCE',
    4: 'MOTOR_CALIBRATION', 6: 'ENCODER_INDEX_SEARCH', 7: 'ENCODER_OFFSET_CALIBRATION',
    8: 'CLOSED_LOOP_CONTROL', 9: 'LOCKIN_SPIN', 10: 'ENCODER_DIR_FIND', 11: 'HOMING',
    12: 'ENCODER_HALL_POLARITY_CALIBRATION', 13: 'ENCODER_HALL_PHASE_CALIBRATION',
    14: 'ANTICOGGING_CALIBRATION', 15: 'HARMONIC_CALIBRATION', 16: 'HARMONIC_CALIBRATION_COMMUTATION',
}

# ProcedureResult
PROCEDURE_RESULT_SUCCESS = 0
PROCEDURE_RESULT_BUSY = 1
PROCEDURE_RESULT_NAMES = {
    0: 'SUCCESS', 1: 'BUSY', 2: 'CANCELLED', 3: 'DISARMED', 4: 'NO_RESPONSE',
    5: 'POLE_PAIR_CPR_MISMATCH', 6: 'PHASE_RESISTANCE_OUT_OF_RANGE', 7: 'PHASE_INDUCTANCE_OUT_OF_RANGE',
    8: 'UNBALANCED_PHASES', 9: 'INVALID_MOTOR_TYPE', 10: 'ILLEGAL_HALL_STATE', 11: 'TIMEOUT',
    12: 'HOMING_WITHOUT_ENDSTOP', 13: 'INVALID_STATE', 14: 'NOT_CALIBRATED', 15: 'NOT_CONVERGED',
}

# ControlMode / InputMode
CONTROL_MODE_VELOCITY = 2
CONTROL_MODE_POSITION = 3
INPUT_MODE_PASSTHROUGH = 1
INPUT_MODE_VEL_RAMP = 2
INPUT_MODE_TRAP_TRAJ = 5

# Reboot actions
REBOOT_ACTION_REBOOT = 0
REBOOT_ACTION_SAVE = 1

# ODriveError flags (active_errors / disarm_reason / heartbeat Axis_Error)
ODRIVE_ERRORS = {
    0x1: 'INITIALIZING', 0x2: 'SYSTEM_LEVEL', 0x4: 'TIMING_ERROR', 0x8: 'MISSING_ESTIMATE',
    0x10: 'BAD_CONFIG', 0x20: 'DRV_FAULT', 0x40: 'MISSING_INPUT', 0x100: 'DC_BUS_OVER_VOLTAGE',
    0x200: 'DC_BUS_UNDER_VOLTAGE', 0x400: 'DC_BUS_OVER_CURRENT', 0x800: 'DC_BUS_OVER_REGEN_CURRENT',
    0x1000: 'CURRENT_LIMIT_VIOLATION', 0x2000: 'MOTOR_OVER_TEMP', 0x4000: 'INVERTER_OVER_TEMP',
    0x8000: 'VELOCITY_LIMIT_VIOLATION', 0x10000: 'POSITION_LIMIT_VIOLATION',
    0x1000000: 'WATCHDOG_TIMER_EXPIRED', 0x2000000: 'ESTOP_REQUESTED', 0x4000000: 'SPINOUT_DETECTED',
    0x8000000: 'BRAKE_RESISTOR_DISARMED', 0x10000000: 'THERMISTOR_DISCONNECTED',
    0x40000000: 'CALIBRATION_ERROR',
}


def decode_errors(code):
    if not code:
        return 'none'
    names = [name for bit, name in ODRIVE_ERRORS.items() if code & bit]
    unknown = code & ~sum(ODRIVE_ERRORS)
    if unknown:
        names.append(f'UNKNOWN({unknown:#x})')
    return f'{code:#x} [' + ', '.join(names) + ']'


def state_name(s):
    return AXIS_STATE_NAMES.get(s, str(s))


def result_name(r):
    return PROCEDURE_RESULT_NAMES.get(r, str(r))


def as_bytes(data):
    # CanMessage.data is int32[] with one element per byte
    return bytes(x & 0xFF for x in data)


class AxisFeedback:
    """Latest heartbeat / encoder estimate from one ODrive, updated from can_messages_received."""

    def __init__(self, node_id):
        self.node_id = node_id
        self.axis_error = 0
        self.axis_state = AXIS_STATE_UNDEFINED
        self.procedure_result = PROCEDURE_RESULT_SUCCESS
        self.last_heartbeat = None   # time.monotonic()
        self.heartbeat_count = 0
        self.pos_turns = 0.0
        self.vel_turns = 0.0
        self.last_encoder = None
        self.serial = None           # from an Address reply, int

    def update(self, msg):
        """Feed a CanMessage. Returns True if it was from this ODrive and understood."""
        if msg.nodeid != self.node_id or msg.rtr:
            return False
        data = as_bytes(msg.data)
        if msg.msgtype == arb.heartbeat_odr and len(data) >= 6:
            self.axis_error = struct.unpack_from('<I', data, 0)[0]
            self.axis_state = data[4]
            self.procedure_result = data[5]
            self.last_heartbeat = time.monotonic()
            self.heartbeat_count += 1
            return True
        if msg.msgtype == arb.encoder_estimates and len(data) >= 8:
            self.pos_turns, self.vel_turns = struct.unpack_from('<ff', data, 0)
            self.last_encoder = time.monotonic()
            return True
        if msg.msgtype == arb.address_odr and len(data) >= 7 and data[0] == self.node_id:
            self.serial = int.from_bytes(data[1:7], 'little')
            return True
        return False

    def alive(self, timeout):
        return self.last_heartbeat is not None and time.monotonic() - self.last_heartbeat < timeout

    def describe(self):
        return (f'state={state_name(self.axis_state)} errors={decode_errors(self.axis_error)} '
                f'procedure_result={result_name(self.procedure_result)}')


def serial_to_str(serial):
    """Format a 48-bit serial the way the odrive package / odrivetool print it (12 hex digits)."""
    return f'{serial:012X}'


# ---- payload builders: each returns (msgtype, data list) ----
def set_axis_state(state):
    return arb.set_axis_state, list(struct.pack('<I', state))


def set_controller_mode(control_mode, input_mode=INPUT_MODE_PASSTHROUGH):
    return arb.set_controller_mode, list(struct.pack('<II', control_mode, input_mode))


def set_input_pos(pos_turns):
    # '<fhh': pos [turns], Vel_FF, Torque_FF (both 0)
    return arb.set_input_pos, list(struct.pack('<fhh', pos_turns, 0, 0))


def set_input_vel(vel_turns_s, torque_ff=0.0):
    return arb.set_input_vel, list(struct.pack('<ff', vel_turns_s, torque_ff))


def clear_errors():
    return arb.clear_errors, [0]


def reboot(action=REBOOT_ACTION_REBOOT):
    return arb.reboot, [action]
