"""
Offline tests for wheel_teleop_node.py's pure logic - same "bind the
real method to a fake SimpleNamespace node" technique the rest of this
project's test suites use, so these exercise the REAL loop()/_on_joy()/
_on_fused()/_switch_wheel_id() code, not a reimplementation.

Needs a built ROS2 env (wheel_node_test_kf_f411_interfaces, and the
REAL can_interfaces from iitbmartian_hasCANstuff - NOT rover_ws's) on
the path to import wheel_teleop_node itself - run via the usual
`colcon build && source install/setup.bash` + pytest.
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from wheel_node_test_kf_f411.wheel_teleop_node import (
    WheelTeleopNode, BRIDGE_WHEEL_ORDER, WHEEL_NAME_TO_ID, COUNTS_PER_REV,
    QUAD_COUNTS_PER_REV, TUNE_EKF_INDEX,
    _to_pwm_bytes, _predict_harmonics_bias_deg, _wrap_deg,
)

FL_BRIDGE_INDEX = BRIDGE_WHEEL_ORDER.index('FL')


def _make_fake_node(joy_axis=0, joy_deadzone=0.05, pwm_scale=1.0, wheel_id='FL'):
    node = SimpleNamespace()
    node.dt = 0.01
    node._params = {'joy_axis': joy_axis, 'joy_deadzone': joy_deadzone, 'pwm_scale': pwm_scale,
                     'wheel_id': wheel_id}
    node.get_parameter = lambda name: SimpleNamespace(value=node._params[name])
    node._commanded_pwm = 0.0
    node._raw_mag_deg = float('nan')
    node._raw_quad_deg = float('nan')
    node._raw_gyro_deg_s = float('nan')
    node._fused_theta_deg_raw = float('nan')
    node._fused_theta_deg_corrected = float('nan')
    node._fused_omega_deg_s = float('nan')
    node._as_ok = False
    node._bno_ok = False
    node._prev_ls = [0, 0]
    node._pending_zero = False
    node._pending_harmonics_cmd = None
    node._harmonics_coeffs = None
    node._accel_axis_a_raw = float('nan')
    node._accel_axis_b_raw = float('nan')
    node._fused_rate_deg_s = float('nan')
    node._current_wheel_id = wheel_id
    node._bridge_index = BRIDGE_WHEEL_ORDER.index(wheel_id)
    node._encoder_sub = None
    node._limit_switch_sub = None
    node._on_encoder = lambda msg: WheelTeleopNode._on_encoder(node, msg)
    node._on_limit_switch = lambda msg: WheelTeleopNode._on_limit_switch(node, msg)
    node.destroy_subscription = MagicMock()
    node.create_subscription = MagicMock(return_value=MagicMock())
    node.pub_zero_cal = MagicMock()
    node.pub_harmonics_sweep = MagicMock()
    node._send_zero_cal = lambda: WheelTeleopNode._send_zero_cal(node)
    node._send_harmonics_sweep_ctrl = lambda cmd: WheelTeleopNode._send_harmonics_sweep_ctrl(node, cmd)
    node.pub_drive_command = MagicMock()
    node.pub_tune_ekf = MagicMock()
    node.pub_set_wheel_id = MagicMock()
    node.pub_state = MagicMock()
    node._tick = 0
    node.set_parameters = MagicMock()
    node.get_logger = lambda: SimpleNamespace(
        info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)
    node._resubscribe_wheel_topics = lambda wid: WheelTeleopNode._resubscribe_wheel_topics(node, wid)
    node._switch_wheel_id = lambda new_id: WheelTeleopNode._switch_wheel_id(node, new_id)
    return node


class TestToPwmBytes:

    def test_zero_is_zero(self):
        assert _to_pwm_bytes(0.0) == (0, 0)

    def test_positive_sets_direction_bit(self):
        d, m = _to_pwm_bytes(0.5)
        assert d == 1
        assert m == pytest.approx(63, abs=1)

    def test_clamped_to_127(self):
        _, m = _to_pwm_bytes(5.0)
        assert m == 127


class TestJoystickToPwmIsTheEntireControlLaw:
    """NO IK, NO PID, NO target/error - pwm = joy_axis_value * pwm_scale,
    clamped. This IS the whole control law - these tests prove exactly
    that and nothing more."""

    def test_straight_proportional_mapping(self):
        node = _make_fake_node(pwm_scale=1.0)
        msg = SimpleNamespace(axes=[0.4])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == pytest.approx(0.4)

    def test_pwm_scale_multiplies_directly(self):
        node = _make_fake_node(pwm_scale=2.0)
        msg = SimpleNamespace(axes=[0.3])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == pytest.approx(0.6)

    def test_clamped_to_full_scale_regardless_of_pwm_scale(self):
        node = _make_fake_node(pwm_scale=5.0)
        msg = SimpleNamespace(axes=[1.0])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == pytest.approx(1.0)

    def test_deadzone_zeroes_small_input(self):
        node = _make_fake_node(joy_deadzone=0.1)
        msg = SimpleNamespace(axes=[0.05])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == 0.0

    def test_different_joy_axis_index_is_honored(self):
        node = _make_fake_node(joy_axis=2)
        msg = SimpleNamespace(axes=[0.9, 0.9, 0.4])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == pytest.approx(0.4)

    def test_missing_axis_index_defaults_to_zero_and_does_not_crash(self):
        node = _make_fake_node(joy_axis=5)
        msg = SimpleNamespace(axes=[0.4])
        WheelTeleopNode._on_joy(node, msg)
        assert node._commanded_pwm == 0.0


class TestDriveCommandGoesToBridgeIndex:

    def test_commanded_pwm_reaches_fl_bridge_index(self):
        node = _make_fake_node()
        node._commanded_pwm = 0.5
        WheelTeleopNode.loop(node)
        cmd = node.pub_drive_command.publish.call_args[0][0]
        d, m = _to_pwm_bytes(0.5)
        assert cmd.explicit_direction[FL_BRIDGE_INDEX] is bool(d)
        assert cmd.explicit_pwm[FL_BRIDGE_INDEX] == m

    def test_only_fl_bridge_index_is_populated(self):
        node = _make_fake_node()
        node._commanded_pwm = 0.7
        WheelTeleopNode.loop(node)
        cmd = node.pub_drive_command.publish.call_args[0][0]
        for i in range(4):
            if i != FL_BRIDGE_INDEX:
                assert cmd.explicit_direction[i] is False
                assert cmd.explicit_pwm[i] == 0

    def test_after_switching_to_fr_the_fr_index_is_populated(self):
        # NEW (ported from wheel_node_test_kf_F401)
        node = _make_fake_node(wheel_id='FL')
        node._switch_wheel_id('FR')
        node._commanded_pwm = 0.6
        WheelTeleopNode.loop(node)
        cmd = node.pub_drive_command.publish.call_args[0][0]
        fr_index = BRIDGE_WHEEL_ORDER.index('FR')
        d, m = _to_pwm_bytes(0.6)
        assert cmd.explicit_direction[fr_index] is bool(d)
        assert cmd.explicit_pwm[fr_index] == m
        assert cmd.explicit_pwm[FL_BRIDGE_INDEX] == 0


class TestStatePublishingLogsEverything:
    """"all data possible should be logged" - every cached field must
    appear in the published state array, at the documented index."""

    def test_state_array_has_all_fourteen_fields(self):
        node = _make_fake_node()
        WheelTeleopNode.loop(node)
        state = node.pub_state.publish.call_args[0][0].data
        assert len(state) == 14

    def test_commanded_pwm_is_index_0(self):
        node = _make_fake_node()
        node._commanded_pwm = 0.42
        WheelTeleopNode.loop(node)
        state = node.pub_state.publish.call_args[0][0].data
        assert state[0] == pytest.approx(0.42)

    def test_sensor_health_and_limit_switches_are_logged(self):
        node = _make_fake_node()
        node._as_ok = True
        node._bno_ok = False
        node._prev_ls = [1, 0]
        WheelTeleopNode.loop(node)
        state = node.pub_state.publish.call_args[0][0].data
        assert state[7] == 1.0   # as_ok
        assert state[8] == 0.0   # bno_ok
        assert state[9] == 1.0   # ls_left
        assert state[10] == 0.0  # ls_right

    def test_accel_axes_and_fused_rate_are_logged(self):
        # NEW (ported from wheel_node_test_kf_F401)
        node = _make_fake_node()
        node._accel_axis_a_raw = 111.0
        node._accel_axis_b_raw = -222.0
        node._fused_rate_deg_s = 33.0
        WheelTeleopNode.loop(node)
        state = node.pub_state.publish.call_args[0][0].data
        assert state[11] == pytest.approx(111.0)
        assert state[12] == pytest.approx(-222.0)
        assert state[13] == pytest.approx(33.0)


class TestFusedDataDecoding:

    def test_raw_gyro_and_fused_values_are_cached_in_degrees(self):
        node = _make_fake_node()
        msg = SimpleNamespace(
            fused_theta_fl=1024.0,    # 1024/4096*360 = 90deg
            fused_omega_fl=4096.0,    # 4096/4096*360 = 360deg/s
            raw_gyro_fl=2048.0,       # 2048/4096*360 = 180deg/s
            as_ok_fl=True, bno_ok_fl=True,
        )
        WheelTeleopNode._on_fused(node, msg)
        assert node._fused_theta_deg_raw == pytest.approx(90.0)
        assert node._fused_omega_deg_s == pytest.approx(360.0)
        assert node._raw_gyro_deg_s == pytest.approx(180.0)
        assert node._as_ok is True
        assert node._bno_ok is True

    def test_harmonics_disabled_leaves_corrected_equal_to_raw(self):
        node = _make_fake_node()
        node._harmonics_coeffs = None
        msg = SimpleNamespace(fused_theta_fl=500.0, fused_omega_fl=0.0, raw_gyro_fl=0.0,
                               as_ok_fl=True, bno_ok_fl=True)
        WheelTeleopNode._on_fused(node, msg)
        assert node._fused_theta_deg_corrected == pytest.approx(node._fused_theta_deg_raw)

    def test_harmonics_enabled_applies_correction(self):
        node = _make_fake_node()
        node._harmonics_coeffs = {'order': 0, 'a0': 10.0, 'a': [], 'b': []}  # constant +10deg bias
        msg = SimpleNamespace(fused_theta_fl=1024.0, fused_omega_fl=0.0, raw_gyro_fl=0.0,
                               as_ok_fl=True, bno_ok_fl=True)
        WheelTeleopNode._on_fused(node, msg)
        expected = _wrap_deg(90.0 - 10.0) % 360.0
        assert node._fused_theta_deg_corrected == pytest.approx(expected, abs=1e-3)


class TestImuDiagDecoding:
    """NEW (ported from wheel_node_test_kf_F401)."""

    def test_accel_axes_and_fused_rate_are_cached(self):
        node = _make_fake_node()
        msg = SimpleNamespace(accel_axis_a_fl=50, accel_axis_b_fl=-60, fused_rate_fl=2048)
        WheelTeleopNode._on_imu_diag(node, msg)
        assert node._accel_axis_a_raw == pytest.approx(50.0)
        assert node._accel_axis_b_raw == pytest.approx(-60.0)
        assert node._fused_rate_deg_s == pytest.approx(180.0)  # 2048/4096*360


class TestEncoderDecoding:

    def test_raw_mag_and_quad_are_cached(self):
        node = _make_fake_node()
        msg = SimpleNamespace(explicit_mag_fl=2048.0, explicit_quad_fl=12345.0)
        WheelTeleopNode._on_encoder(node, msg)
        assert node._raw_mag_deg == pytest.approx(180.0)
        # 12345 ticks -> degrees via QUAD_COUNTS_PER_REV, same
        # modulo-then-scale conversion as raw_mag_deg above (2026-12-07:
        # this used to be published as a raw, unbounded tick count).
        assert node._raw_quad_deg == pytest.approx(
            (12345.0 % QUAD_COUNTS_PER_REV) * 360.0 / QUAD_COUNTS_PER_REV)

    def test_raw_quad_deg_is_bounded_like_an_angle(self):
        node = _make_fake_node()
        # a few revolutions' worth of raw ticks - the old raw-ticks
        # field would have published this number unchanged (in the
        # thousands); the degrees conversion must bound it to a sane
        # angle range regardless of how many revolutions accumulated.
        msg = SimpleNamespace(explicit_mag_fl=0.0, explicit_quad_fl=5000.0)
        WheelTeleopNode._on_encoder(node, msg)
        assert 0.0 <= node._raw_quad_deg < 360.0


class TestZeroCalTrigger:

    def test_pending_zero_publishes_and_resets_param(self):
        node = _make_fake_node()
        node._pending_zero = True
        WheelTeleopNode.loop(node)
        node.pub_zero_cal.publish.assert_called_once()
        node.set_parameters.assert_called_once()
        assert node._pending_zero is False


class TestHarmonicsSweepTrigger:

    def test_pending_start_publishes_0_and_resets_param(self):
        node = _make_fake_node()
        node._pending_harmonics_cmd = 'start'
        WheelTeleopNode.loop(node)
        node.pub_harmonics_sweep.publish.assert_called_once()
        published_msg = node.pub_harmonics_sweep.publish.call_args[0][0]
        assert published_msg.data == 0
        node.set_parameters.assert_called_once()
        assert node._pending_harmonics_cmd is None

    def test_pending_stop_publishes_1(self):
        node = _make_fake_node()
        node._pending_harmonics_cmd = 'stop'
        WheelTeleopNode.loop(node)
        published_msg = node.pub_harmonics_sweep.publish.call_args[0][0]
        assert published_msg.data == 1


class TestTuneEkfAndSensorTrust:

    def test_setting_a_tune_param_sends_the_right_index_and_value(self):
        node = _make_fake_node()
        param = SimpleNamespace(name='tune_ekf_r_mag', value=0.5)
        WheelTeleopNode._on_set_parameters(node, [param])
        sent = node.pub_tune_ekf.publish.call_args[0][0]
        assert list(sent.data) == [float(TUNE_EKF_INDEX['r_mag']), 0.5]

    def test_zeroing_mag_trust_sends_index_5_value_0(self):
        node = _make_fake_node()
        param = SimpleNamespace(name='tune_ekf_mag_trust', value=0.0)
        WheelTeleopNode._on_set_parameters(node, [param])
        sent = node.pub_tune_ekf.publish.call_args[0][0]
        assert list(sent.data) == [5.0, 0.0]

    def test_nan_default_sends_nothing(self):
        node = _make_fake_node()
        param = SimpleNamespace(name='tune_ekf_q_theta', value=float('nan'))
        WheelTeleopNode._on_set_parameters(node, [param])
        node.pub_tune_ekf.publish.assert_not_called()

    def test_all_ten_indices_are_distinct(self):
        assert sorted(TUNE_EKF_INDEX.values()) == list(range(10))

    def test_gyro_axis_select_sends_index_8(self):
        # NEW (ported from wheel_node_test_kf_F401)
        node = _make_fake_node()
        param = SimpleNamespace(name='tune_ekf_gyro_axis_select', value=1.0)
        WheelTeleopNode._on_set_parameters(node, [param])
        sent = node.pub_tune_ekf.publish.call_args[0][0]
        assert list(sent.data) == [8.0, 1.0]

    def test_gyro_accel_alpha_sends_index_9(self):
        # NEW (ported from wheel_node_test_kf_F401)
        node = _make_fake_node()
        param = SimpleNamespace(name='tune_ekf_gyro_accel_alpha', value=0.5)
        WheelTeleopNode._on_set_parameters(node, [param])
        sent = node.pub_tune_ekf.publish.call_args[0][0]
        assert list(sent.data) == [9.0, 0.5]


class TestWheelIdSwitch:
    """NEW (ported from wheel_node_test_kf_F401)."""

    def test_switching_updates_bridge_index(self):
        node = _make_fake_node(wheel_id='FL')
        node._switch_wheel_id('BR')
        assert node._current_wheel_id == 'BR'
        assert node._bridge_index == BRIDGE_WHEEL_ORDER.index('BR')

    def test_switching_sends_set_wheel_id_with_correct_numeric_id(self):
        node = _make_fake_node(wheel_id='FL')
        node._switch_wheel_id('FR')
        sent = node.pub_set_wheel_id.publish.call_args[0][0]
        assert sent.data == WHEEL_NAME_TO_ID['FR']

    def test_switching_resubscribes_encoder_and_limit_switch_topics(self):
        node = _make_fake_node(wheel_id='FL')
        # simulate the subscriptions __init__ would already have made
        node._encoder_sub = MagicMock()
        node._limit_switch_sub = MagicMock()
        node._switch_wheel_id('BL')
        # one destroy call each for the old encoder + limit-switch subs
        assert node.destroy_subscription.call_count == 2
        # one create call each for the new encoder + limit-switch subs
        assert node.create_subscription.call_count == 2

    def test_param_set_to_unknown_wheel_id_fails_cleanly(self):
        node = _make_fake_node()
        param = SimpleNamespace(name='wheel_id', value='NOPE')
        result = WheelTeleopNode._on_set_parameters(node, [param])
        assert result.successful is False

    def test_param_set_to_same_wheel_id_is_a_no_op(self):
        node = _make_fake_node(wheel_id='FL')
        param = SimpleNamespace(name='wheel_id', value='FL')
        WheelTeleopNode._on_set_parameters(node, [param])
        node.pub_set_wheel_id.publish.assert_not_called()


class TestLimitSwitchLogging:

    def test_press_logs_immediately(self):
        node = _make_fake_node()
        warnings = []
        node.get_logger = lambda: SimpleNamespace(
            info=lambda *a: None, warn=lambda m: warnings.append(m), error=lambda *a: None)
        msg = SimpleNamespace(data=[1, 0])
        WheelTeleopNode._on_limit_switch(node, msg)
        assert any('LEFT PRESSED' in w for w in warnings)
        assert node._prev_ls == [1, 0]

    def test_no_change_does_not_log(self):
        node = _make_fake_node()
        node._prev_ls = [1, 0]
        warnings = []
        node.get_logger = lambda: SimpleNamespace(
            info=lambda *a: None, warn=lambda m: warnings.append(m), error=lambda *a: None)
        msg = SimpleNamespace(data=[1, 0])
        WheelTeleopNode._on_limit_switch(node, msg)
        assert warnings == []
