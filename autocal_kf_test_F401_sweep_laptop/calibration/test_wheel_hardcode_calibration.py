"""
Offline tests for wheel_hardcode_calibration.py's pure math -
deg_to_raw_counts, unwrap_trajectory_to_counts, estimate_process_noise
(the quad-as-ground-truth Q estimator), and a basic sanity check on
format_report()'s output. The ROS-touching parts
(WheelHardcodeCalibrationNode, the actual /wheel_kf_state
subscription, the two-phase main()) need a built environment and real
hardware, same scope boundary as the project's other offline test
files.

Needs this sandbox's OWN built ros2_ws on the path (for
stationary_variance_calibration.py's own wheel_teleop_node import -
STATE_FIELDS/COUNTS_PER_REV) even though these specific tests don't
touch ROS or real hardware at all:
    source ~/autocal_kf_test_f411_final_ws/install/setup.bash
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test_wheel_hardcode_calibration.py -v
"""
import pytest

from wheel_hardcode_calibration import (
    COUNTS_PER_REV, WHEEL_NAMES, deg_to_raw_counts, estimate_process_noise, format_report,
    unwrap_trajectory_to_counts,
)


class TestDegToRawCounts:

    def test_zero_degrees_is_zero_counts(self):
        assert deg_to_raw_counts(0.0) == 0

    def test_quarter_turn_is_a_quarter_of_counts_per_rev(self):
        assert deg_to_raw_counts(90.0) == round(COUNTS_PER_REV / 4)

    def test_half_turn_is_half_of_counts_per_rev(self):
        assert deg_to_raw_counts(180.0) == round(COUNTS_PER_REV / 2)

    def test_result_is_always_in_the_valid_raw_range(self):
        for deg in (0.0, 45.0, 123.456, 270.0, 359.0, 359.99, 360.0, 720.5):
            raw = deg_to_raw_counts(deg)
            assert 0 <= raw < int(COUNTS_PER_REV)

    def test_wraps_cleanly_at_the_360_degree_boundary(self):
        # 359.99deg and 360.0deg are the same physical position (one full
        # revolution later) - both must land on raw count 0, not 4096.
        assert deg_to_raw_counts(359.99) == 0
        assert deg_to_raw_counts(360.0) == 0

    def test_known_value_matches_hand_computed_conversion(self):
        # 123.456deg * 4096/360 = 1404.99968... -> rounds to 1405
        assert deg_to_raw_counts(123.456) == 1405


class TestUnwrapTrajectoryToCounts:

    def test_empty_input_gives_empty_output(self):
        assert unwrap_trajectory_to_counts([], 4096.0) == []

    def test_no_wrap_just_converts_degrees_to_counts(self):
        out = unwrap_trajectory_to_counts([0.0, 10.0, 20.0], 4096.0)
        assert out == [pytest.approx(d * 4096.0 / 360.0) for d in (0.0, 10.0, 20.0)]

    def test_forward_crossing_360_unwraps_to_a_continuously_increasing_path(self):
        # 350 -> 355 (+5) -> 2 (really +7, continuing past 360) -> 7 (+5)
        out = unwrap_trajectory_to_counts([350.0, 355.0, 2.0, 7.0], 4096.0)
        degs_equivalent = [v * 360.0 / 4096.0 for v in out]
        assert degs_equivalent == [pytest.approx(d) for d in (350.0, 355.0, 362.0, 367.0)]
        # strictly increasing - no spurious jump back down at the wrap
        assert all(b > a for a, b in zip(out, out[1:]))

    def test_backward_crossing_0_unwraps_to_a_continuously_decreasing_path(self):
        # 5 -> 2 (-3) -> 357 (really -5, continuing below 0) -> 352 (-5)
        out = unwrap_trajectory_to_counts([5.0, 2.0, 357.0, 352.0], 4096.0)
        degs_equivalent = [v * 360.0 / 4096.0 for v in out]
        assert degs_equivalent == [pytest.approx(d) for d in (5.0, 2.0, -3.0, -8.0)]
        assert all(b < a for a, b in zip(out, out[1:]))


class TestEstimateProcessNoise:
    """Process noise = model-prediction-error variance given independent
    ground truth (quad) - see wheel_hardcode_calibration.py's own
    docstring for the full method. Mirrors ekf_predict()'s exact model
    (theta_pred = theta + omega*dt, omega_pred = omega*(1-dt/T_MOTOR))."""

    def test_perfectly_static_trajectory_gives_zero_process_noise(self):
        # no motion at all - both the model's prediction and the "ground
        # truth" trivially agree (omega_true=0 everywhere), so there is
        # nothing for process noise to explain.
        timestamps = [0.0, 0.01, 0.02, 0.03, 0.04, 0.05]
        theta_counts = [5.0] * len(timestamps)
        q_theta, q_omega, n_pairs, mean_dt = estimate_process_noise(theta_counts, timestamps)
        assert q_theta == pytest.approx(0.0, abs=1e-9)
        assert q_omega == pytest.approx(0.0, abs=1e-9)
        assert n_pairs == 3
        assert mean_dt == pytest.approx(0.01)

    def test_too_few_samples_returns_zeros_not_a_crash(self):
        assert estimate_process_noise([1.0, 2.0], [0.0, 0.01]) == (0.0, 0.0, 0, 0.0)
        assert estimate_process_noise([], []) == (0.0, 0.0, 0, 0.0)

    def test_hand_computed_known_trajectory_matches_exactly(self):
        # Hand-derived (see track.md for the full worked arithmetic):
        # dt between consecutive samples is 0.1s, clamped to
        # EKF_PREDICT_DT_MAX_S=0.05s by the same stall guard ekf_predict()
        # itself applies - a=1-0.05/0.15=2/3.
        #   omega_true[1] = (22-0)/0.2   = 110.0
        #   omega_true[2] = (30-10)/0.2  = 100.0
        #   omega_true[3] = (42-22)/0.2  = 100.0
        #   i=1: theta_pred=10+110*0.05=15.5 -> residual=22-15.5=6.5
        #        omega_pred=110*2/3=73.333... -> residual=100-73.333...=26.666...
        #   i=2: theta_pred=22+100*0.05=27   -> residual=30-27=3.0
        #        omega_pred=100*2/3=66.666... -> residual=100-66.666...=33.333...
        #   q_theta = variance([6.5, 3.0])          = 3.0625
        #   q_omega = variance([26.666..., 33.333...]) = 11.1111...
        timestamps = [0.0, 0.1, 0.2, 0.3, 0.4]
        theta_counts = [0.0, 10.0, 22.0, 30.0, 42.0]
        q_theta, q_omega, n_pairs, mean_dt = estimate_process_noise(theta_counts, timestamps)
        assert q_theta == pytest.approx(3.0625)
        assert q_omega == pytest.approx(11.111111, rel=1e-5)
        assert n_pairs == 2
        assert mean_dt == pytest.approx(0.05)  # both dts were clamped from 0.1 to 0.05

    def test_results_are_never_negative(self):
        timestamps = [0.0, 0.05, 0.1, 0.17, 0.2, 0.3]
        theta_counts = [0.0, 3.0, 9.0, 11.0, 25.0, 20.0]
        q_theta, q_omega, n_pairs, mean_dt = estimate_process_noise(theta_counts, timestamps)
        assert q_theta >= 0.0
        assert q_omega >= 0.0


class TestFormatReport:

    def _sample_report(self, wheel):
        return format_report(
            wheel, 10.0, 1000, 123.456, 0.082, 1405,
            45.0, 0.1, 0.05, 18452.1, 3904.55, 39021.88,
            q_theta=312.5, q_omega=890.25, q_n_pairs=42, q_mean_dt=0.01,
            motion_duration_actual=15.0,
        )

    def test_report_contains_all_wheel_names_as_a_choice_but_only_the_chosen_one_in_the_header(self):
        report = self._sample_report('FL')
        assert 'wheel FL' in report
        for other in WHEEL_NAMES:
            if other != 'FL':
                assert f'wheel {other}' not in report

    def test_report_includes_the_raw_zero_counts_and_measured_r_values(self):
        report = self._sample_report('FR')
        assert 'ENCODER_ZERO_RAW_COUNTS = 1405' in report
        assert 'EKF_R_MAG  = 18452.10' in report
        assert 'EKF_R_GYRO = 3904.55' in report
        assert 'EKF_R_QUAD = 39021.88' in report

    def test_report_includes_the_measured_q_values(self):
        report = self._sample_report('BL')
        assert 'EKF_Q_THETA = 312.50' in report
        assert 'EKF_Q_OMEGA = 890.25' in report

    def test_report_includes_the_exact_paste_ready_defines(self):
        report = self._sample_report('BR')
        assert '#define EKF_Q_THETA_DEFAULT (312.50f)' in report
        assert '#define EKF_Q_OMEGA_DEFAULT (890.25f)' in report
        assert '#define EKF_R_MAG_DEFAULT   (18452.10f)' in report
        assert 'ekf_mag_zero_offset = 1405;' in report
