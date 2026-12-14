"""
Offline tests for mag_noise_logger.py's pure math (wraparound_mean_std,
signed_bias_deg) - the ROS-touching parts (MagNoiseLoggerNode,
subscriptions) need a built environment and real hardware, not tested
here, same scope boundary as the project's other offline test files.

Needs the REAL can_interfaces sourced just to IMPORT the module (see
its own try/except at the top - same pattern mag_calibration_sweep.py
uses) even though these specific tests don't touch ROS at all:
    source ~/iitbmartian_hasCANstuff/install/setup.bash
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test_mag_noise_logger.py -v
"""
import pytest

from mag_noise_logger import signed_bias_deg, wraparound_mean_std


class TestWraparoundMeanStd:

    def test_simple_case_no_wrap(self):
        mean, var, std, dev = wraparound_mean_std([10.0, 20.0, 30.0])
        assert mean == pytest.approx(20.0, abs=0.01)

    def test_wrap_boundary_averages_correctly(self):
        # 359 and 1 should average to ~0 (or 360), NOT 180 (a plain
        # arithmetic mean would wrongly give 180).
        mean, var, std, dev = wraparound_mean_std([359.0, 1.0])
        wrapped = mean if mean <= 180 else mean - 360
        assert abs(wrapped) < 1.0

    def test_constant_samples_give_zero_variance(self):
        mean, var, std, dev = wraparound_mean_std([45.0] * 20)
        assert mean == pytest.approx(45.0, abs=0.01)
        assert var == pytest.approx(0.0, abs=1e-9)
        assert std == pytest.approx(0.0, abs=1e-9)

    def test_known_spread_gives_expected_variance(self):
        # four points symmetric around 0: -1, 1, -1, 1 -> variance = 1
        samples = [359.0, 1.0, 359.0, 1.0]
        mean, var, std, dev = wraparound_mean_std(samples)
        assert var == pytest.approx(1.0, abs=0.01)

    def test_deviations_sum_near_zero(self):
        samples = [10.0, 20.0, 30.0, 40.0]
        mean, var, std, dev = wraparound_mean_std(samples)
        assert sum(dev) == pytest.approx(0.0, abs=0.01)


class TestSignedBiasDeg:

    def test_simple_positive_bias(self):
        assert signed_bias_deg(45.0, 40.0) == pytest.approx(5.0)

    def test_simple_negative_bias(self):
        assert signed_bias_deg(40.0, 45.0) == pytest.approx(-5.0)

    def test_wraps_the_short_way_around(self):
        # mean=359, reference=0 -> should report -1, not +359
        assert signed_bias_deg(359.0, 0.0) == pytest.approx(-1.0)

    def test_wraps_the_other_direction_too(self):
        # mean=1, reference=359 -> should report +2, not -358
        assert signed_bias_deg(1.0, 359.0) == pytest.approx(2.0)

    def test_zero_bias_when_equal(self):
        assert signed_bias_deg(90.0, 90.0) == pytest.approx(0.0)
