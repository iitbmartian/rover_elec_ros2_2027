"""
Offline tests for stationary_variance_calibration.py's pure math
(plain_variance) and its mirrored TUNE_EKF index table - the ROS-
touching parts (StationaryVarianceNode, subscriptions, the actual
/can/tune_ekf publish) need a built environment and real hardware,
same scope boundary as the project's other offline test files.

Needs this sandbox's OWN built ros2_ws on the path (for the
wheel_node_test_kf_f411.wheel_teleop_node import - STATE_FIELDS/
COUNTS_PER_REV) even though these specific tests don't touch ROS or
real hardware at all:
    source ~/kf_test_f411_now_ws/install/setup.bash   # or wherever this
                                                       # sandbox's ros2_ws is built
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test_stationary_variance_calibration.py -v
"""
import pytest

from stationary_variance_calibration import COUNTS_PER_REV, DEG2_TO_COUNT2, TUNE_EKF_INDEX, plain_variance


class TestPlainVariance:

    def test_constant_samples_give_zero_variance(self):
        assert plain_variance([5.0] * 10) == pytest.approx(0.0, abs=1e-9)

    def test_single_sample_gives_zero(self):
        assert plain_variance([3.0]) == 0.0

    def test_empty_gives_zero(self):
        assert plain_variance([]) == 0.0

    def test_known_spread_gives_expected_variance(self):
        # symmetric around 0: -1, 1, -1, 1 -> variance = 1
        assert plain_variance([-1.0, 1.0, -1.0, 1.0]) == pytest.approx(1.0)

    def test_nonzero_mean_still_computed_around_its_own_mean(self):
        # 9, 10, 11 -> mean 10, deviations -1/0/+1 -> variance 2/3
        assert plain_variance([9.0, 10.0, 11.0]) == pytest.approx(2.0 / 3.0)


class TestTuneEkfIndexTable:

    def test_matches_mobility_peripherals_indices(self):
        # see mobility_peripherals.h's TUNE_EKF comment - 2=R_MAG, 3=R_GYRO, 4=R_QUAD
        assert TUNE_EKF_INDEX == {'r_mag': 2, 'r_gyro': 3, 'r_quad': 4}


class TestDeg2ToCount2:

    def test_positive_and_matches_counts_per_rev_ratio(self):
        assert DEG2_TO_COUNT2 > 0.0
        assert DEG2_TO_COUNT2 == pytest.approx((COUNTS_PER_REV / 360.0) ** 2)

    def test_one_revolution_squared_scales_to_counts_per_rev_squared(self):
        # a variance of 360^2 deg^2 (one full revolution, squared) should scale to exactly
        # COUNTS_PER_REV^2 in count^2 units.
        assert 360.0 ** 2 * DEG2_TO_COUNT2 == pytest.approx(COUNTS_PER_REV ** 2)
