"""
Offline tests for harmonics_bias.py - synthetic recovery (the real
claim: "given noisy samples of a known bias curve over ~330deg, the fit
recovers that curve well") plus the smaller pure-function checks.

Run: PYTHONPATH=. python3 -m pytest test_harmonics_bias.py -v
(no ROS/colcon needed - this module has no rclpy dependency.)
"""
import numpy as np
import pytest

from harmonics_bias import (
    apply_correction, design_matrix, domain_coverage_deg, fit_harmonics,
    fit_rmse_deg, predict_bias, wrap_deg,
)


class TestWrapDeg:

    def test_identity_in_range(self):
        assert wrap_deg(10.0) == pytest.approx(10.0)

    def test_wraps_above_180(self):
        assert wrap_deg(190.0) == pytest.approx(-170.0)

    def test_wraps_below_minus_180(self):
        assert wrap_deg(-190.0) == pytest.approx(170.0)

    def test_boundary_at_180(self):
        assert wrap_deg(180.0) == pytest.approx(-180.0)  # same physical angle, see wrap_deg's docstring


class TestDesignMatrix:

    def test_shape(self):
        theta = np.linspace(-165, 165, 20)
        A = design_matrix(theta, order=2)
        assert A.shape == (20, 5)  # 1 (DC) + 2*order

    def test_dc_column_is_ones(self):
        A = design_matrix([0, 90, 180], order=1)
        assert np.allclose(A[:, 0], 1.0)


def _synthetic_bias(theta_deg, a0, a, b):
    theta_rad = np.deg2rad(theta_deg)
    total = np.full_like(theta_rad, a0, dtype=float)
    for k, (ak, bk) in enumerate(zip(a, b), start=1):
        total += ak * np.cos(k * theta_rad) + bk * np.sin(k * theta_rad)
    return total


class TestFitRecoversKnownHarmonics:
    """The real claim this whole module exists for: a sweep covering
    ~330deg (the real steering range, 2 limit switches - not a full
    360deg revolution) is still enough to recover a low-order (K=2)
    harmonic bias curve accurately."""

    def test_recovers_order_2_coefficients_from_330deg_sweep_with_noise(self):
        rng = np.random.default_rng(42)
        true_a0, true_a, true_b = 1.5, [3.0, 0.8], [-2.0, 0.5]
        # Points spread across the REAL ~330deg range (2 limit switches,
        # not a full revolution) - the exact scenario this method needs
        # to work for, per the module docstring.
        theta = np.linspace(-165, 165, 40)
        clean_bias = _synthetic_bias(theta, true_a0, true_a, true_b)
        noisy_bias = clean_bias + rng.normal(scale=0.1, size=theta.shape)

        coeffs = fit_harmonics(theta, noisy_bias, order=2)

        assert coeffs['a0'] == pytest.approx(true_a0, abs=0.1)
        assert coeffs['a'] == pytest.approx(true_a, abs=0.1)
        assert coeffs['b'] == pytest.approx(true_b, abs=0.1)

    def test_fit_rmse_is_small_for_well_conditioned_fit(self):
        rng = np.random.default_rng(7)
        theta = np.linspace(-165, 165, 40)
        clean_bias = _synthetic_bias(theta, 1.0, [2.0], [1.0])
        noisy_bias = clean_bias + rng.normal(scale=0.05, size=theta.shape)
        coeffs = fit_harmonics(theta, noisy_bias, order=1)
        rmse = fit_rmse_deg(theta, noisy_bias, coeffs)
        assert rmse < 0.2  # should track the noise floor, not the signal itself

    def test_predict_bias_matches_synthetic_curve_away_from_calibration_points(self):
        # Fit on a coarse grid, evaluate at NEW points in between - checks
        # genuine interpolation/generalization, not just curve-fitting
        # memorization at the exact sampled points.
        theta_fit = np.linspace(-165, 165, 15)
        true_bias = _synthetic_bias(theta_fit, 0.5, [2.5], [-1.0])
        coeffs = fit_harmonics(theta_fit, true_bias, order=1)

        theta_probe = np.array([-100.0, -17.3, 42.0, 130.0])
        expected = _synthetic_bias(theta_probe, 0.5, [2.5], [-1.0])
        predicted = predict_bias(theta_probe, coeffs)
        assert predicted == pytest.approx(expected, abs=1e-6)


class TestApplyCorrection:

    def test_correction_removes_known_bias(self):
        coeffs = {'order': 1, 'a0': 5.0, 'a': [0.0], 'b': [0.0]}  # pure constant 5deg bias
        raw = 50.0
        corrected = apply_correction(raw, coeffs)
        assert corrected == pytest.approx(45.0)

    def test_wraps_correctly_near_boundary(self):
        coeffs = {'order': 1, 'a0': 10.0, 'a': [0.0], 'b': [0.0]}
        corrected = apply_correction(175.0, coeffs)
        assert corrected == pytest.approx(165.0)


class TestDomainCoverage:

    def test_full_circle_coverage(self):
        theta = list(range(0, 360, 10))
        assert domain_coverage_deg(theta) == pytest.approx(350.0, abs=1.0)

    def test_narrow_sweep_reports_small_coverage(self):
        theta = [0, 10, 20, 30]
        assert domain_coverage_deg(theta) == pytest.approx(30.0, abs=1.0)

    def test_real_330_degree_range_reports_correctly(self):
        theta = [((x + 180) % 360) for x in range(-165, 166, 5)]  # the real steering range
        coverage = domain_coverage_deg(theta)
        assert coverage == pytest.approx(330.0, abs=5.0)


class TestFitRaisesOnTooFewPoints:

    def test_raises_when_underdetermined(self):
        with pytest.raises(ValueError):
            fit_harmonics([0.0, 10.0], [1.0, 2.0], order=2)  # needs >= 5 points for order 2
