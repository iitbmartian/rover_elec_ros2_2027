"""
Core math for the "harmonics method" magnetic-encoder bias correction -
a truncated Fourier series fit to bias-vs-angle, instead of the
piecewise-linear LUT `rover_mobility_review/calibration/fit_mag_bias_lut.py`
uses for the production (rpi5-EKF) path.

Why harmonics, here specifically: magnetic rotary encoder (AS5600)
error is well known to be dominated by a small number of LOW
harmonics of the shaft's mechanical rotation - 1st harmonic from magnet/
shaft eccentricity (the magnet's center doesn't sit exactly on the
rotation axis), 2nd harmonic from ellipticity/diametric magnetization
effects, higher harmonics generally much smaller. A truncated Fourier
fit is the natural model for exactly this kind of error, and - unlike a
LUT - is defined and smooth EVERYWHERE on the circle from only a few
fitted coefficients, not quantized to calibration points, no
interpolation artifacts. `fit_mag_bias_lut.py` deliberately avoided this
for the rpi5-EKF path because that mechanism was analyzed assuming the
steering axis only sweeps a small sub-range - not true: the real range
is ~330 degrees (2 limit switches, not a tight sub-range), wide enough
that even a 330/360 deg sweep conditions a LOW-ORDER (K=1 or 2) fit
well; only the K>=3+ wiggle modes would be poorly constrained by the
~30 degree gap near the limit switches, which is why this module
defaults to K=2 and warns if the swept domain looks too narrow for
whatever K is actually requested.

Units: everything in this module is in DEGREES, 0-360 wraparound. This
is a separate, SELF-CONTAINED convention from rover_mobility's own
mag_offsets/mag_bias_lut_paths pipeline (which works in raw_mag's own,
less obviously-scaled units - see mobility_node.py's
format_magnetic_angle()) - deliberately not reused here to avoid
inheriting any ambiguity from that pipeline into this one. This test rig
converts AS5600's raw 12-bit count straight to degrees itself
(raw_deg = raw_count * 360/4096) before anything in this module ever
sees it.
"""
import numpy as np


def wrap_deg(x):
    """Wrap to [-180, 180) - exactly +-180 is the same physical angle
    either way, this picks -180 at that boundary (plain modulo)."""
    return ((x + 180.0) % 360.0) - 180.0


def design_matrix(theta_deg, order):
    """Columns: [1, cos(theta), sin(theta), cos(2*theta), sin(2*theta), ...]."""
    theta_rad = np.deg2rad(np.asarray(theta_deg, dtype=float))
    cols = [np.ones_like(theta_rad)]
    for k in range(1, order + 1):
        cols.append(np.cos(k * theta_rad))
        cols.append(np.sin(k * theta_rad))
    return np.stack(cols, axis=1)


def fit_harmonics(theta_deg, bias_deg, order=2):
    """Least-squares fit of bias_deg = a0 + sum_k a_k*cos(k*theta) + b_k*sin(k*theta).

    Returns a dict {'order': order, 'a0': float, 'a': [...], 'b': [...]}
    - 'a'/'b' have length `order`, a[k-1]/b[k-1] being the k-th harmonic's
    cosine/sine coefficient.
    """
    theta_deg = np.asarray(theta_deg, dtype=float)
    bias_deg = np.asarray(bias_deg, dtype=float)
    if len(theta_deg) < 2 * order + 1:
        raise ValueError(
            f'Need at least {2 * order + 1} points to fit order {order} '
            f'({2 * order + 1} free coefficients), got {len(theta_deg)}.'
        )
    A = design_matrix(theta_deg, order)
    coeffs, _residuals, _rank, _sv = np.linalg.lstsq(A, bias_deg, rcond=None)
    return {
        'order': order,
        'a0': float(coeffs[0]),
        'a': [float(coeffs[1 + 2 * k]) for k in range(order)],
        'b': [float(coeffs[2 + 2 * k]) for k in range(order)],
    }


def predict_bias(theta_deg, coeffs):
    """Evaluates the fitted bias(theta_deg) - scalar or array input."""
    theta_deg = np.asarray(theta_deg, dtype=float)
    theta_rad = np.deg2rad(theta_deg)
    total = np.full_like(theta_rad, coeffs['a0'], dtype=float)
    for k in range(1, coeffs['order'] + 1):
        total += coeffs['a'][k - 1] * np.cos(k * theta_rad)
        total += coeffs['b'][k - 1] * np.sin(k * theta_rad)
    return total


def apply_correction(raw_deg, coeffs):
    """corrected = raw - bias(raw) - same convention as fit_mag_bias_lut.py's
    LUT correction (mobility_node._apply_mag_bias), just evaluated from
    harmonics instead of interpolated from a LUT."""
    return wrap_deg(raw_deg - predict_bias(raw_deg, coeffs))


def domain_coverage_deg(theta_deg):
    """How much of the 360deg circle the calibration points actually
    span, accounting for wraparound (the largest gap between
    consecutive sorted angles, going around the circle, is the part NOT
    covered)."""
    theta = sorted(float(t) % 360.0 for t in theta_deg)
    if len(theta) < 2:
        return 0.0
    gaps = [theta[i + 1] - theta[i] for i in range(len(theta) - 1)]
    gaps.append(360.0 - theta[-1] + theta[0])
    return 360.0 - max(gaps)


def fit_rmse_deg(theta_deg, bias_deg, coeffs):
    predicted = predict_bias(theta_deg, coeffs)
    residual = np.asarray(bias_deg) - predicted
    return float(np.sqrt(np.mean(residual ** 2)))
