#!/usr/bin/env python3
"""
Fit a truncated Fourier series ("harmonics method") to the magnetic
encoder's bias-vs-angle curve, from a mag_calibration_sweep.py log -
see harmonics_bias.py's module docstring for the full "why harmonics,
why this is safe over a ~330deg range" reasoning.

bias(true_angle) is defined as the wrapped signed difference
(raw_deg - true_angle_deg) at each calibration point - positive bias
means the raw sensor reads high relative to the true angle. The fit
gives bias(theta) for ANY theta on the circle, not just the calibration
points - evaluate it with harmonics_bias.predict_bias(), or correct a
reading with harmonics_bias.apply_correction().

Also checks for hysteresis (same idea as fit_mag_bias_lut.py): if the
forward and backward sweeps disagree by more than
--hysteresis-warn-threshold, that is direction-dependent error a
position-only model (LUT OR harmonics) cannot fix.
"""
import argparse
import json
import sys

import numpy as np
import yaml

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from harmonics_bias import (  # noqa: E402
    domain_coverage_deg, fit_harmonics, fit_rmse_deg, wrap_deg,
)


def load_points(path):
    points = {'fwd': [], 'bwd': []}
    with open(path) as f:
        for lineno, line in enumerate(f, start=1):
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            direction = rec.get('direction')
            if direction not in points:
                sys.exit(
                    f"{path}:{lineno}: unknown direction {direction!r} (expected 'fwd'/'bwd')")
            true_angle = rec['true_angle_deg']
            raw_deg = rec['raw_deg_mean']
            bias = wrap_deg(raw_deg - true_angle)
            # theta: the angle the fit is a function OF. Using the RAW
            # reading (not the true angle) - matches how it will be
            # evaluated later (you only ever have a raw reading at
            # runtime, never the true angle) - same convention
            # fit_mag_bias_lut.py uses (its LUT is indexed by raw_mag).
            points[direction].append((raw_deg, bias, true_angle))
    return points


def check_hysteresis(points, warn_threshold):
    if not points['fwd'] or not points['bwd']:
        print('Only one sweep direction present - skipping hysteresis check.')
        return
    fwd = sorted(points['fwd'])
    bwd = sorted(points['bwd'])
    fwd_xs = [p[0] for p in fwd]
    fwd_ys = [p[1] for p in fwd]
    bwd_xs = [p[0] for p in bwd]
    bwd_ys = [p[1] for p in bwd]
    lo = max(min(fwd_xs), min(bwd_xs))
    hi = min(max(fwd_xs), max(bwd_xs))
    if lo >= hi:
        print('Forward/backward sweeps do not overlap in raw-angle range - cannot compare.')
        return
    probe = np.linspace(lo, hi, 20)
    fwd_interp = np.interp(probe, fwd_xs, fwd_ys)
    bwd_interp = np.interp(probe, bwd_xs, bwd_ys)
    diff = np.abs(fwd_interp - bwd_interp)
    print(f'Max |forward-backward bias difference| over the overlap: {diff.max():.3f} deg '
          f'(mean {diff.mean():.3f} deg)')
    if diff.max() > warn_threshold:
        print(
            f'WARNING: exceeds --hysteresis-warn-threshold ({warn_threshold}) - direction-'
            'dependent (hysteresis/backlash) error. A position-only harmonics fit (or LUT) '
            'will not correct this well - see CALIBRATION.md before trusting the fit.'
        )


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('sweep_log', help='JSON-Lines file written by mag_calibration_sweep.py')
    parser.add_argument('-o', '--out', required=True, help='Output harmonics YAML file path')
    parser.add_argument('--order', type=int, default=2,
                         help='Number of harmonics to fit (default 2 - eccentricity + '
                              'ellipticity; see harmonics_bias.py for why).')
    parser.add_argument('--hysteresis-warn-threshold', type=float, default=2.0,
                         help='Degrees of fwd/bwd disagreement that triggers a warning.')
    parser.add_argument('--min-coverage-deg', type=float, default=300.0,
                         help='Warn if the swept domain covers less than this many degrees - '
                              'a fit over too narrow a range risks extrapolation error in the '
                              'uncovered gap (default 300, i.e. allowing for the ~30deg gap near '
                              'the limit switches on the real ~330deg range).')
    args = parser.parse_args()

    points = load_points(args.sweep_log)
    all_points = points['fwd'] + points['bwd']
    if len(all_points) < 2 * args.order + 1:
        sys.exit(f'Need at least {2 * args.order + 1} points for order {args.order}, '
                  f'got {len(all_points)}.')

    check_hysteresis(points, args.hysteresis_warn_threshold)

    raw_degs = [p[0] for p in all_points]
    biases = [p[1] for p in all_points]
    coverage = domain_coverage_deg(raw_degs)
    print(f'Swept domain coverage: {coverage:.1f} deg (of 360)')
    if coverage < args.min_coverage_deg:
        print(
            f'WARNING: coverage ({coverage:.1f} deg) is below --min-coverage-deg '
            f'({args.min_coverage_deg}) - the fit for order={args.order} may extrapolate '
            'poorly in the uncovered gap. Consider more sweep points near the limit '
            'switches, or a lower --order.'
        )

    coeffs = fit_harmonics(raw_degs, biases, order=args.order)
    rmse = fit_rmse_deg(raw_degs, biases, coeffs)
    coeffs['fit_rmse_deg'] = rmse
    coeffs['domain_coverage_deg'] = coverage
    coeffs['n_points'] = len(all_points)

    with open(args.out, 'w') as f:
        yaml.safe_dump(coeffs, f)

    print(f"\nFit order {args.order}: a0={coeffs['a0']:.3f} a={coeffs['a']} b={coeffs['b']}")
    print(f'Fit RMSE over calibration points: {rmse:.3f} deg')
    print(f'Wrote harmonics coefficients to {args.out}')
    print('Apply with harmonics_bias.apply_correction(raw_deg, coeffs), or point '
          "wheel_teleop_node.py's 'mag_bias_harmonics_path' param at this file.")


if __name__ == '__main__':
    main()
