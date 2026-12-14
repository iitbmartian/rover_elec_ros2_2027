"""Figures (matplotlib, files only)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from wheel_node_test_kf_f411 import kf_replay as kf  # noqa: E402

DEG = kf.COUNTS_PER_DEG


def describe(params):
    return '  '.join(f'{k}={params[k]:.4g}' for k in kf.PARAM_NAMES)


def signals_figure(path, title, x, rows, xlabel='time (s)', hist=False):
    """rows: [(ylabel, [(label, values), ...])], one panel each."""
    cols = 2 if hist else 1
    fig, ax = plt.subplots(len(rows), cols, squeeze=False, figsize=(13, 2.6 * len(rows) + 1),
                           gridspec_kw={'width_ratios': [4, 1]} if hist else None)
    for i, (ylabel, lines) in enumerate(rows):
        for label, values in lines:
            ax[i][0].plot(x, values, lw=0.9, label=label)
            if hist:
                ax[i][1].hist(values, bins=40, orientation='horizontal', alpha=0.7)
        ax[i][0].set_ylabel(ylabel)
        ax[i][0].grid(True, alpha=0.3)
        if any(label for label, _ in lines):
            ax[i][0].legend(fontsize=8, loc='upper right')
    ax[-1][0].set_xlabel(xlabel)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def near(ref, x):
    """x as continuous degrees around the reference, so wraps don't show as jumps."""
    return (kf.unwrap(ref) + kf.wrap_diff(x, ref)) / DEG


def sensors_figure(path, rec, title, live=None):
    """Every signal of a recording; live = (t, angle_counts) from FUSED_DATA."""
    t = rec['t']
    rows = [('magnetic raw (deg)', [('AS5600', rec['raw_mag'] / DEG)]),
            ('quad (deg)', [('TIM3, unwrapped', kf.quad_unwrapped(rec['raw_quad']) * 360.0 / kf.QUAD_TICKS_PER_REV)]),
            ('gyro (deg/s)', [('rate used by the filter', rec['u'] / DEG)]),
            ('flags', [('AS5600 answered', rec['flags'] & 1), ('quad stalled', (rec['flags'] >> 2) & 1),
                       ('magnet detected', (rec['flags'] >> 3) & 1)]),
            ('lost CAN frames', [('before this sample', np.concatenate(
                ([0], np.maximum(np.mod(np.diff(rec['seq']), 256) - 1, 0))))]),
            ('loop passes', [('per sample', rec['loops'])])]
    signals_figure(path, title, t, rows)


def run_figure(path, title, rec, ref, theta, omega, holdout_start):
    """One variance set: fused angle with every sensor, then the errors and rates."""
    t = rec['t']
    gyro = rec['z_mag'][0] + np.concatenate(([0.0], np.cumsum(rec['u'][1:] * np.diff(t))))
    ref_deg = kf.unwrap(ref) / DEG
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(13, 10), gridspec_kw={'height_ratios': [3, 2, 2]})
    ax[0].plot(t, near(ref, rec['z_mag']), color='tab:orange', lw=0.8, label='magnetic encoder')
    ax[0].plot(t, near(ref, rec['z_quad']), color='tab:purple', lw=0.8, label='quadrature')
    ax[0].plot(t, near(ref, gyro), color='tab:red', lw=0.8, alpha=0.4, label='gyro integrated')
    ax[0].plot(t, ref_deg, color='black', lw=1.3, label='reference')
    ax[0].plot(t, near(ref, theta), color='tab:blue', lw=1.0, label='FUSED')
    ax[0].set_ylim(ref_deg.min() - 20.0, ref_deg.max() + 20.0)
    ax[0].set_ylabel('angle (deg)')
    ax[1].plot(t, near(ref, rec['z_mag']) - ref_deg, color='tab:orange', lw=0.6, alpha=0.6, label='magnetic - ref')
    ax[1].plot(t, near(ref, rec['z_quad']) - ref_deg, color='tab:purple', lw=0.6, alpha=0.6, label='quad - ref')
    ax[1].plot(t, near(ref, theta) - ref_deg, color='tab:blue', lw=1.0, label='FUSED - ref')
    ax[1].set_ylabel('error (deg)')
    ax[2].plot(t, rec['u'] / DEG, color='tab:red', lw=0.8, label='gyro')
    ax[2].plot(t, omega / DEG, color='tab:blue', lw=0.8, label='fused rate')
    ax[2].set_ylabel('rate (deg/s)')
    ax[2].set_xlabel('time (s)')
    for a in ax:
        a.grid(True, alpha=0.3)
        a.legend(loc='upper right', fontsize=8, ncol=3)
        a.axvline(t[holdout_start], color='gray', ls='--', lw=0.8)
    ax[0].set_title(title + '  (dashed: held-out part starts)', fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def sweep_figure(path, name, values, scores, holdout, measured):
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.loglog(values, scores, 'o-', label='tuning part')
    ax.loglog(values, holdout, 's--', label='held-out part')
    ax.axvline(measured[name], color='green', label='measured')
    ax.axvline(kf.FINAL_VALUES[name], color='gray', ls=':', label="final's value")
    ax.set_xlabel(f'{name} (others at their measured values)')
    ax.set_ylabel('fused angle RMSE (deg)')
    ax.grid(True, which='both', alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def harmonics_figure(path, raw_deg, residual_deg, fit_deg):
    order = np.argsort(raw_deg)
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(12, 7))
    ax[0].plot(raw_deg, residual_deg, '.', ms=2, label='magnetic - quad (before)')
    ax[0].plot(raw_deg[order], fit_deg[order], color='black', label='5-term fit')
    ax[1].plot(raw_deg, residual_deg - fit_deg, '.', ms=2, color='tab:green', label='after the fit')
    ax[1].set_xlabel('magnetic encoder raw angle (deg)')
    for a in ax:
        a.set_ylabel('error (deg)')
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)
