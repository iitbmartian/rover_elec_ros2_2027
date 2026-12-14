"""
Offline replay of the STM32 filter (autocal_kf_test_F401_final's, unchanged):
state [theta, omega], motor-lag predict every millisecond, then magnetic encoder
(angle), gyro (rate) and quadrature (angle) updates. Units are AS5600 counts.

The quadrature update runs on every main-loop pass on the STM32, so RAW_DATA
carries the number of passes and the replay applies the same number of updates.
"""
import numpy as np

COUNTS_PER_REV = 4096.0
COUNTS_PER_DEG = COUNTS_PER_REV / 360.0
QUAD_TICKS_PER_REV = 16128
T_MOTOR = 0.15
P_INIT = 0.01
RAD2 = (COUNTS_PER_REV / 6.283185307) ** 2
SAMPLE_S = 0.01          # one I2C round
GAP_S = 0.5              # a longer hole = recording paused: restart the angle

PARAM_NAMES = ('q_theta', 'q_omega', 'r_mag', 'r_gyro', 'r_quad')   # TUNE_EKF index 0..4
SWEPT = ('r_mag', 'r_gyro', 'r_quad')
# what autocal_kf_test_F401_final runs with - the set to beat
FINAL_VALUES = {'q_theta': 0.001 * RAD2, 'q_omega': 0.01 * RAD2, 'r_mag': 0.05 * RAD2,
                'r_gyro': 0.01 * RAD2, 'r_quad': 0.1 * RAD2}
NEW_Q = {'q_theta': 0.1, 'q_omega': 50.0}
QUAD_R_RATIO = 20.0
FLOORS = {'r_mag': 1.0 / 12.0, 'r_gyro': 1.0}

FLAG_MAG_OK, FLAG_GYRO_OK, FLAG_QUAD_STALLED = 0x01, 0x02, 0x04
FLAG_MD, FLAG_ML, FLAG_MH = 0x08, 0x10, 0x20


def wrap(x):
    return np.mod(x, COUNTS_PER_REV)


def wrap_diff(a, b):
    return np.mod(np.asarray(a) - np.asarray(b) + COUNTS_PER_REV / 2.0, COUNTS_PER_REV) - COUNTS_PER_REV / 2.0


def unwrap(angles):
    angles = np.asarray(angles, dtype=float)
    return angles[0] + np.concatenate(([0.0], np.cumsum(wrap_diff(angles[1:], angles[:-1]))))


def magnet_warning(flags):
    """What the AS5600 says about its magnet, or None. A warning only."""
    f = np.asarray(flags).astype(int)
    problems = []
    for bad, text in ((f & FLAG_MD == 0, '"magnet detected" is OFF'), (f & FLAG_ML != 0, 'magnet too weak'),
                      (f & FLAG_MH != 0, 'magnet too strong')):
        share = float(np.mean(bad))
        if share > 0.02:
            problems.append(f'{text} in {100 * share:.0f}% of samples')
    if not problems:
        return None
    return ('WARNING: the AS5600 reports ' + ', '.join(problems)
            + '. Its readings are still used; check the magnet gap and centring.')


def recording(rows):
    """rows: [pc_time, raw_mag, raw_quad, gyro, flags, seq, loops, live_theta] -> dict.
    Time comes from the sequence number (10 ms per frame), so CAN loss and jitter
    do not distort it; long pauses come from the PC clock."""
    a = np.asarray(rows, dtype=float)
    pc, seq = a[:, 0], a[:, 5].astype(int)
    frames = np.mod(np.diff(seq), 256)
    pause = np.diff(pc)
    # a real pause (recording stopped): the frame counter jumps. A network stall
    # delivers late but consecutive frames, and must not count as time passing.
    frames = np.where((pause > 1.0) & (frames != 1), np.round(pause / SAMPLE_S), np.maximum(frames, 1))
    return {'pc_time': pc, 't': np.concatenate(([0.0], np.cumsum(frames))) * SAMPLE_S,
            'raw_mag': a[:, 1], 'raw_quad': a[:, 2].astype(int), 'u': a[:, 3],
            'flags': a[:, 4].astype(int), 'seq': seq, 'loops': a[:, 6],
            'live': a[:, 7] if a.shape[1] > 7 else np.full(len(a), np.nan)}


def quad_unwrapped(raw_quad):
    """TIM3 ticks (period 16128) as a continuous count."""
    q = np.asarray(raw_quad, dtype=float)
    half = QUAD_TICKS_PER_REV / 2.0
    step = np.mod(np.diff(q) + half, QUAD_TICKS_PER_REV) - half
    return q[0] + np.concatenate(([0.0], np.cumsum(step)))


def measurements(rec, coeffs=None):
    """Adds z_mag (raw frame, harmonics-corrected if coeffs given) and z_quad
    (quad angle anchored to the first magnetic reading). The zero offset is the
    same for both and the reference, so it cancels out of every error."""
    mag = np.asarray(rec['raw_mag'], dtype=float)
    if coeffs is not None:
        angle = mag * 2.0 * np.pi / COUNTS_PER_REV
        mag = wrap(mag - (coeffs[0] + coeffs[1] * np.cos(angle) + coeffs[2] * np.sin(angle)
                          + coeffs[3] * np.cos(2 * angle) + coeffs[4] * np.sin(2 * angle)))
    ticks = quad_unwrapped(rec['raw_quad'])
    quad = wrap(mag[0] + (ticks - ticks[0]) * COUNTS_PER_REV / QUAD_TICKS_PER_REV)
    return dict(rec, z_mag=mag, z_quad=quad)


def replay(rec, param_sets):
    """The filter over `rec` for all `param_sets` together.
    Returns {'theta': (samples, sets), 'omega': (samples, sets)}."""
    par = {k: np.array([p[k] for p in param_sets], dtype=float) for k in PARAM_NAMES}
    n_set, n = len(param_sets), len(rec['t'])
    t, z_mag, z_quad, u = (rec[k] for k in ('t', 'z_mag', 'z_quad', 'u'))
    flags, loops = rec['flags'], rec['loops']
    theta = np.full(n_set, float(z_mag[0]))
    omega = np.zeros(n_set)
    p11, p12, p22 = np.full(n_set, P_INIT), np.zeros(n_set), np.full(n_set, P_INIT)
    out_theta, out_omega = np.empty((n, n_set)), np.empty((n, n_set))
    out_theta[0], out_omega[0] = theta, omega
    for i in range(1, n):
        span = t[i] - t[i - 1]
        if span > GAP_S:
            theta, omega = np.full(n_set, float(z_mag[i])), np.zeros(n_set)
            p11, p12, p22 = np.full(n_set, P_INIT), np.zeros(n_set), np.full(n_set, P_INIT)
            out_theta[i], out_omega[i] = theta, omega
            continue
        ms = max(1, int(round(span * 1000.0)))
        passes = max(1.0, float(loops[i]) * span / SAMPLE_S)
        steps = int(min(ms, max(1.0, round(passes))))        # ekf_predict() only acts once per ms
        dt = span / steps
        a = 1.0 - dt / T_MOTOR
        r_quad = par['r_quad'] * steps / passes              # k identical updates == one with R/k
        use_quad = not flags[i] & FLAG_QUAD_STALLED
        span_quad = float(wrap_diff(z_quad[i], z_quad[i - 1]))
        for k in range(1, steps + 1):
            theta = wrap(theta + omega * dt)
            omega = omega * a
            p11, p12, p22 = (p11 + 2.0 * dt * p12 + dt * dt * p22 + par['q_theta'],
                             a * (p12 + dt * p22), a * a * p22 + par['q_omega'])
            if use_quad:
                y = wrap_diff(z_quad[i - 1] + span_quad * k / steps, theta)
                s = p11 + r_quad
                k1, k2 = p11 / s, p12 / s
                theta = wrap(theta + k1 * y)
                omega = omega + k2 * y
                p11, p12, p22 = p11 - k1 * p11, p12 - k1 * p12, p22 - k2 * p12
        if flags[i] & FLAG_MAG_OK:
            y = wrap_diff(z_mag[i], theta)
            s = p11 + par['r_mag']
            k1, k2 = p11 / s, p12 / s
            theta = wrap(theta + k1 * y)
            omega = omega + k2 * y
            p11, p12, p22 = p11 - k1 * p11, p12 - k1 * p12, p22 - k2 * p12
        if flags[i] & FLAG_GYRO_OK:
            y = u[i] - omega
            s = p22 + par['r_gyro']
            k1, k2 = p12 / s, p22 / s
            theta = wrap(theta + k1 * y)
            omega = omega + k2 * y
            p11, p12, p22 = p11 - k1 * p12, p12 - k2 * p12, p22 - k2 * p22
        out_theta[i], out_omega[i] = theta, omega
    return {'theta': out_theta, 'omega': out_omega}


def reference_angle(rec, half_width=0.3):
    """The stand-in for a protractor: the magnetic encoder with its noise removed
    by a cubic fit over +-half_width s (uses future samples; no live filter can)."""
    t = rec['t']
    x = unwrap(rec['z_mag'])
    valid = (rec['flags'] & FLAG_MAG_OK).astype(float)
    lo = np.searchsorted(t, t - half_width)
    hi = np.searchsorted(t, t + half_width, side='right')
    out = x.copy()
    for i in range(len(x)):
        a, b = lo[i], hi[i]
        d = (t[a:b] - t[i]) / half_width
        w = np.maximum(1.0 - np.abs(d) ** 3, 0.0) ** 3 * valid[a:b]
        if np.count_nonzero(w) >= 6:
            basis = np.vander(d, 4, increasing=True) * np.sqrt(w)[:, None]
            out[i] = np.linalg.lstsq(basis, x[a:b] * np.sqrt(w), rcond=None)[0][0]
    return wrap(out)


def rmse_deg(theta, ref, mask):
    err = wrap_diff(theta, ref[:, None])[mask] / COUNTS_PER_DEG
    return np.sqrt(np.mean(err ** 2, axis=0))


def motion_check(rec):
    """How far each sensor says the wheel moved, and how quad and gyro agree with
    the magnetic encoder (slope, ideal 1.0). Movement is judged by the MAGNETIC
    encoder. A slope is None when it cannot be worked out."""
    t = rec['t']
    mag = unwrap(rec['raw_mag'])
    quad = quad_unwrapped(rec['raw_quad']) * COUNTS_PER_REV / QUAD_TICKS_PER_REV
    # gyro offset against the magnetic encoder's own rate, so it does not matter
    # whether the wheel was already turning when the recording started
    offset = np.median(rec['u'][1:] - np.diff(mag) / np.diff(t))
    gyro = np.concatenate(([0.0], np.cumsum((rec['u'][1:] - offset) * np.diff(t))))
    j = np.searchsorted(t, t + 0.25)
    i = np.arange(len(t))[j < len(t)]
    j = j[j < len(t)]
    dm = mag[j] - mag[i]
    moving = np.abs(dm) > 2.0 * COUNTS_PER_DEG
    result = {f'{n}_range_deg': float(np.ptp(x) / COUNTS_PER_DEG)
              for n, x in (('mag', mag), ('quad', quad), ('gyro', gyro))}
    result['moving_windows'] = int(moving.sum())
    for name, x in (('quad', quad), ('gyro', gyro)):
        d = x[j] - x[i]
        result[f'{name}_slope'] = (float(np.dot(dm[moving], d[moving]) / np.dot(dm[moving], dm[moving]))
                                   if moving.sum() >= 20 else None)
    return result


def sensor_problems(check):
    """Warnings about quad and gyro (they do not stop the calibration)."""
    out = []
    for name, lo, hi in (('quad', 0.85, 1.15), ('gyro', 0.6, 1.4)):
        slope = check[f'{name}_slope']
        if slope is not None and not lo <= slope <= hi:
            what = ('does not move with the wheel (cable / power?)' if abs(slope) < 0.2 else
                    'counts the OPPOSITE way' if slope < 0 else f'scale is {slope:.2f}, expected 1.0')
            out.append(f'{name}: {what}')
    return out


def stream_stats(rec):
    """Where data went missing: on CAN (sequence gaps) or at the sensor (no I2C answer)."""
    frames = np.mod(np.diff(rec['seq']), 256)
    return {'samples': len(rec['t']),
            'lost_on_can': int(np.sum(np.maximum(frames - 1, 0))),
            'as5600_no_answer': int(np.sum(rec['flags'] & FLAG_MAG_OK == 0)),
            'longest_gap_s': float(np.max(np.diff(rec['pc_time']))) if len(rec['t']) > 1 else 0.0,
            'loop_passes_per_sample': float(np.median(rec['loops']))}


def measure_static(rec, mask, pins=None):
    """Sensor variances from the hold-still stretch; r_quad = 20 x r_mag."""
    good = mask & (rec['flags'] & FLAG_MAG_OK > 0)
    measured = {'r_mag': max(FLOORS['r_mag'], float(np.var(unwrap(rec['z_mag'][good])))),
                'r_gyro': max(FLOORS['r_gyro'], float(np.var(rec['u'][mask])))}
    measured['r_quad'] = QUAD_R_RATIO * measured['r_mag']
    measured.update(pins or {})
    return dict(NEW_Q, **measured)


def sweep_values(name, measured, points=13):
    """Log-spaced values spanning the measured one and final's own."""
    lo = min(measured[name], FINAL_VALUES[name]) / 10.0
    hi = max(measured[name], FINAL_VALUES[name]) * (1000.0 if name == 'r_quad' else 10.0)
    values = np.geomspace(max(lo, 0.01), hi, points)
    return sorted(set(float(f'{v:.6g}') for v in np.append(values, [measured[name], FINAL_VALUES[name]])))


def search(rec, ref, mask, starts, swept=SWEPT, log=print):
    """Coordinate search on r_mag / r_gyro / r_quad (q values stay as they are)."""
    best = dict(starts[int(np.argmin(rmse_deg(replay(rec, starts)['theta'], ref, mask)))])
    value = float(rmse_deg(replay(rec, [best])['theta'], ref, mask)[0])
    for factor in (30.0, 5.0, 2.0, 1.3):
        for _ in range(3):
            trials = [dict(best, **{n: best[n] * f}) for n in swept for f in (factor, 1.0 / factor)]
            if not trials:
                return best, value
            scores = rmse_deg(replay(rec, trials)['theta'], ref, mask)
            k = int(np.argmin(scores))
            if scores[k] > 0.998 * value:
                break
            best, value = trials[k], float(scores[k])
            log(f'  search: RMSE {value:.3f} deg')
    return best, value
