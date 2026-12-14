"""
autocalibrate - one command for one wheel (the zero-only command is zero_calibrate):

    ros2 run wheel_node_test_kf_f411 autocalibrate --wheel FL

  0. zero          this wheel's hardcoded reading (wheels.py) is sent to the STM32
  1. motion check  you turn the wheel; all three sensors are compared
  2. harmonics     one slow pass end to end (needs a working quad; skippable)
  3. hold still    sensor variances measured
  4. drive         recorded for the sweep
  5. sweep         many variances replayed through the same filter; the most
                   accurate fused angle wins and is sent to the STM32
  6. verify        drive again; the STM32's own fused angle is scored

Everything is written as text and plots to
~/wheel_calibration_logs/<wheel>/<time>_autocalibrate/.
"""
import argparse
import datetime
import os
import sys

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Int32

from wheel_node_test_kf_f411 import calib_log, kf_plots, wheels
from wheel_node_test_kf_f411 import kf_replay as kf
from wheel_node_test_kf_f411.calib_link import CalibLink

CAL_HARMONICS = 4, 5, 6    # sweeping, done, failed
DEG = kf.COUNTS_PER_DEG


def build_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--wheel', choices=sorted(wheels.MAG_ZERO_RAW))
    p.add_argument('--log-dir', default=None)
    p.add_argument('--static-duration', type=float, default=20.0)
    p.add_argument('--motion-duration', type=float, default=60.0)
    p.add_argument('--verify-duration', type=float, default=15.0, help='0 = skip the live check')
    p.add_argument('--skip-harmonics', action='store_true')
    p.add_argument('--points', type=int, default=13, help='values tried per variance')
    p.add_argument('--no-apply', action='store_true', help='report only, send no variances')
    p.add_argument('--replay', metavar='NPZ', help='redo the sweep on a saved recording.npz (no hardware)')
    for name in kf.SWEPT:
        p.add_argument('--' + name.replace('_', '-'), type=float, help=f'fix {name} (not swept)')
    return p


def capture(link, seconds, what):
    """Record for `seconds`; returns the recording (or None if almost nothing came)."""
    link.drain()
    link.raw_rows.clear()
    link.fused_rows.clear()
    link.recording = True
    remaining = seconds
    while remaining > 0:
        latest = link.latest_raw
        live = f'mag {latest[0] * 360 / 4096:6.1f} deg  quad {int(latest[1]):5d} ticks' if latest else 'no data'
        print(f'\r  {what}: {remaining:4.0f}s left   {live}   ', end='', flush=True)
        link.spin_for(min(1.0, remaining))
        remaining -= 1.0
    link.recording = False
    print()
    if len(link.raw_rows) < 0.3 * seconds / kf.SAMPLE_S:
        print(f'  Only {len(link.raw_rows)} samples arrived in {seconds:.0f} s (expected about '
              f'{seconds / kf.SAMPLE_S:.0f}). Check the bridge and CAN.')
        return None
    rec = kf.recording(link.raw_rows)
    s = kf.stream_stats(rec)
    print(f"  {s['samples']} samples; lost on CAN/Wi-Fi {s['lost_on_can']}, AS5600 gave no I2C answer "
          f"{s['as5600_no_answer']}, longest gap {s['longest_gap_s']:.2f} s")
    return rec


def save_recording(out_dir, name, rec, wall_offset, title):
    """Text (every sample) and plot of one recording."""
    wall = [datetime.datetime.fromtimestamp(x + wall_offset).strftime('%H:%M:%S.%f')[:-3] for x in rec['pc_time']]
    stats = kf.stream_stats(rec)
    calib_log.write_table(
        os.path.join(out_dir, name + '.txt'), [title, ', '.join(f'{k}={v:g}' for k, v in stats.items())],
        ['wall_time', 't_s', 'seq', 'magnetic_raw_counts', 'magnetic_deg', 'quad_raw_ticks', 'gyro_deg_s',
         'as5600_answered', 'quad_stalled', 'magnet_detected', 'loop_passes'],
        [wall, rec['t'], rec['seq'], rec['raw_mag'], rec['raw_mag'] / DEG, rec['raw_quad'], rec['u'] / DEG,
         rec['flags'] & 1, (rec['flags'] >> 2) & 1, (rec['flags'] >> 3) & 1, rec['loops']])
    kf_plots.sensors_figure(os.path.join(out_dir, name + '.png'), rec, title)


def motion_step(link, out_dir):
    attempt = 0
    while True:
        attempt += 1
        link.wait_enter('\n[1/6] Motion check. Press Enter, then turn the wheel BOTH ways (30 deg or more) for 10 s... ')
        rec = capture(link, 10.0, 'turn both ways')
        if rec is not None:
            check = kf.motion_check(rec)
            save_recording(out_dir, f'01_motion_check_try{attempt}', rec, link.wall_offset, 'motion check')
            print('  moved, according to: magnetic {mag_range_deg:.1f} deg, quad {quad_range_deg:.1f} deg, '
                  'gyro {gyro_range_deg:.1f} deg'.format(**check))
            if check['mag_range_deg'] >= 30.0:
                problems = kf.sensor_problems(check)
                for problem in problems:
                    print(f'  WARNING - {problem}')
                return problems
            print('  The magnetic encoder moved less than 30 deg.')
        answer = link.wait_enter('  Enter = retry, c = continue anyway, q = quit: ').lower()
        if answer == 'q':
            sys.exit('Stopped: no variances were changed.')
        if answer == 'c':
            return ['motion check skipped']


def harmonics_step(link, out_dir):
    """The STM32 fits its own correction; the same fit is made here for the replay."""
    link.wait_enter('\n[2/6] Harmonics. Put the wheel at ONE END of its range, stop, press Enter... ')
    link.pub_sweep.publish(Int32(data=0))
    if not link.wait_for(lambda: link.status and int(link.status[0]) == CAL_HARMONICS[0], 4.0):
        print('  The STM32 did not start the harmonics sweep; going on without it.')
        return None, 'did not start'
    link.drain()
    link.raw_rows.clear()
    link.recording = True
    link.wait_enter("  Drive ONE continuous pass to the OTHER END (don't reverse), then press Enter... ")
    link.recording = False
    link.pub_sweep.publish(Int32(data=1))
    done = link.wait_for(lambda: int(link.status[0]) in CAL_HARMONICS[1:], 5.0)
    if not done or int(link.status[0]) != CAL_HARMONICS[1] or len(link.raw_rows) < 100:
        print('  Harmonics fit FAILED (cover more of the range, one direction); going on without it.')
        return None, 'failed'
    rec = kf.recording(link.raw_rows)
    ticks = kf.quad_unwrapped(rec['raw_quad'])
    truth = kf.wrap(rec['raw_mag'][0] + (ticks - ticks[0]) * 4096.0 / kf.QUAD_TICKS_PER_REV)
    residual = kf.wrap_diff(rec['raw_mag'], truth)
    angle = rec['raw_mag'] * 2.0 * np.pi / 4096.0
    basis = np.stack([np.ones_like(angle), np.cos(angle), np.sin(angle), np.cos(2 * angle), np.sin(2 * angle)], axis=1)
    coeffs = np.linalg.lstsq(basis, residual, rcond=None)[0]
    save_recording(out_dir, '02_harmonics_samples', rec, link.wall_offset, 'harmonics sweep')
    kf_plots.harmonics_figure(os.path.join(out_dir, '02_harmonics_fit.png'), rec['raw_mag'] / DEG,
                              residual / DEG, basis @ coeffs / DEG)
    text = (f'fit saved on the STM32: covered {link.status[2] / DEG:.0f} deg, residual '
            f'{link.status[3] / DEG:.2f} deg rms')
    print('  ' + text)
    return coeffs, text


def analyse(rec, n_static, coeffs, out_dir, opts, log=print):
    """Measure, sweep every variance (a plot each), search, choose. Returns (set, report)."""
    pins = {n: getattr(opts, n) for n in kf.SWEPT if getattr(opts, n) is not None}
    rec = kf.measurements(rec, coeffs)
    static = np.zeros(len(rec['t']), dtype=bool)
    static[min(100, n_static // 5):n_static] = True
    measured = kf.measure_static(rec, static, pins)
    log('  measured with the wheel still: ' + kf_plots.describe(measured))
    log('  computing the reference...')
    ref = kf.reference_angle(rec)
    moving = np.flatnonzero((np.arange(len(rec['t'])) >= n_static) & (rec['t'] > rec['t'][n_static] + 1.0))
    holdout_start = int(moving[int(0.7 * len(moving))])
    tune, hold = np.zeros(len(rec['t']), dtype=bool), np.zeros(len(rec['t']), dtype=bool)
    tune[moving[moving < holdout_start]] = True
    hold[moving[moving >= holdout_start]] = True

    for name in kf.SWEPT:
        if name in pins:
            continue
        values = kf.sweep_values(name, measured, opts.points)
        sets = [dict(measured, **{name: v}) for v in values]
        log(f'  sweeping {name}: {len(values)} values, one plot each...')
        trace = kf.replay(rec, sets)
        scores, held = kf.rmse_deg(trace['theta'], ref, tune), kf.rmse_deg(trace['theta'], ref, hold)
        folder = os.path.join(out_dir, 'plots', f'sweep_{name}')
        os.makedirs(folder, exist_ok=True)
        for col, value in enumerate(values):
            kf_plots.run_figure(
                os.path.join(folder, f'{col:02d}_{name}_{value:.4g}.png'),
                f'{name}={value:.4g}: RMSE {scores[col]:.3f} / held-out {held[col]:.3f} deg',
                rec, ref, trace['theta'][:, col], trace['omega'][:, col], holdout_start)
        kf_plots.sweep_figure(os.path.join(out_dir, 'plots', f'sweep_{name}.png'), name, values, scores, held,
                              measured)
        calib_log.write_table(os.path.join(out_dir, f'sweep_{name}.txt'), ['fused angle RMSE in degrees'],
                              [name, 'rmse_tuning', 'rmse_held_out'], [values, scores, held])

    final = dict(kf.FINAL_VALUES, **pins)
    swept = tuple(n for n in kf.SWEPT if n not in pins)
    log('  searching combinations...')
    best_new_q, _ = kf.search(rec, ref, tune, [measured], swept, log=log)
    best_final_q, _ = kf.search(rec, ref, tune, [final], swept, log=log)
    names = ["final's values", 'measured', 'search (q 0.1, 50)', "search (final's q)"]
    sets = [final, measured, best_new_q, best_final_q]
    trace = kf.replay(rec, sets)
    scores, held = kf.rmse_deg(trace['theta'], ref, tune), kf.rmse_deg(trace['theta'], ref, hold)
    # lowest tuning error among the sets that are also no worse than final's on the held-out part
    allowed = [k for k in range(len(sets)) if held[k] <= held[0]]
    chosen = min(allowed, key=lambda k: scores[k])
    for col, name in enumerate(names):
        slug = name.replace(' ', '_').replace("'", '').replace('(', '').replace(')', '').replace(',', '')
        kf_plots.run_figure(os.path.join(out_dir, 'plots', f'{col}_{slug}.png'),
                            f'{name}: RMSE {scores[col]:.3f} / held-out {held[col]:.3f} deg',
                            rec, ref, trace['theta'][:, col], trace['omega'][:, col], holdout_start)
    calib_log.write_table(
        os.path.join(out_dir, 'sensor_and_fused_angles.txt'),
        ['angles in degrees, magnetic-encoder frame'],
        ['t_s', 'magnetic', 'quad', 'gyro_deg_s', 'reference'] + [f'fused_{k}' for k in range(len(sets))],
        [rec['t'], rec['z_mag'] / DEG, rec['z_quad'] / DEG, rec['u'] / DEG, ref / DEG]
        + [trace['theta'][:, k] / DEG for k in range(len(sets))])
    lines = ['Fused angle RMSE in degrees (tuning part / held-out part):']
    lines += [f'  fused_{k} {n:22s} {scores[k]:7.3f} / {held[k]:7.3f}' + ('   <== CHOSEN' if k == chosen else '')
              + f'\n      {kf_plots.describe(sets[k])}' for k, n in enumerate(names)]
    return sets[chosen], '\n'.join(lines)


def verify_step(link, out_dir, wheel, coeffs, seconds):
    """The STM32's live fused angle against the magnetic-encoder reference."""
    link.wait_enter(f'\n[6/6] Verify. Press Enter, then drive the wheel for {seconds:.0f} s... ')
    rec = capture(link, seconds, 'verifying')
    if rec is None or np.isfinite(rec['live']).sum() < 100:
        return 'Verify: not enough data.'
    rec = kf.measurements(rec, coeffs)
    ref = kf.reference_angle(rec)
    live = np.where(np.isfinite(rec['live']), rec['live'], ref)  # paired by the bridge, in order
    live = kf.unwrap(kf.wrap(live))
    # the fused frame and the raw frame leave the board on separate timers, so
    # line them up in time (within 30 ms) as well as removing the constant offset
    best = None
    for lag in np.arange(-0.03, 0.0301, 0.002):
        offset = kf.wrap_diff(np.interp(rec['t'] + lag, rec['t'], live), ref)
        offset = kf.wrap_diff(offset, np.angle(np.mean(np.exp(1j * offset * 2 * np.pi / 4096))) * 4096 / (2 * np.pi))
        score = float(np.sqrt(np.mean((offset / DEG) ** 2)))
        if best is None or score < best[0]:
            best = score, lag, offset / DEG
    rmse, lag, err = best
    live = np.interp(rec['t'] + lag, rec['t'], live)
    calib_log.write_table(os.path.join(out_dir, '06_verify.txt'), [f'live STM32 fused angle, RMSE {rmse:.3f} deg, frame timing offset {1000 * lag:.0f} ms removed'],
                          ['t_s', 'reference_deg', 'magnetic_deg', 'live_fused_deg', 'error_deg'],
                          [rec['t'], ref / DEG, rec['z_mag'] / DEG, live / DEG, err])
    kf_plots.signals_figure(
        os.path.join(out_dir, '06_verify.png'), f'wheel {wheel}: live fused angle, RMSE {rmse:.3f} deg', rec['t'],
        [('angle (deg)', [('reference', kf.unwrap(ref) / DEG), ('magnetic', kf_plots.near(ref, rec['z_mag'])),
                          ('STM32 fused (offset removed)', kf.unwrap(ref) / DEG + err)]),
         ('error (deg)', [('fused - reference', err)])])
    return (f'Verify (live on the STM32, constant offset and {1000 * lag:.0f} ms frame timing removed): '
            f'RMSE {rmse:.3f} deg')


def save_npz(out_dir, rec, n_static, coeffs, wheel):
    np.savez(os.path.join(out_dir, 'recording.npz'), n_static=n_static, wheel=wheel,
             coeffs=np.zeros(0) if coeffs is None else coeffs,
             **{k: rec[k] for k in ('pc_time', 't', 'raw_mag', 'raw_quad', 'u', 'flags', 'seq', 'loops')})


def finish(out_dir, report):
    with open(os.path.join(out_dir, 'report.txt'), 'a') as f:
        f.write(report + '\n')
    print('\n' + report)


def run_live(link, opts, transcript):
    error = link.connect(opts.wheel)
    if error:
        sys.exit(error)
    ok, text = link.send_zero(opts.wheel)
    print(text)
    if not ok:
        sys.exit('Stopped.')
    out_dir = calib_log.run_dir(opts.wheel, 'autocalibrate', opts.log_dir)
    transcript.folder = out_dir
    problems = motion_step(link, out_dir)
    coeffs, harmonics = None, 'skipped'
    if not opts.skip_harmonics and not any(p.startswith('quad') for p in problems):
        coeffs, harmonics = harmonics_step(link, out_dir)

    while True:
        link.wait_enter(f'\n[3/6] Hold the wheel STILL. Press Enter ({opts.static_duration:.0f} s)... ')
        still = capture(link, opts.static_duration, 'hold still')
        if still is not None and np.ptp(kf.unwrap(still['raw_mag'])) / DEG < 2.0:
            break
        if still is not None:
            print('  The wheel moved. Again.')
    save_recording(out_dir, '03_still', still, link.wall_offset, 'wheel held still')
    still_rows = list(link.raw_rows)
    while True:
        link.wait_enter(f'\n[4/6] Press Enter, then drive the wheel around for {opts.motion_duration:.0f} s: '
                        'slow, fast, reversals... ')
        motion = capture(link, opts.motion_duration, 'drive')
        if motion is not None and np.ptp(kf.unwrap(motion['raw_mag'])) / DEG >= 30.0:
            break
        print('  Not enough movement or data. Again.')
    save_recording(out_dir, '04_drive', motion, link.wall_offset, 'drive')
    rec = kf.recording(still_rows + link.raw_rows)
    n_static = len(still_rows)
    save_npz(out_dir, rec, n_static, coeffs, opts.wheel)

    print('\n[5/6] Sweep (about a minute or two)...')
    chosen, report = analyse(rec, n_static, coeffs, out_dir, opts)
    header = [f'# wheel {opts.wheel}, {calib_log.now_text()}', text, f'Harmonics: {harmonics}',
              'Sensor warnings: ' + ('; '.join(problems) or 'none'),
              kf.magnet_warning(rec['flags']) or 'Magnet: ok',
              'Data: ' + ', '.join(f'{k}={v:g}' for k, v in kf.stream_stats(motion).items())]
    finish(out_dir, '\n'.join(header) + '\n' + report)

    if opts.no_apply:
        finish(out_dir, '--no-apply: the variances on the STM32 were not changed.')
        return 0
    failed = [n for i, n in enumerate(kf.PARAM_NAMES) if not link.tune_verified(i, chosen[n])]
    finish(out_dir, f'NOT confirmed by the STM32: {failed}' if failed else
           'Sent and confirmed: ' + kf_plots.describe(chosen) + ' (saved to flash after ~3 s)')
    calib_log.history(opts.wheel, 'autocalibrate: ' + kf_plots.describe(chosen), opts.log_dir)
    if opts.verify_duration > 0 and not failed:
        link.spin_for(3.5)
        finish(out_dir, verify_step(link, out_dir, opts.wheel, coeffs, opts.verify_duration))
    print(f'\nEverything is in {out_dir}')
    return 1 if failed else 0


def main(args=None):
    argv = sys.argv if args is None else args
    opts = build_parser().parse_args(remove_ros_args(args=argv)[1:])
    if opts.replay:
        with np.load(opts.replay) as data:
            rec = {k: data[k] for k in data.files}
        out_dir = calib_log.run_dir(str(rec['wheel']), 'replay', opts.log_dir)
        with calib_log.Transcript() as transcript:
            transcript.folder = out_dir
            coeffs = rec['coeffs'] if len(rec['coeffs']) else None
            _, report = analyse(rec, int(rec['n_static']), coeffs, out_dir, opts)
            finish(out_dir, report)
        return
    if not opts.wheel:
        sys.exit('--wheel FL|FR|BR|BL is required')
    rclpy.init(args=argv)
    link = CalibLink('autocalibrate')
    try:
        with calib_log.Transcript() as transcript:
            code = run_live(link, opts, transcript)
    finally:
        link.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
