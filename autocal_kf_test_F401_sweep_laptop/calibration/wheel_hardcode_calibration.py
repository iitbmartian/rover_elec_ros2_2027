#!/usr/bin/env python3
"""
wheel_hardcode_calibration.py - NEW (2026-12-10/autocal_kf_test_F411_final):
ONE terminal command that captures everything needed to HARDCODE a
wheel's calibration directly into the STM32 firmware SOURCE (not
flash) - so a board can ship with correct zero/variance defaults with
NO runtime ZERO_CAL/TUNE_EKF ever needing to be sent again, not even
once. The workflow this supports (per the user's own words): run this
tool once per physical wheel -> get a clearly-labeled text file ->
open mobility_peripherals.c/.h, paste the numbers in BY HAND -> build
-> flash THAT wheel's board. This tool only ever WRITES a report - it
never sends ZERO_CAL/TUNE_EKF and never touches the live EKF.

Runs in TWO PHASES, back to back, one combined report at the end:

  PHASE 1 (stationary) - same "hold still and log" discipline as
  stationary_variance_calibration.py/mag_noise_logger.py, whose own
  validated math this reuses (DEG2_TO_COUNT2/plain_variance/IDX_* are
  imported from stationary_variance_calibration.py, wraparound_mean_std
  from mag_noise_logger.py - not re-derived, so there's exactly one
  place each piece of math lives):
    1. The magnetic encoder's zero reference - the raw AS5600 reading
       (0-4095) at the physical position the operator has positioned
       the wheel at BEFORE running this (same meaning as
       ekf_zero_calibrate()'s own "capture the CURRENT raw reading" -
       this tool just reports the number instead of sending it over
       CAN).
    2. The 3 measurement-noise (R) variances (mag/gyro/quad).

  PHASE 2 (motion) - NEW: the operator JOYSTICKS the wheel through
  VARIED motion (accelerate/decelerate/reverse a few times - NOT one
  constant-speed sweep, which would look "perfectly predictable" and
  underestimate process noise). Estimates the 2 process-noise (Q)
  values - theta/omega - treating the QUADRATURE ENCODER as ground
  truth (the user's own framing: "assuming quadrature encoder is the
  protractor", same idea the on-chip harmonics sweep already uses
  quad as ground truth for mag, in cal_poll()'s CAL_HARMONICS_SWEEPING
  state). Mag/gyro are NOT used in this phase at all.

  Method: ekf_predict() (mobility_peripherals.c) advances its model as
  theta_pred = theta + omega*dt, omega_pred = omega*(1 - dt/EKF_T_MOTOR),
  adding q_theta/q_omega once per call (flat, NOT scaled by dt). This
  tool mirrors that exact model, but feeds it the quad-derived GROUND
  TRUTH trajectory instead of the filter's own estimate: at each
  consecutive sample pair, it predicts the next true theta/omega from
  the model and compares against what quad actually reported, then
  reports the VARIANCE of that prediction error as q_theta/q_omega -
  the standard "process noise = model-prediction-error variance, given
  independent ground truth" technique (the motion-based analogue of
  how R is measured from stationary residual noise).

  KNOWN CAVEATS (read before trusting these two numbers blindly):
    - Quad is assumed noise-free ("the protractor") for this
      estimate - any of quad's OWN small measurement noise leaks into
      the reported Q as if it were process noise. Quad is much less
      noisy than mag, but not perfectly noiseless.
    - ekf_predict() runs on the STM32 every main-loop iteration
      (unthrottled - likely far faster than the ~100Hz this tool can
      observe via /wheel_kf_state), adding q_theta/q_omega ONCE PER
      CALL regardless of dt. This tool can only estimate the
      prediction-error variance AT THE SAMPLE RATE IT OBSERVES
      (reported in the output) - it has no way to know the STM32's
      actual loop rate from the PC side. If the real loop is much
      faster, the TRUE per-call q_theta/q_omega the firmware needs is
      smaller than what's reported here (the same noise variance gets
      "spread" over more, more-frequent increments). If the filter
      feels too twitchy/overconfident in mag+quad after hardcoding
      these values, try scaling q_theta/q_omega DOWN (e.g. by half)
      rather than re-running this tool differently.

IMPORTANT - the --wheel argument here ONLY names the output file. It
does NOT make this tool talk to a different physical board. /wheel_kf_state
always reflects whichever board wheel_teleop_node.py's OWN `wheel_id`
parameter currently targets - before running this for wheel X, make
sure wheel_teleop_node is ALREADY targeting wheel X (`ros2 param set
/wheel_teleop_node wheel_id X`, or the `wheel_id` launch arg).
Calibrating under the wrong wheel_id silently produces a file labeled
for the wrong board.

Usage:
    source /opt/ros/humble/setup.bash
    source ~/autocal_kf_test_f411_final_ws/install/setup.bash
    ros2 run wheel_node_test_kf_f411 wheel_teleop_node &   # must already be
                                                            # running, wheel_id
                                                            # already set to
                                                            # the wheel below
    # physically position THIS wheel at its "front"/zero mark, then:
    python3 wheel_hardcode_calibration.py --wheel FL
    # (the tool will pause and prompt you to start Phase 2's motion when ready)
    # or different window lengths for either phase:
    python3 wheel_hardcode_calibration.py --wheel FR --duration 15 --motion-duration 20
"""
import argparse
import datetime
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

try:
    from stationary_variance_calibration import (
        COUNTS_PER_REV, DEG2_TO_COUNT2, IDX_RAW_GYRO, IDX_RAW_MAG, IDX_RAW_QUAD,
        plain_variance,
    )
except ImportError:
    sys.exit(
        'Could not import stationary_variance_calibration (same-directory import) - it in turn '
        'needs this sandbox\'s own ros2_ws built/sourced (colcon build && source install/setup.bash) '
        'for wheel_node_test_kf_f411.wheel_teleop_node\'s STATE_FIELDS/COUNTS_PER_REV.'
    )

from mag_noise_logger import wraparound_mean_std  # same-directory import, see fit_mag_bias_harmonics.py

WHEEL_NAMES = ('FL', 'FR', 'BL', 'BR')

# Mirrors mobility_peripherals.h's EKF_RAD_TO_COUNT2/EKF_T_MOTOR/EKF_PREDICT_DT_MAX_S EXACTLY
# (restated here, not imported - C #defines can't be imported into Python, same convention
# this project uses throughout, e.g. CalState name tables mirrored in 3 ROS files).
# 6.283185307 (not math.pi*2) matches mobility_peripherals.h's own literal exactly.
EKF_RAD_TO_COUNT2 = (COUNTS_PER_REV / 6.283185307) ** 2
EKF_T_MOTOR = 0.15
EKF_PREDICT_DT_MAX_S = 0.05


class WheelHardcodeCalibrationNode(Node):

    def __init__(self):
        super().__init__('wheel_hardcode_calibration')
        self.mag_samples_deg = []
        self.quad_samples_deg = []
        self.gyro_samples_deg_s = []
        self.timestamps = []
        self.create_subscription(Float32MultiArray, '/wheel_kf_state', self._on_state, 50)

    def _on_state(self, msg):
        d = msg.data
        self.mag_samples_deg.append(d[IDX_RAW_MAG])
        self.quad_samples_deg.append(d[IDX_RAW_QUAD])
        self.gyro_samples_deg_s.append(d[IDX_RAW_GYRO])
        self.timestamps.append(time.time())

    def reset_samples(self):
        """Starts a fresh phase - same node/subscription, just drops
        the previous phase's samples so it doesn't bleed into the next
        phase's statistics."""
        self.mag_samples_deg.clear()
        self.quad_samples_deg.clear()
        self.gyro_samples_deg_s.clear()
        self.timestamps.clear()


def deg_to_raw_counts(deg):
    """Inverse of wheel_teleop_node.py's own raw_mag_deg decode
    (`(raw_count % COUNTS_PER_REV) * 360/COUNTS_PER_REV`) - rounds to
    the nearest integer raw AS5600 count (0-4095), since that's what
    the firmware's own ekf_mag_zero_offset (a uint32_t) actually
    stores."""
    return round(deg * COUNTS_PER_REV / 360.0) % int(COUNTS_PER_REV)


def unwrap_trajectory_to_counts(samples_deg, counts_per_rev):
    """Cumulative unwrap of a wrapped [0,360) degree sequence into a
    CONTINUOUS raw-AS5600-count-equivalent trajectory (no modulo,
    multi-revolution values allowed) - same idea as cal_poll()'s own
    cal_theta_unwrap_total (mobility_peripherals.c), just kept as a
    full per-sample path instead of a single running total, since
    estimate_process_noise() needs the whole continuous path to take
    finite differences along, not just its net displacement. Returns
    [] for an empty/single-sample input (nothing to unwrap)."""
    if len(samples_deg) < 1:
        return []
    out = [samples_deg[0] * counts_per_rev / 360.0]
    for i in range(1, len(samples_deg)):
        delta_deg = ((samples_deg[i] - samples_deg[i - 1] + 180.0) % 360.0) - 180.0
        out.append(out[-1] + delta_deg * counts_per_rev / 360.0)
    return out


def estimate_process_noise(theta_counts, timestamps, t_motor_s=EKF_T_MOTOR,
                            predict_dt_max_s=EKF_PREDICT_DT_MAX_S):
    """Process noise = model-prediction-error variance, given ground
    truth (theta_counts/timestamps - the quadrature-encoder-derived
    trajectory, continuous/unwrapped, NOT mag) - see this module's own
    docstring for the full method and its caveats. Mirrors
    ekf_predict()'s exact model (same t_motor_s/predict_dt_max_s).

    Returns (q_theta, q_omega, n_pairs_used, mean_dt) - n_pairs_used is
    the number of consecutive-sample comparisons that went into the two
    variances (needs at least 3, since a centered velocity estimate
    needs a sample on each side); mean_dt is the average time between
    consecutive samples actually used, reported so the reader knows
    the rate this estimate is only valid AT (see the sample-rate
    caveat in this module's own docstring)."""
    n = len(theta_counts)
    if n < 3:
        return 0.0, 0.0, 0, 0.0

    # Centered velocity estimate at each interior sample - less biased than a
    # one-sided finite difference.
    omega_true = [None] * n
    for i in range(1, n - 1):
        span = timestamps[i + 1] - timestamps[i - 1]
        if span > 0.0:
            omega_true[i] = (theta_counts[i + 1] - theta_counts[i - 1]) / span

    theta_residuals = []
    omega_residuals = []
    dts_used = []
    for i in range(1, n - 2):
        if omega_true[i] is None or omega_true[i + 1] is None:
            continue
        dt = timestamps[i + 1] - timestamps[i]
        if dt <= 0.0:
            continue
        dt = min(dt, predict_dt_max_s)  # same stall guard ekf_predict() itself applies
        a = 1.0 - dt / t_motor_s
        theta_pred = theta_counts[i] + omega_true[i] * dt
        omega_pred = omega_true[i] * a
        theta_residuals.append(theta_counts[i + 1] - theta_pred)
        omega_residuals.append(omega_true[i + 1] - omega_pred)
        dts_used.append(dt)

    n_pairs = len(theta_residuals)
    if n_pairs < 1:
        return 0.0, 0.0, 0, 0.0

    q_theta = plain_variance(theta_residuals)
    q_omega = plain_variance(omega_residuals)
    mean_dt = sum(dts_used) / len(dts_used)
    return q_theta, q_omega, n_pairs, mean_dt


def format_report(wheel, duration_actual, n, mag_mean_deg, mag_std_deg, mag_zero_raw,
                   quad_mean_deg, quad_std_deg, gyro_std_deg_s, r_mag, r_gyro, r_quad,
                   q_theta, q_omega, q_n_pairs, q_mean_dt, motion_duration_actual):
    rate_hz = n / duration_actual if duration_actual > 0 else float('nan')
    q_rate_hz = 1.0 / q_mean_dt if q_mean_dt > 0 else float('nan')
    return f"""\
# Wheel hardcode-calibration report - wheel {wheel}
# Generated {datetime.datetime.now().isoformat(timespec='seconds')}
# Phase 1 (stationary): {n} samples over {duration_actual:.1f}s (~{rate_hz:.1f} Hz)
# Phase 2 (motion): {q_n_pairs} usable sample triples over {motion_duration_actual:.1f}s
#   (~{q_rate_hz:.1f} Hz effective) - quad treated as ground truth
#
# HOW TO USE: open stm32_fl_kf_test_kf_F411/Core/Src/mobility_peripherals.c
# and stm32_fl_kf_test_kf_F411/Core/Inc/mobility_peripherals.h, paste the
# values below in place of the current ones (see the exact lines quoted
# at the bottom of this file), then rebuild and reflash THIS wheel's board.
#
# Reminder: --wheel only names this file - it does NOT confirm which
# physical board was actually talking to wheel_teleop_node.py while this
# ran. Double check wheel_teleop_node's own wheel_id param was already
# set to {wheel} and wheel {wheel} itself was the one being calibrated
# during both phases, before trusting this file.

# === 1. Magnetic encoder zero reference (Phase 1, stationary) ===
# Raw mag reading while stationary at the physical zero position:
#   mean = {mag_mean_deg:.3f}deg, std = {mag_std_deg:.3f}deg (over the session - should be
#   small; a large std here means the wheel was NOT actually still)
ENCODER_ZERO_RAW_COUNTS = {mag_zero_raw}

# === 2. EKF process noise (Q) - MEASURED in Phase 2 (motion), quad as ground truth ===
# CAVEATS (read before trusting these - see this tool's own docstring for the full
# explanation): quad is assumed noise-free for this estimate (some of its own small
# measurement noise leaks in as if it were process noise); this is only valid AT the
# ~{q_rate_hz:.1f}Hz sample rate observed above - the STM32's real ekf_predict() call rate
# is almost certainly much faster and unknown from the PC side, so the TRUE per-call
# value the firmware needs may be smaller than this. If the filter feels too twitchy/
# overconfident in mag+quad after hardcoding these, try scaling BOTH down (e.g. by half)
# rather than re-running this tool differently.
EKF_Q_THETA = {q_theta:.2f}
EKF_Q_OMEGA = {q_omega:.2f}

# === 3. EKF measurement noise (R) - MEASURED in Phase 1 (stationary) ===
# (same technique/units as calibration/stationary_variance_calibration.py -
# raw sensor variance while the wheel was held stationary, converted to
# raw-AS5600-count^2 / raw-AS5600-count^2-per-second^2)
# quad: mean={quad_mean_deg:.3f}deg  std={quad_std_deg:.3f}deg
# gyro: std={gyro_std_deg_s:.3f}deg/s
EKF_R_MAG  = {r_mag:.2f}
EKF_R_GYRO = {r_gyro:.2f}
EKF_R_QUAD = {r_quad:.2f}

# === Exactly what to paste ===
# In mobility_peripherals.h, replace the EKF_Q_*_DEFAULT/EKF_R_*_DEFAULT lines with:
#define EKF_Q_THETA_DEFAULT ({q_theta:.2f}f)
#define EKF_Q_OMEGA_DEFAULT ({q_omega:.2f}f)
#define EKF_R_MAG_DEFAULT   ({r_mag:.2f}f)
#define EKF_R_GYRO_DEFAULT  ({r_gyro:.2f}f)
#define EKF_R_QUAD_DEFAULT  ({r_quad:.2f}f)
#
# In mobility_peripherals.c's ekf_init(), replace:
#     ekf_mag_zero_offset = 0;
# with:
#     ekf_mag_zero_offset = {mag_zero_raw};
"""


def run_phase(node, seconds, label):
    print(f'{label} for {seconds}s...')
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=max(0.0, end - time.monotonic()))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--wheel', required=True, choices=WHEEL_NAMES,
                         help='Which wheel this session is for (FL/FR/BL/BR) - names the output '
                              'file only, see this module\'s own docstring.')
    parser.add_argument('--duration', type=float, default=10.0,
                         help='Phase 1 (stationary) duration in seconds (default 10.0).')
    parser.add_argument('--motion-duration', type=float, default=15.0,
                         help='Phase 2 (motion) duration in seconds (default 15.0).')
    parser.add_argument('--output-dir', default='.',
                         help='Directory to write wheel_calib_<WHEEL>.txt into (default: cwd).')
    args = parser.parse_args()

    rclpy.init()
    node = WheelHardcodeCalibrationNode()

    print(f'Calibrating wheel {args.wheel} - confirm wheel_teleop_node\'s own wheel_id param is '
          f'ALREADY set to {args.wheel}.')
    print('--- Phase 1: stationary (zero reference + measurement noise) ---')
    print('Position the wheel at its physical zero mark and hold it COMPLETELY STILL.')
    run_phase(node, args.duration, 'Logging /wheel_kf_state')

    n = len(node.mag_samples_deg)
    if n < 2:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(f'Only {n} sample(s) received on /wheel_kf_state - is wheel_teleop_node running?')
    duration_actual = node.timestamps[-1] - node.timestamps[0]

    mag_mean_deg, mag_var_deg2, mag_std_deg, _ = wraparound_mean_std(node.mag_samples_deg)
    quad_mean_deg, quad_var_deg2, quad_std_deg, _ = wraparound_mean_std(node.quad_samples_deg)
    gyro_var_deg2_s2 = plain_variance(node.gyro_samples_deg_s)
    gyro_std_deg_s = math.sqrt(gyro_var_deg2_s2)

    r_mag = mag_var_deg2 * DEG2_TO_COUNT2
    r_quad = quad_var_deg2 * DEG2_TO_COUNT2
    r_gyro = gyro_var_deg2_s2 * DEG2_TO_COUNT2
    mag_zero_raw = deg_to_raw_counts(mag_mean_deg)

    node.reset_samples()
    print('\n--- Phase 2: motion (process noise) ---')
    print('JOYSTICK the wheel through VARIED motion now - accelerate, decelerate, reverse '
          'direction a few times. NOT one constant-speed sweep (looks too predictable, '
          'underestimates process noise). Press Enter when ready to start.')
    input()
    run_phase(node, args.motion_duration, 'Logging /wheel_kf_state (motion)')

    q_n = len(node.quad_samples_deg)
    if q_n < 5:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(f'Only {q_n} sample(s) received during Phase 2 - is wheel_teleop_node running?')
    motion_duration_actual = node.timestamps[-1] - node.timestamps[0]

    theta_counts = unwrap_trajectory_to_counts(node.quad_samples_deg, COUNTS_PER_REV)
    q_theta, q_omega, q_n_pairs, q_mean_dt = estimate_process_noise(theta_counts, node.timestamps)
    if q_n_pairs < 1:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit('Not enough usable motion samples to estimate process noise - try a longer '
                 '--motion-duration or check /wheel_kf_state is actually updating.')

    report = format_report(
        args.wheel, duration_actual, n, mag_mean_deg, mag_std_deg, mag_zero_raw,
        quad_mean_deg, quad_std_deg, gyro_std_deg_s, r_mag, r_gyro, r_quad,
        q_theta, q_omega, q_n_pairs, q_mean_dt, motion_duration_actual,
    )

    print(f'\n{report}')

    out_path = f'{args.output_dir.rstrip("/")}/wheel_calib_{args.wheel}.txt'
    with open(out_path, 'w') as f:
        f.write(report)
    print(f'Written to {out_path}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
