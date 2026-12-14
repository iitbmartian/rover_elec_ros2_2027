"""
Live KF-diagnostic dashboard for wheel_node_test_kf_f411 - runs
ALONGSIDE wheel_teleop_node (a separate process/terminal), subscribing
to the real /wheel_kf_state topic it publishes. This package's entire
purpose is testing the STM32's Kalman filter in isolation - so this
plot shows EVERY raw and fused value side by side, not just
target-vs-actual:

  Panel 1: raw_mag_deg (AS5600, ~2Hz, noisy) vs fused_theta_deg
           (STM32 EKF's angle estimate, ~100Hz as of 2026-12-10 later,
           was ~20Hz, filtered) - the core
           "is the KF's angle estimate any good" comparison. Both are
           wrapped to [-180, 180) for display (see _wrap_signed_deg) -
           this means a real wrap-around WILL show as a vertical jump
           on the plot, by design (2026-12-06: this panel shows the
           actual wrapped angle, not a continuity-smoothed one - see
           track.md).
           2026-12-07: raw_mag_deg AS PLOTTED/LOGGED HERE is zero-
           referenced to the firmware's own live zero (CHANGED
           2026-12-10, later - see track.md "raw_mag_deg always looked
           unrelated to fused_theta_deg" fix) - NOT the same raw,
           uncorrected value wheel_teleop_node.py's /wheel_kf_state
           publishes under the same field name (that one is
           deliberately never offset-corrected - see its own comment).
           This is a ROS-side-only, display/logging convenience so this
           panel's two lines visually agree at the position you last
           zero-cal'd at - the firmware's own ekf_mag_zero_offset is
           never transmitted over CAN, so this dashboard derives its
           own zero reference FROM TELEMETRY ITSELF (raw_mag_deg minus
           fused_theta_deg_raw, which is already zero-corrected on-chip
           and restored from flash on every boot) the first sample it
           sees, and also resyncs immediately on a live /can/zero_cal
           it happens to observe. OLD (until 2026-12-10, later): only
           ever derived from witnessing a live ZERO_CAL, so a dashboard
           started after the one-time calibration (persisted on the
           STM32 via flash, outlasting any one ROS session) never got a
           real zero reference and plotted the wheel's unrelated raw
           absolute angle instead. Y-axis is fixed to [-180, 180] with
           gridlines every 45deg (CHANGED 2026-12-10, later: was 10deg),
           since both lines are already wrapped to that range.
  Panel 2: raw_gyro_deg_s (BNO055, pre-fusion, SELECTED axis, ~100Hz as
           of 2026-12-10 later, was ~20Hz), fused_rate_deg_s (NEW -
           gyro+accel complementary-filtered rate, what actually feeds
           the EKF's gyro update) and fused_omega_deg_s (STM32 EKF's
           own rate estimate, ~100Hz, same change) - three-way
           comparison for angular RATE.
  Panel 3 (ported from wheel_node_test_kf_F401): accel_axis_a_raw/
           accel_axis_b_raw - the two accelerometer axes perpendicular
           to gyro_axis_select, used for the complementary filter's
           tilt computation. Own y-axis (raw LSB counts, not degrees).
           If these look like flat noise regardless of wheel position,
           the selected axis is aligned with gravity and gyro_accel_alpha
           should stay near 1.0 - see STEPS.md.
  Panel 4: raw_quad_deg (TIM3 quadrature, ~2Hz, converted from raw
           ticks via QUAD_COUNTS_PER_REV and wrapped to [-180, 180)
           same as Panel 1 - see _wrap_signed_deg. 2026-12-07: this
           used to be plotted as a raw, unbounded tick count that grew
           into the thousands across a few revolutions - see track.md).
           Fused into theta by default since 2026-12-06
           (EKF_QUAD_COUNTS_PER_REV=16128.0, measured: 28 CPR at the
           motor shaft * 19.2:1 internal gearbox * 30:1 external gear -
           CHANGED 2026-12-08, twice: first wrongly used just 840
           (30:1 only, replacing the internal 19.2:1 instead of
           compounding it), corrected to 16128 (both gear stages, in
           series) - see track.md).
           2026-12-07 (later): also zero-referenced to the firmware's
           own live zero, same mechanism as raw_mag_deg's own zero-ref
           above (CHANGED 2026-12-10, later: derived from telemetry
           itself, not just a witnessed ZERO_CAL - see above) - so all
           three of raw_mag_deg/raw_quad_deg/fused_theta_deg read ~0 at
           the calibration pose, a common reference for eyeballing
           agreement between all three. Same fixed [-180,180]
           axis/45deg gridlines (CHANGED 2026-12-10, later: was 10deg)
           as Panel 1.
  Panel 5: commanded_pwm (what YOU, the joystick, told the wheel to do) -
           for correlating sensor/KF behavior with actual commanded motion.
  Panel 6: sensor health (as_ok, bno_ok) and limit switches - step
           functions, 0/1, so a sensor dropout or switch press is
           immediately visible against the other panels' timeline.

"All data possible should be logged" - every single field
wheel_teleop_node.py's /wheel_kf_state carries is plotted somewhere in
this dashboard, nothing held back. As of 2026-12-06, it's ALSO written
to a timestamped CSV file alongside wherever this is run from (one row
per /wheel_kf_state sample, same values as plotted) - a persistent
record of a run, not just what was on screen while it was live. See
--log-file to override the path, or --no-log to disable.

Run (after wheel_teleop_node + the real CAN bridge are already running
- see STEPS.md):
    source install/setup.bash
    ros2 run wheel_node_test_kf_f411 live_wheel_plot
    # or: python3 live_wheel_plot.py --window 20   (seconds of history shown)
"""
import argparse
import collections
import csv
import datetime
import math
import threading
import time

import matplotlib
import matplotlib.animation
import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray

matplotlib.rcParams['toolbar'] = 'None'

# Must match wheel_teleop_node.py's own STATE_FIELDS order exactly.
IDX_PWM = 0
IDX_RAW_MAG = 1
IDX_RAW_QUAD = 2
IDX_RAW_GYRO = 3
IDX_FUSED_THETA_RAW = 4
IDX_FUSED_THETA_CORRECTED = 5
IDX_FUSED_OMEGA = 6
IDX_AS_OK = 7
IDX_BNO_OK = 8
IDX_LS_LEFT = 9
IDX_LS_RIGHT = 10
# NEW (ported from wheel_node_test_kf_F401):
IDX_ACCEL_A = 11
IDX_ACCEL_B = 12
IDX_FUSED_RATE = 13

# Column order for both the plotted series dict and the CSV log - keep
# these in sync (CSV header is derived straight from this tuple).
LOG_FIELDS = (
    't_s', 'pwm', 'raw_mag_deg', 'raw_quad_deg', 'raw_gyro_deg_s',
    'fused_theta_deg', 'fused_omega_deg_s', 'as_ok', 'bno_ok',
    'ls_left', 'ls_right', 'accel_a_raw', 'accel_b_raw', 'fused_rate_deg_s',
)


def _wrap_signed_deg(x):
    """Wrap to [-180, 180) - restated here (not sys.path-imported) same
    as wheel_teleop_node.py's own _wrap_deg(), for the FINAL, plotted/
    logged angle value only (see track.md's 2026-12-06 entry: this
    replaced an earlier continuity-preserving unwrap that let the
    plotted value grow unbounded across multiple revolutions)."""
    return ((x + 180.0) % 360.0) - 180.0


class LiveKfPlotNode(Node):

    def __init__(self, window_s, log_path=None):
        super().__init__('live_wheel_plot')
        self.window_s = window_s
        self.t0 = time.monotonic()
        self._lock = threading.Lock()

        # One deque per series, all sharing a common time axis - bounded
        # by wall-clock window, not sample count.
        self.t = collections.deque()
        self.series = {name: collections.deque() for name in (
            'pwm', 'raw_mag', 'raw_quad', 'raw_gyro',
            'fused_theta', 'fused_omega',
            'as_ok', 'bno_ok', 'ls_left', 'ls_right',
            'accel_a', 'accel_b', 'fused_rate',  # NEW (ported from wheel_node_test_kf_F401)
        )}

        # NEW (2026-12-07): raw_mag_deg's OWN zero reference, tracked
        # independently here (not transmitted by the firmware - see this
        # module's docstring) so Panel 1's two lines agree at the
        # position last zero-cal'd. _last_raw_mag_raw is the most recent
        # UNWRAPPED raw_mag_deg sample seen, cached every _on_state() so
        # _on_zero_cal() has something to capture at the instant a
        # ZERO_CAL goes by.
        #
        # BUG FIX (found 2026-12-10, later - user report: raw_mag_deg's
        # displayed relationship to fused_theta_deg looked wrong/
        # unrelated): None (not 0.0) is the "not yet derived" sentinel -
        # see _on_state()'s lazy-init. The OLD default of 0.0 meant a
        # dashboard that started AFTER the one-time ZERO_CAL (e.g. the
        # zero was set in an earlier session and only persists on the
        # STM32 via flash, not re-sent this session) never derived a
        # real zero-reference at all - raw_mag_deg then plotted the
        # wheel's completely unrelated RAW ABSOLUTE AS5600 angle,
        # offset from fused_theta_deg by an arbitrary constant with no
        # reason to look anything like it.
        self._mag_zero_ref = None
        self._last_raw_mag_raw = 0.0
        # NEW (common zero reference for all traces at ZERO_CAL): same
        # treatment as raw_mag_deg above, now also applied to
        # raw_quad_deg - without this, raw_quad_deg has no zero
        # reference at all (firmware's own ekf_quad_zero_offset is never
        # transmitted), so it could sit anywhere in [-180,180) at the
        # cal position while raw_mag_deg/fused_theta_deg both read ~0 -
        # making it hard to eyeball agreement between all three traces.
        # Same None-sentinel bug fix as _mag_zero_ref above.
        self._quad_zero_ref = None
        self._last_raw_quad_raw = 0.0

        # NEW (2026-12-10/autocal_kf_test_F411_final): if /wheel_kf_state goes quiet for a
        # while (an STM reset) and then resumes, the frozen _mag_zero_ref/_quad_zero_ref above
        # would otherwise silently keep using whatever they were derived from BEFORE the reset
        # - stale relative to the firmware's own (possibly different) zero after the reboot.
        # _on_state() checks this against wall-clock time and resets them to None (forcing a
        # fresh lazy-init) if the gap was long enough to plausibly be a reset, not just a
        # normal pause between samples.
        self._last_state_wall_time = None

        # NEW (2026-12-06): persistent CSV record of every sample, same
        # values as plotted (bounded-wrapped angles, not a continuity-
        # smoothed value) - see LOG_FIELDS/_wrap_signed_deg above.
        self._log_file = None
        self._log_writer = None
        if log_path is not None:
            self._log_file = open(log_path, 'w', newline='')
            self._log_writer = csv.writer(self._log_file)
            self._log_writer.writerow(LOG_FIELDS)
            self._log_file.flush()
            self.get_logger().info(f'logging every sample to {log_path}')

        self.create_subscription(Float32MultiArray, '/wheel_kf_state', self._on_state, 50)
        # NEW (2026-12-07): same topic wheel_teleop_node.py/debug_cli.py
        # publish to when a ZERO_CAL is sent - see _on_zero_cal(). Bare
        # trigger, no payload - this plot doesn't need any value, just
        # the event.
        self.create_subscription(Empty, '/can/zero_cal', self._on_zero_cal, 10)
        self.get_logger().info(
            f'live_wheel_plot (KF-diagnostic) listening on /wheel_kf_state, window={window_s}s')

    def close_log(self):
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    def _on_zero_cal(self, msg):
        with self._lock:
            self._mag_zero_ref = self._last_raw_mag_raw
            self._quad_zero_ref = self._last_raw_quad_raw
        self.get_logger().info(
            f'ZERO_CAL observed - raw_mag_deg/raw_quad_deg display now '
            f'zero-referenced to {self._mag_zero_ref:.2f}/'
            f'{self._quad_zero_ref:.2f} deg')

    def _on_state(self, msg):
        d = msg.data
        fused_theta = _wrap_signed_deg(d[IDX_FUSED_THETA_CORRECTED])
        now = time.monotonic() - self.t0
        with self._lock:
            # BUG FIX (2026-12-10/autocal_kf_test_F411_final): if /wheel_kf_state goes quiet
            # for more than 1s (an STM reset, most likely) and then resumes, the frozen
            # _mag_zero_ref/_quad_zero_ref below would otherwise keep using whatever they were
            # derived from BEFORE the reset - stale relative to the firmware's own zero after
            # rebooting. Force a fresh lazy-init on the next sample instead of silently reusing
            # a stale one. 1s is well above this topic's normal ~10-100Hz publish rate, so a
            # single slow tick never false-triggers this.
            wall_now = time.monotonic()
            if self._last_state_wall_time is not None and (wall_now - self._last_state_wall_time) > 1.0:
                self._mag_zero_ref = None
                self._quad_zero_ref = None
            self._last_state_wall_time = wall_now

            self._last_raw_mag_raw = d[IDX_RAW_MAG]
            self._last_raw_quad_raw = d[IDX_RAW_QUAD]
            # BUG FIX (2026-12-10, later - see __init__'s own comment): lazy-derive the zero-
            # reference from telemetry itself on the FIRST sample seen, rather than only ever
            # from a live ZERO_CAL event. fused_theta_deg_raw is ALREADY zero-corrected
            # on-chip (ekf_apply_zero()/cal_poll() in mobility_peripherals.c, restored from
            # flash on every boot regardless of whether THIS dashboard session ever saw a
            # ZERO_CAL) - raw_mag/raw_quad's absolute reading minus that gives back the same
            # zero-offset the firmware itself is using, right now, with no dependency on
            # timing/session history. A fresh ZERO_CAL (_on_zero_cal() below) still resyncs
            # immediately rather than waiting for this to self-correct next sample.
            #
            # BUG FIX (found 2026-12-10, later still): `d[IDX_FUSED_THETA_RAW]` is NaN until
            # wheel_teleop_node.py receives its own first /can/fused_data sample (it inits
            # fused_theta_deg_raw to float('nan') - see its own __init__) - which can be
            # several seconds after boot (CAN_Send_FusedData() now deliberately withholds
            # FUSED_DATA during cal_state==CAL_IDLE - see mobility_peripherals.c). Deriving
            # the zero-ref from a NaN sample would silently poison it to NaN FOREVER (the
            # `is None` check alone doesn't catch an already-derived-but-NaN value), making
            # raw_mag/raw_quad disappear from the plot for the rest of the run. Guard with
            # math.isnan() so a bad/too-early sample is skipped, not locked in - a later,
            # valid sample still gets the lazy-init treatment normally.
            if self._mag_zero_ref is None and not math.isnan(d[IDX_FUSED_THETA_RAW]):
                self._mag_zero_ref = d[IDX_RAW_MAG] - d[IDX_FUSED_THETA_RAW]
            if self._quad_zero_ref is None and not math.isnan(d[IDX_FUSED_THETA_RAW]):
                self._quad_zero_ref = d[IDX_RAW_QUAD] - d[IDX_FUSED_THETA_RAW]
            mag_zero_ref = self._mag_zero_ref if self._mag_zero_ref is not None else 0.0
            quad_zero_ref = self._quad_zero_ref if self._quad_zero_ref is not None else 0.0
            raw_mag = _wrap_signed_deg(d[IDX_RAW_MAG] - mag_zero_ref)
            raw_quad = _wrap_signed_deg(d[IDX_RAW_QUAD] - quad_zero_ref)
            self.t.append(now)
            self.series['pwm'].append(d[IDX_PWM])
            self.series['raw_mag'].append(raw_mag)
            self.series['raw_quad'].append(raw_quad)
            self.series['raw_gyro'].append(d[IDX_RAW_GYRO])
            self.series['fused_theta'].append(fused_theta)
            self.series['fused_omega'].append(d[IDX_FUSED_OMEGA])
            self.series['as_ok'].append(d[IDX_AS_OK])
            self.series['bno_ok'].append(d[IDX_BNO_OK])
            self.series['ls_left'].append(d[IDX_LS_LEFT])
            self.series['ls_right'].append(d[IDX_LS_RIGHT])
            self.series['accel_a'].append(d[IDX_ACCEL_A])    # NEW
            self.series['accel_b'].append(d[IDX_ACCEL_B])    # NEW
            self.series['fused_rate'].append(d[IDX_FUSED_RATE])  # NEW
            cutoff = now - self.window_s
            while self.t and self.t[0] < cutoff:
                self.t.popleft()
                for dq in self.series.values():
                    dq.popleft()
            if self._log_writer is not None:
                self._log_writer.writerow([
                    now, d[IDX_PWM], raw_mag, raw_quad, d[IDX_RAW_GYRO],
                    fused_theta, d[IDX_FUSED_OMEGA], d[IDX_AS_OK], d[IDX_BNO_OK],
                    d[IDX_LS_LEFT], d[IDX_LS_RIGHT], d[IDX_ACCEL_A], d[IDX_ACCEL_B],
                    d[IDX_FUSED_RATE],
                ])
                self._log_file.flush()

    def snapshot(self):
        with self._lock:
            return list(self.t), {k: list(v) for k, v in self.series.items()}


def _spin_in_background(node):
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    return thread


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--window', type=float, default=20.0,
                         help='seconds of history to keep on screen (default: 20)')
    parser.add_argument('--refresh-ms', type=int, default=100,
                         help='plot redraw period in ms (default: 100, i.e. 10Hz)')
    parser.add_argument('--log-file', type=str, default=None,
                         help='CSV path to log every sample to (default: '
                              'wheel_kf_plot_log_<timestamp>.csv in the cwd)')
    parser.add_argument('--no-log', action='store_true',
                         help='disable the CSV record entirely')
    parsed, _ = parser.parse_known_args(args)

    log_path = None
    if not parsed.no_log:
        log_path = parsed.log_file or (
            f'wheel_kf_plot_log_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv')

    rclpy.init(args=args)
    node = LiveKfPlotNode(parsed.window, log_path=log_path)
    _spin_in_background(node)

    fig, axes = plt.subplots(6, 1, sharex=True, figsize=(10, 13))
    ax_angle, ax_rate, ax_accel, ax_quad, ax_pwm, ax_health = axes
    fig.suptitle('wheel_node_test_kf_f411 - KF diagnostics (raw sensor vs STM32 EKF estimate)')

    line_raw_mag, = ax_angle.plot([], [], label='raw_mag_deg (AS5600, ~2Hz, zeroed to firmware zero)',
                                   color='tab:orange')
    line_fused_theta, = ax_angle.plot(
        [], [], label='fused_theta_deg (STM32 EKF, ~100Hz)', color='tab:blue')
    ax_angle.set_ylabel('angle (deg)')
    # NEW (2026-12-07): fixed y-axis, gridlines every 10deg (CHANGED
    # 2026-12-10, later: 45deg, requested explicitly) - both series
    # are already wrapped to [-180, 180) (see _wrap_signed_deg), so this
    # range is exact, not a guess.
    ax_angle.set_ylim(-180, 180)
    ax_angle.set_yticks(range(-180, 181, 45))
    ax_angle.legend(loc='upper right', fontsize=8)
    ax_angle.grid(True, alpha=0.3)

    line_raw_gyro, = ax_rate.plot(
        [], [], label='raw_gyro_deg_s (BNO055, pre-fusion, selected axis)', color='tab:red')
    line_fused_rate, = ax_rate.plot(
        [], [], label='fused_rate_deg_s (gyro+accel complementary filter, NEW)', color='tab:pink')
    line_fused_omega, = ax_rate.plot(
        [], [], label='fused_omega_deg_s (STM32 EKF)', color='tab:green')
    ax_rate.axhline(0, color='k', linewidth=0.5)
    ax_rate.set_ylabel('rate (deg/s)')
    ax_rate.legend(loc='upper right', fontsize=8)
    ax_rate.grid(True, alpha=0.3)

    # NEW (ported from wheel_node_test_kf_F401):
    line_accel_a, = ax_accel.plot([], [], label='accel_axis_a_raw', color='tab:cyan')
    line_accel_b, = ax_accel.plot([], [], label='accel_axis_b_raw', color='tab:olive')
    ax_accel.set_ylabel('accel\n(raw LSB)')
    ax_accel.legend(loc='upper right', fontsize=8)
    ax_accel.grid(True, alpha=0.3)

    line_quad, = ax_quad.plot([], [], label='raw_quad_deg (TIM3, fused into theta, zeroed to firmware zero)',
                               color='tab:purple')
    ax_quad.set_ylabel('quad angle\n(deg)')
    # NEW (2026-12-07): same fixed [-180, 180) axis/45deg gridlines
    # (CHANGED 2026-12-10, later: was 10deg) as ax_angle above, same
    # reasoning (also already wrapped).
    ax_quad.set_ylim(-180, 180)
    ax_quad.set_yticks(range(-180, 181, 45))
    ax_quad.legend(loc='upper right', fontsize=8)
    ax_quad.grid(True, alpha=0.3)

    line_pwm, = ax_pwm.plot([], [], color='tab:gray')
    ax_pwm.axhline(1.0, color='gray', linestyle='--', linewidth=0.7)
    ax_pwm.axhline(-1.0, color='gray', linestyle='--', linewidth=0.7)
    ax_pwm.set_ylim(-1.15, 1.15)
    ax_pwm.set_ylabel('commanded\npwm [-1,1]')
    ax_pwm.grid(True, alpha=0.3)

    line_as_ok, = ax_health.plot([], [], label='as_ok (AS5600)', color='tab:cyan', drawstyle='steps-post')
    line_bno_ok, = ax_health.plot([], [], label='bno_ok (BNO055)', color='tab:olive', drawstyle='steps-post')
    line_ls_left, = ax_health.plot([], [], label='ls_left', color='tab:pink', drawstyle='steps-post')
    line_ls_right, = ax_health.plot([], [], label='ls_right', color='tab:brown', drawstyle='steps-post')
    ax_health.set_ylim(-0.2, 1.2)
    ax_health.set_ylabel('health /\nlimit sw')
    ax_health.set_xlabel('time (s)')
    ax_health.legend(loc='upper right', fontsize=7, ncol=4)
    ax_health.grid(True, alpha=0.3)

    all_lines = (line_raw_mag, line_fused_theta, line_raw_gyro, line_fused_rate, line_fused_omega,
                 line_accel_a, line_accel_b, line_quad, line_pwm,
                 line_as_ok, line_bno_ok, line_ls_left, line_ls_right)

    def update(_frame):
        t, s = node.snapshot()
        if not t:
            return all_lines
        line_raw_mag.set_data(t, s['raw_mag'])
        line_fused_theta.set_data(t, s['fused_theta'])
        line_raw_gyro.set_data(t, s['raw_gyro'])
        line_fused_rate.set_data(t, s['fused_rate'])  # NEW
        line_fused_omega.set_data(t, s['fused_omega'])
        line_accel_a.set_data(t, s['accel_a'])  # NEW
        line_accel_b.set_data(t, s['accel_b'])  # NEW
        line_quad.set_data(t, s['raw_quad'])
        line_pwm.set_data(t, s['pwm'])
        line_as_ok.set_data(t, s['as_ok'])
        line_bno_ok.set_data(t, s['bno_ok'])
        line_ls_left.set_data(t, s['ls_left'])
        line_ls_right.set_data(t, s['ls_right'])
        # NEW (2026-12-07): ax_angle/ax_quad are no longer in this list -
        # their y-axis is fixed to [-180, 180) with 90deg gridlines (set
        # above, once), not autoscaled, since both series are already
        # wrapped to that exact range.
        for ax in (ax_rate, ax_accel):
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        ax_angle.set_xlim(max(0, t[-1] - parsed.window), max(parsed.window, t[-1]))
        return all_lines

    ani = matplotlib.animation.FuncAnimation(
        fig, update, interval=parsed.refresh_ms, blit=False, cache_frame_data=False)
    plt.tight_layout()
    try:
        plt.show()
    finally:
        node.close_log()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
