"""
Offline tests for live_wheel_plot.py's _wrap_signed_deg() and the CSV-
row-writing half of _on_state() - same "bind the real method to a fake
SimpleNamespace node" technique the rest of this project's test suites
use, so TestOnStateLogging exercises the REAL _on_state() code, not a
reimplementation.

_wrap_signed_deg(): the bounded [-180, 180) wrap applied to the three
angle series (raw_mag, raw_quad, fused_theta) before they're plotted/
logged (2026-12-06: replaced an earlier continuity-preserving unwrap
that let the plotted value grow unbounded across multiple revolutions;
2026-12-07: raw_quad joined raw_mag/fused_theta here too, since it's
now a degrees value (see wheel_teleop_node.py's QUAD_COUNTS_PER_REV)
instead of a raw, unbounded tick count - see track.md).
"""
import collections
import csv
import io
import math
import threading

import pytest

from wheel_node_test_kf_f411.live_wheel_plot import (
    IDX_FUSED_THETA_RAW, IDX_RAW_MAG, IDX_RAW_QUAD, LOG_FIELDS, LiveKfPlotNode,
    _wrap_signed_deg,
)


class TestWrapSignedDeg:

    def test_already_in_range_passes_through_unchanged(self):
        assert _wrap_signed_deg(10.0) == pytest.approx(10.0)
        assert _wrap_signed_deg(-10.0) == pytest.approx(-10.0)
        assert _wrap_signed_deg(0.0) == pytest.approx(0.0)

    def test_just_above_180_wraps_to_just_above_negative_180(self):
        assert _wrap_signed_deg(181.0) == pytest.approx(-179.0)

    def test_359_wraps_to_negative_1(self):
        assert _wrap_signed_deg(359.0) == pytest.approx(-1.0)

    def test_180_itself_wraps_to_negative_180(self):
        assert _wrap_signed_deg(180.0) == pytest.approx(-180.0)

    def test_negative_180_stays_negative_180(self):
        assert _wrap_signed_deg(-180.0) == pytest.approx(-180.0)

    def test_result_is_always_bounded_regardless_of_input_magnitude(self):
        for x in (0.0, 359.9, 360.1, 720.0, -360.0, 1080.5, -725.0):
            result = _wrap_signed_deg(x)
            assert -180.0 <= result < 180.0

    def test_small_oscillation_near_the_wrap_point_stays_bounded(self):
        raw_sequence = [0.0, 2.0, 4.0, 2.0, 358.0, 356.0, 358.0, 2.0, 4.0, 2.0, 358.0]
        wrapped = [_wrap_signed_deg(raw) for raw in raw_sequence]
        for w in wrapped:
            assert -180.0 <= w < 180.0


class _FakeMsg:
    def __init__(self, data):
        self.data = data


def _make_fake_plot_node(log_file=None):
    from types import SimpleNamespace
    node = SimpleNamespace()
    node.t0 = 0.0
    node.window_s = 20.0
    node._lock = threading.Lock()
    node.get_logger = lambda: SimpleNamespace(info=lambda *a: None)
    node.t = collections.deque()
    node.series = {name: collections.deque() for name in (
        'pwm', 'raw_mag', 'raw_quad', 'raw_gyro',
        'fused_theta', 'fused_omega',
        'as_ok', 'bno_ok', 'ls_left', 'ls_right',
        'accel_a', 'accel_b', 'fused_rate',
    )}
    node._log_file = log_file
    if log_file is not None:
        node._log_writer = csv.writer(log_file)
        node._log_writer.writerow(LOG_FIELDS)  # mirrors __init__'s own header write
    else:
        node._log_writer = None
    # NEW (2026-12-07): raw_mag_deg's own zero reference - see
    # LiveKfPlotNode.__init__'s own comment. None (CHANGED 2026-12-10,
    # later, was 0.0) is the "not yet derived" sentinel _on_state()'s
    # lazy-init looks for - see TestZeroCalTracking.
    node._mag_zero_ref = None
    node._last_raw_mag_raw = 0.0
    # NEW (common zero reference for all traces at ZERO_CAL): same
    # treatment, now also for raw_quad_deg - see __init__'s own comment.
    node._quad_zero_ref = None
    node._last_raw_quad_raw = 0.0
    # NEW (2026-12-10/autocal_kf_test_F411_final) - see _on_state()'s own
    # gap-detection comment/TestZeroRefStalenessReset below.
    node._last_state_wall_time = None
    return node


# IDX order: pwm, raw_mag, raw_quad (now a degrees value, see
# wheel_teleop_node.py's QUAD_COUNTS_PER_REV), raw_gyro, fused_theta_raw,
# fused_theta_corrected, fused_omega, as_ok, bno_ok, ls_left, ls_right,
# accel_a, accel_b, fused_rate - see live_wheel_plot.py's IDX_* consts.
# raw_quad=1234.0 deliberately exercises the "several revolutions'
# worth of degrees" case the wrap is meant to bound (wraps to 154.0).
_SAMPLE_DATA = [0.5, 359.0, 1234.0, 10.0, 181.0, 181.0, 5.0, 1.0, 1.0, 0.0, 0.0, 100.0, -50.0, 4.5]


class TestOnStateLogging:

    def test_logged_row_uses_the_wrapped_angle_not_the_raw_one(self):
        log_file = io.StringIO()
        node = _make_fake_plot_node(log_file)
        # bypass the lazy-init zero-ref derivation (TestZeroCalTracking's
        # own concern) - this test is only about the wrap, not the zero-ref.
        node._mag_zero_ref = 0.0
        node._quad_zero_ref = 0.0
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        log_file.seek(0)
        rows = list(csv.reader(log_file))
        assert rows[0] == list(LOG_FIELDS)
        logged = rows[1]
        assert float(logged[LOG_FIELDS.index('raw_mag_deg')]) == pytest.approx(-1.0)
        assert float(logged[LOG_FIELDS.index('raw_quad_deg')]) == pytest.approx(154.0)
        assert float(logged[LOG_FIELDS.index('fused_theta_deg')]) == pytest.approx(-179.0)

    def test_no_log_writer_does_not_crash(self):
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        assert len(node.t) == 1

    def test_plotted_series_also_use_the_wrapped_angle(self):
        node = _make_fake_plot_node(log_file=None)
        node._mag_zero_ref = 0.0  # bypass lazy-init - see the logging test's own comment
        node._quad_zero_ref = 0.0
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        assert node.series['raw_mag'][0] == pytest.approx(-1.0)
        assert node.series['raw_quad'][0] == pytest.approx(154.0)
        assert node.series['fused_theta'][0] == pytest.approx(-179.0)


class TestZeroCalTracking:
    """raw_mag_deg/raw_quad_deg's own common zero reference (2026-12-07,
    extended to raw_quad_deg later the same day) - see
    LiveKfPlotNode.__init__'s and _on_zero_cal()'s own comments. The
    firmware never transmits its own ekf_mag_zero_offset/
    ekf_quad_zero_offset directly, so this dashboard derives the same
    value two ways (CHANGED 2026-12-10, later): lazily, from the first
    sample's own fused_theta_deg_raw (already zero-corrected on-chip -
    see the lazy-init test below), and immediately resynced on a live
    /can/zero_cal it happens to observe (the rest of this class) - so
    Panel 1/4's lines all agree (~0) at the position last zero-cal'd,
    with or without this dashboard having witnessed that calibration."""

    def test_lazy_init_derives_zero_ref_from_telemetry_before_any_zero_cal(self):
        """BUG FIX (found 2026-12-10, later - user report: raw_mag_deg
        looked unrelated to fused_theta_deg in the plot): this REPLACES
        an older test that asserted the opposite ("unaffected until a
        live ZERO_CAL") - that was exactly the bug. A dashboard started
        after the one-time calibration (persisted on the STM32 via
        flash, outlasting any one ROS session) never saw a live
        ZERO_CAL and so never derived any zero reference at all,
        leaving raw_mag_deg plotting the wheel's unrelated raw absolute
        angle. Now the very FIRST sample lazy-derives the zero
        reference from fused_theta_deg_raw (already zero-corrected
        on-chip, restored from flash every boot) - no live ZERO_CAL
        needed - so raw_mag/raw_quad read in the SAME frame as
        fused_theta immediately, from sample one."""
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        # raw_mag(359.0) - fused_theta_raw(181.0) = 178.0; raw_quad(1234.0) - 181.0 = 1053.0
        assert node._mag_zero_ref == pytest.approx(178.0)
        assert node._quad_zero_ref == pytest.approx(1053.0)
        assert node.series['raw_mag'][0] == pytest.approx(node.series['fused_theta'][0])
        assert node.series['raw_quad'][0] == pytest.approx(node.series['fused_theta'][0])

    def test_zero_cal_captures_the_most_recent_raw_mag_and_quad_samples(self):
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))  # raw raw_mag=359.0, raw_quad=1234.0
        LiveKfPlotNode._on_zero_cal(node, None)
        assert node._mag_zero_ref == pytest.approx(359.0)
        assert node._quad_zero_ref == pytest.approx(1234.0)

    def test_raw_mag_and_quad_read_zero_right_after_a_zero_cal_at_the_same_position(self):
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        LiveKfPlotNode._on_zero_cal(node, None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))  # wheel hasn't moved
        assert node.series['raw_mag'][-1] == pytest.approx(0.0)
        assert node.series['raw_quad'][-1] == pytest.approx(0.0)

    def test_raw_mag_tracks_relative_motion_after_a_zero_cal(self):
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))  # raw raw_mag = 359.0
        LiveKfPlotNode._on_zero_cal(node, None)
        moved = list(_SAMPLE_DATA)
        moved[IDX_RAW_MAG] = 369.0  # wheel turned +10 deg from the zero-cal position
        LiveKfPlotNode._on_state(node, _FakeMsg(moved))
        assert node.series['raw_mag'][-1] == pytest.approx(10.0)

    def test_raw_quad_tracks_relative_motion_after_a_zero_cal(self):
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))  # raw raw_quad = 1234.0
        LiveKfPlotNode._on_zero_cal(node, None)
        moved = list(_SAMPLE_DATA)
        moved[IDX_RAW_QUAD] = 1244.0  # wheel turned +10 deg from the zero-cal position
        LiveKfPlotNode._on_state(node, _FakeMsg(moved))
        assert node.series['raw_quad'][-1] == pytest.approx(10.0)

    def test_mag_and_quad_zero_references_are_independent(self):
        # moving only the mag reading before a zero-cal must not disturb
        # quad's own zero reference, and vice versa - they're tracked
        # as two separate offsets, not a single shared one.
        node = _make_fake_plot_node(log_file=None)
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        LiveKfPlotNode._on_zero_cal(node, None)
        assert node._mag_zero_ref == pytest.approx(359.0)
        assert node._quad_zero_ref == pytest.approx(1234.0)


class TestLazyInitNanGuard:
    """BUG FIX (found 2026-12-10, later still): wheel_teleop_node.py
    inits fused_theta_deg_raw to float('nan') until its OWN first
    /can/fused_data sample arrives - which can be several seconds after
    boot now that CAN_Send_FusedData() deliberately withholds FUSED_DATA
    during cal_state==CAL_IDLE (mobility_peripherals.c). A dashboard
    that starts, or that gets its first /wheel_kf_state sample, during
    that window would otherwise lazy-derive its zero-ref from a NaN
    fused_theta_deg_raw and poison _mag_zero_ref/_quad_zero_ref to NaN
    PERMANENTLY (the `is None` check alone doesn't catch an
    already-derived-but-NaN value) - raw_mag/raw_quad would then never
    plot again for the rest of the run."""

    def test_nan_fused_theta_does_not_poison_the_zero_ref(self):
        node = _make_fake_plot_node(log_file=None)
        bad_sample = list(_SAMPLE_DATA)
        bad_sample[IDX_FUSED_THETA_RAW] = float('nan')
        LiveKfPlotNode._on_state(node, _FakeMsg(bad_sample))
        assert node._mag_zero_ref is None
        assert node._quad_zero_ref is None

    def test_nan_sample_still_plots_something_not_nan(self):
        # falls back to an unzeroed (0.0 offset) reading for this one
        # sample, rather than crashing or plotting NaN.
        node = _make_fake_plot_node(log_file=None)
        bad_sample = list(_SAMPLE_DATA)
        bad_sample[IDX_FUSED_THETA_RAW] = float('nan')
        LiveKfPlotNode._on_state(node, _FakeMsg(bad_sample))
        assert not math.isnan(node.series['raw_mag'][0])
        assert not math.isnan(node.series['raw_quad'][0])

    def test_a_later_valid_sample_still_lazy_inits_normally(self):
        node = _make_fake_plot_node(log_file=None)
        bad_sample = list(_SAMPLE_DATA)
        bad_sample[IDX_FUSED_THETA_RAW] = float('nan')
        LiveKfPlotNode._on_state(node, _FakeMsg(bad_sample))  # poisoned attempt - should no-op
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))  # first valid sample
        assert node._mag_zero_ref == pytest.approx(178.0)  # 359.0 - 181.0
        assert node._quad_zero_ref == pytest.approx(1053.0)  # 1234.0 - 181.0
        assert node.series['raw_mag'][-1] == pytest.approx(node.series['fused_theta'][-1])


class TestZeroRefStalenessReset:
    """BUG FIX (2026-12-10/autocal_kf_test_F411_final, from an independent
    Claude session's diagnosis - see track.md): if /wheel_kf_state goes
    quiet for a while (an STM reset) and this dashboard keeps running
    across it, the frozen _mag_zero_ref/_quad_zero_ref would otherwise
    silently keep using whatever they were derived from BEFORE the
    reset - stale relative to the firmware's own zero after rebooting.
    _on_state() now resets them to None on a >1s gap, forcing a fresh
    lazy-init on the next sample."""

    def test_short_gap_does_not_reset_the_zero_ref(self, monkeypatch):
        import time as time_module
        node = _make_fake_plot_node(log_file=None)
        t = [1000.0]
        monkeypatch.setattr(time_module, 'monotonic', lambda: t[0])
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        assert node._mag_zero_ref == pytest.approx(178.0)
        t[0] += 0.05  # 50ms - a normal tick, well under the 1s threshold
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        assert node._mag_zero_ref == pytest.approx(178.0)  # unchanged

    def test_long_gap_resets_the_zero_ref_to_none_then_relazy_inits(self, monkeypatch):
        import time as time_module
        node = _make_fake_plot_node(log_file=None)
        t = [1000.0]
        monkeypatch.setattr(time_module, 'monotonic', lambda: t[0])
        LiveKfPlotNode._on_state(node, _FakeMsg(_SAMPLE_DATA))
        assert node._mag_zero_ref == pytest.approx(178.0)
        t[0] += 5.0  # 5s gap - plausibly an STM reset
        moved = list(_SAMPLE_DATA)
        moved[IDX_RAW_MAG] = 100.0  # the firmware's own zero may differ after reboot
        moved[IDX_FUSED_THETA_RAW] = 20.0
        moved[5] = 20.0  # fused_theta_deg_corrected (no harmonics correction in this fixture)
        LiveKfPlotNode._on_state(node, _FakeMsg(moved))
        # re-derived fresh from THIS sample (100.0 - 20.0 = 80.0), not stuck at the old 178.0
        assert node._mag_zero_ref == pytest.approx(80.0)
        assert node.series['raw_mag'][-1] == pytest.approx(node.series['fused_theta'][-1])
