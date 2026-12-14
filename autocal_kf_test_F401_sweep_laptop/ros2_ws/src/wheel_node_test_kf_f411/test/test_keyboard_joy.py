"""
Offline tests for keyboard_joy.py's pure logic - _key_to_axis() (the
key -> commanded-axis-value mapping) and _decode_escape_sequence()
(arrow-key escape decoding). Both are deliberately pure/stateless so
they're testable without a real terminal - same split this package
uses elsewhere (e.g. wheel_teleop_node.py's _to_pwm_bytes()): test the
logic, leave the raw-terminal-mode I/O around it as a thin,
not-independently-tested wrapper.
"""
import pytest

from wheel_node_test_kf_f411.keyboard_joy import (
    _decode_escape_sequence, _key_to_axis,
)


class TestDecodeEscapeSequence:

    def test_left_arrow(self):
        assert _decode_escape_sequence('[D') == 'LEFT'

    def test_right_arrow(self):
        assert _decode_escape_sequence('[C') == 'RIGHT'

    def test_unrecognized_sequence_is_none(self):
        assert _decode_escape_sequence('[A') is None
        assert _decode_escape_sequence('[B') is None
        assert _decode_escape_sequence('xx') is None


class TestKeyToAxis:

    def test_a_sets_negative_one(self):
        assert _key_to_axis('a', current=0.3) == pytest.approx(-1.0)

    def test_left_arrow_sets_negative_one(self):
        assert _key_to_axis('LEFT', current=0.3) == pytest.approx(-1.0)

    def test_d_sets_positive_one(self):
        assert _key_to_axis('d', current=-0.3) == pytest.approx(1.0)

    def test_right_arrow_sets_positive_one(self):
        assert _key_to_axis('RIGHT', current=-0.3) == pytest.approx(1.0)

    def test_s_stops(self):
        assert _key_to_axis('s', current=1.0) == pytest.approx(0.0)

    def test_space_stops(self):
        assert _key_to_axis(' ', current=-1.0) == pytest.approx(0.0)

    def test_unrecognized_key_leaves_current_value_unchanged(self):
        assert _key_to_axis('x', current=0.42) == pytest.approx(0.42)
        assert _key_to_axis(None, current=0.42) == pytest.approx(0.42)

    def test_held_value_persists_across_unrelated_keys(self):
        # mirrors the node's own loop: a held value keeps being
        # commanded until the NEXT recognized key changes it.
        value = 0.0
        value = _key_to_axis('d', value)
        assert value == pytest.approx(1.0)
        value = _key_to_axis('x', value)  # unrelated key - no change
        assert value == pytest.approx(1.0)
        value = _key_to_axis('s', value)
        assert value == pytest.approx(0.0)
