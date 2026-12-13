"""Check the goal geometry and incomplete telemetry cases used in reports."""

from goalkeeper_evaluation.scoring import FULL_CROSSING_X_M, score_shot, SCORING_WINDOW_NS
import pytest


KICK_NS = 25_000_000_000


def _poses(times, x, y=0.0, z=1.0):
    return [(KICK_NS + int(t * 1_000_000_000), x, y, z) for t in times]


def _coverage(x):
    return _poses((n / 100 for n in range(231)), x)


def test_interpolated_position_determines_goal():
    samples = _poses([0.59], 10.00, 3.60) + _poses([0.61], 10.22, 3.20)
    result = score_shot(samples, KICK_NS, 0.6)

    assert result['outcome'] == 'goal'
    assert result['crossing_x'] == FULL_CROSSING_X_M
    assert result['crossing_time_ns'] == KICK_NS + 600_000_000
    assert result['crossing_y'] == pytest.approx(3.40)


@pytest.mark.parametrize(('y', 'z'), [(3.50, 1.0), (0.0, 2.28)])
def test_center_crossing_outside_clear_opening_is_not_a_goal(y, z):
    samples = _poses((n / 100 for n in range(60)), 10.00, y, z)
    samples += _poses((n / 100 for n in range(60, 231)), 10.22, y, z)
    result = score_shot(samples, KICK_NS, 0.6)

    assert result['outcome'] == 'saved'
    assert result['reason'] == 'outside_goal_opening'
    assert result['crossing_y'] == y
    assert result['crossing_z'] == z


def test_ball_that_stops_on_line_does_not_fully_cross():
    result = score_shot(_coverage(10.02), KICK_NS, 0.6)

    assert result['outcome'] == 'saved'
    assert result['crossing_time_ns'] is None


def test_missing_crossing_samples_and_incomplete_window_are_unscored():
    samples = _poses((n / 100 for n in range(57)), 10.00)
    samples += _poses((n / 100 for n in range(64, 231)), 10.22)

    assert score_shot(samples, KICK_NS, 0.6)['reason'] == 'pose_gap_at_crossing'
    result = score_shot(_coverage(8.0)[:-20], KICK_NS, 0.6)
    assert result['outcome'] == 'unscored'
    assert result['reason'] == 'incomplete_pose_coverage'


def test_post_window_crossing_does_not_score():
    samples = _coverage(10.0)
    samples.append((KICK_NS + SCORING_WINDOW_NS + 10_000_000, 10.22, 0.0, 1.0))
    result = score_shot(samples, KICK_NS, 0.6)

    assert result['outcome'] == 'saved'
    assert result['crossing_time_ns'] is None
