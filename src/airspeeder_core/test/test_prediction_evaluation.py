"""Regression checks for future-time alignment and reported position error."""

import math

from airspeeder_core.prediction_evaluation import ErrorStats, Matcher, Match, NS, Prediction


def test_future_position_is_used():
    matcher = Matcher()
    matcher.add_prediction(Prediction(0, NS, (2, 0, 20)))
    assert matcher.add_state(0, (0, 0, 20)) == ([], [])
    matched, dropped = matcher.add_state(NS, (2, 0, 20))
    assert not dropped
    assert matched[0].error == (0, 0, 0)


def test_interpolation_and_delayed_prediction():
    matcher = Matcher()
    matcher.add_state(0, (0, 0, 20))
    matcher.add_state(NS // 10, (.2, 0, 20))
    matched, dropped = matcher.add_prediction(Prediction(0, NS // 20, (.1, 0, 20)))
    assert not dropped
    assert matched[0].alpha == .5
    assert matched[0].error == (0, 0, 0)
    assert matched[0].left_ns == 0
    assert matched[0].right_ns == NS // 10


def test_large_gap_is_unmatched():
    matcher = Matcher()
    matcher.add_state(0, (0, 0, 20))
    matcher.add_prediction(Prediction(0, NS // 2, (1, 0, 20)))
    matched, dropped = matcher.add_state(NS, (2, 0, 20))
    assert not matched
    assert dropped[0][1] == 'state_gap_too_large'


def test_no_extrapolation_and_explicit_timeout():
    matcher = Matcher()
    matcher.add_state(0, (0, 0, 20))
    matcher.add_prediction(Prediction(0, NS, (2, 0, 20)))
    assert not matcher.expire(NS, NS // 2)
    assert matcher.expire(2 * NS, NS // 2)[0][1] == 'future_state_timeout'


def test_duplicate_points_are_not_counted_twice():
    matcher = Matcher()
    prediction = Prediction(0, NS, (2, 0, 20))
    matcher.add_prediction(prediction)
    matcher.add_prediction(prediction)
    assert len(matcher.pending) == 1
    assert matcher.duplicate_points == 1


def test_known_acceleration_error_and_euclidean_rmse():
    matcher = Matcher()
    # At t=2 the position is zero and the speed is 2m/s. At t=5 the
    # CA position with a=.5m/s^2 is 2*3 + .5*.5*3^2 = 8.25m.
    matcher.add_prediction(Prediction(2 * NS, 3 * NS, (6, 0, 20)))
    matched, _ = matcher.add_state(5 * NS, (8.25, 0, 20))
    assert matched[0].error == (-2.25, 0, 0)
    stats = ErrorStats()
    stats.add(matched[0])
    assert stats.metrics()['rmse_position_m'] == 2.25
    stats.add(Match(Prediction(0, NS, (3, 4, 0)), (0, 0, 0), NS, NS, 0))
    assert math.isclose(stats.metrics()['rmse_position_m'], math.sqrt((2.25**2 + 25) / 2))
    assert stats.metrics()['max_position_error_m'] == 5


def test_integer_nanosecond_target():
    source = 1_791_396_222_000_000_001
    matcher = Matcher()
    matcher.add_prediction(Prediction(source, 500_000_000, (1, 2, 3)))
    matched, _ = matcher.add_state(source + 500_000_000, (1, 2, 3))
    assert matched[0].left_ns == source + 500_000_000
    assert matched[0].error == (0, 0, 0)


def test_shutdown_marks_unfinished_targets():
    matcher = Matcher()
    matcher.add_prediction(Prediction(0, NS, (2, 0, 20)))
    assert matcher.abandon('shutdown_before_future_state')[0][1] == 'shutdown_before_future_state'
    assert not matcher.pending
