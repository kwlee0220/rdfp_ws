"""정지 구간 잘라내기(`still_trim`) 시험 — ROS · DB 없이 돈다."""

from __future__ import annotations

import numpy as np
import pytest

from rdfp.dataset.export.still_trim import StillTrim, TimeWarp, find_cuts, still_intervals


def _series(t, still_from, still_to):
    """``still_from`` ~ ``still_to`` 에만 멈추는 팔 — 그 밖에서는 0.5 rad/s 로 움직인다."""
    pos = np.where(t < still_from, t, np.where(t < still_to, still_from, t - (still_to - still_from)))
    return np.stack([pos * 0.5, pos * 0.5], axis=1)


T = np.round(np.arange(0.0, 5.0, 0.1), 6)


def test_still_interval_in_the_middle_is_cut_after_the_kept_head():
    arm = _series(T, 1.0, 3.0)
    cuts = find_cuts(T, arm, arm, np.full(len(T), 0.04), ['open'] * len(T),
                     StillTrim(keep_sec=0.25))
    assert cuts == [(pytest.approx(1.25), pytest.approx(3.0))]


def test_still_reaching_the_episode_end_is_kept():
    arm = _series(T, 4.0, 99.0)
    assert find_cuts(T, arm, arm, np.full(len(T), 0.04), ['open'] * len(T), StillTrim()) == []
    assert still_intervals(T, np.ones(len(T) - 1, dtype=bool)) == []


def test_closing_gripper_is_not_still():
    """팔이 서 있어도 그리퍼가 닫히는 동안은 쥐는 동작이다 — 자르지 않는다."""
    arm = _series(T, 1.0, 3.0)
    width = np.where(T < 1.0, 0.08, np.maximum(0.08 - (T - 1.0) * 0.04, 0.0))
    cuts = find_cuts(T, arm, arm, width, ['open'] * len(T), StillTrim(keep_sec=0.25))
    assert cuts == []


def test_gripper_command_change_splits_the_still():
    arm = _series(T, 1.0, 3.0)
    goal = ['open' if t < 2.0 else 'close' for t in T]
    cuts = find_cuts(T, arm, arm, np.full(len(T), 0.04), goal, StillTrim(keep_sec=0.25))
    # 1.9→2.0 간격에서 명령이 바뀌어 정지가 둘로 나뉜다.
    assert [(round(a, 2), round(b, 2)) for a, b in cuts] == [(1.25, 1.9), (2.25, 3.0)]


def test_moving_label_is_not_still_even_if_the_arm_has_not_started():
    """다음 연산의 계획이 관측보다 먼저 움직이면 그 첫머리는 남긴다."""
    arm = _series(T, 1.0, 3.0)
    label = _series(T, 1.0, 2.5)
    cuts = find_cuts(T, arm, label, np.full(len(T), 0.04), ['open'] * len(T),
                     StillTrim(keep_sec=0.25))
    assert [(round(a, 2), round(b, 2)) for a, b in cuts] == [(1.25, 2.5)]


def test_nan_width_does_not_break_the_still():
    arm = _series(T, 1.0, 3.0)
    cuts = find_cuts(T, arm, arm, np.full(len(T), np.nan), ['open'] * len(T),
                     StillTrim(keep_sec=0.25))
    assert len(cuts) == 1


def test_time_warp_drops_the_cut_and_skips_over_it():
    w = TimeWarp([(1.25, 3.0), (4.0, 4.5)])
    assert w.removed_sec == pytest.approx(2.25)
    keep = w.keep(T)
    assert not keep[(T > 1.25) & (T <= 3.0)].any()
    assert keep[T <= 1.2].all() and keep[(T > 3.0) & (T <= 4.0)].all()
    # 접힌 점 앞은 그대로, 뒤는 지운 길이만큼 밀린다.
    assert w.expand(w.compress(1.2)) == pytest.approx(1.2)
    assert w.expand(w.compress(1.2) + 0.1) == pytest.approx(3.05)
    assert w.expand(w.compress(3.5) + 0.6) == pytest.approx(4.6)
    for t in (0.0, 0.7, 3.1, 3.9, 4.6):
        assert w.expand(w.compress(t)) == pytest.approx(t)


def test_targets_of_the_row_before_a_still_point_at_the_next_motion():
    w = TimeWarp([(1.25, 3.0)])
    tg = w.targets(np.array([1.2, 3.1]), k=3, delta=0.1, step=0.1)
    np.testing.assert_allclose(tg[0], [3.05, 3.15, 3.25])
    np.testing.assert_allclose(tg[1], [3.2, 3.3, 3.4])


def test_no_cut_means_regular_targets():
    tg = TimeWarp([]).targets(np.array([0.0, 0.5]), k=2, delta=0.1, step=0.1)
    np.testing.assert_allclose(tg, [[0.1, 0.2], [0.6, 0.7]])


@pytest.mark.parametrize('kw', [{'speed': 0}, {'keep_sec': -1}, {'width_speed': 0}])
def test_bad_settings_are_rejected(kw):
    with pytest.raises(ValueError):
        StillTrim(**kw)
