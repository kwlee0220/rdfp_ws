"""어댑터(P2) 순수 계산 시험 — ROS 없이 돈다."""
from __future__ import annotations

import os

import pytest

from robot_control.target_adapter.core import (AdapterError, CommandMemory, JointLimit,
                                               adapt_targets, central_velocities,
                                               load_joint_limits, select_positions)

ARM = [f'panda_joint{i}' for i in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
LIMITS_FILE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'config',
                           'panda_real_joint_limits.yaml')


@pytest.fixture
def limits():
    return load_joint_limits(LIMITS_FILE, ARM)


def _adapt(times, positions, limits, *, now=10.0, reference=READY, **kw):
    kw.setdefault('velocity_scale', 0.5)
    return adapt_targets(times, positions, now=now, reference=reference, limits=limits,
                         joint_names=ARM, **kw)


def _shift(q, joint, delta):
    out = list(q)
    out[joint] += delta
    return out


# ----- 한계 파일 ---------------------------------------------------------------

def test_load_shipped_limits(limits):
    assert len(limits) == 7
    j4, j6 = limits[3], limits[5]
    assert (j4.lower, j4.upper) == (-3.0718, -0.0698)
    assert j6.lower == -0.0175
    assert j6.max_velocity == 2.61


def test_load_rejects_unknown_joint():
    with pytest.raises(AdapterError, match='panda_finger_joint9'):
        load_joint_limits(LIMITS_FILE, ['panda_finger_joint9'])


def test_load_rejects_joint_without_position_limits():
    # 손가락 관절에는 위치 한계가 없다 — 한계 없이 도는 것을 막는다
    with pytest.raises(AdapterError, match='lacks'):
        load_joint_limits(LIMITS_FILE, ['panda_finger_joint1'])


def test_select_positions_reorders_and_ignores_extra():
    names = ['panda_finger_joint1'] + list(reversed(ARM))
    values = [0.04] + list(reversed(READY))
    assert select_positions(names, values, ARM) == READY


def test_select_positions_missing_joint():
    with pytest.raises(AdapterError, match='panda_joint7'):
        select_positions(ARM[:6], READY[:6], ARM)


# ----- 변환 --------------------------------------------------------------------

def test_relative_times_from_absolute(limits):
    times = [10.1, 10.2, 10.3]
    pts = [_shift(READY, 0, 0.01 * (k + 1)) for k in range(3)]
    r = _adapt(times, pts, limits, now=10.04)
    assert r.times == pytest.approx([0.06, 0.16, 0.26])
    assert r.absolute_times == times
    assert r.positions == pts
    assert (r.dropped_past, r.clamped, r.truncated, r.reason) == (0, 0, 0, None)


def test_past_points_dropped_not_clamped_to_zero(limits):
    times = [9.9, 10.0, 10.01, 10.1]
    pts = [READY] * 4
    r = _adapt(times, pts, limits, now=10.0, min_lead=0.02)
    # 9.9 · 10.0 은 지났고 10.01 은 min_lead 안이다 — 0 으로 잘라 보내면 계단 명령이다
    assert r.dropped_past == 3
    assert r.times == pytest.approx([0.1])


def test_all_past_gives_empty(limits):
    r = _adapt([9.0, 9.5], [READY, READY], limits, now=10.0)
    assert r.empty and r.dropped_past == 2


def test_clamp_to_limits_with_margin(limits):
    # joint6 하한(-0.0175) 아래 — 손목 특이점 쪽으로 넘어가지 않게 여유 안으로 끌어올린다
    reference = _shift(READY, 5, -1.571 + 0.0)   # joint6 = 0.0
    bad = _shift(reference, 5, -0.03)            # -0.03 < -0.0175
    r = _adapt([10.1], [bad], limits, reference=reference, margin=0.02)
    assert r.clamped == 1
    assert r.positions[0][5] == pytest.approx(-0.0175 + 0.02)


def test_velocity_violation_cuts_from_that_point(limits):
    # joint1 한계 2.175 rad/s × 0.5 = 1.0875 → 100 ms 에 0.10875 rad 까지
    pts = [_shift(READY, 0, 0.05), _shift(READY, 0, 0.10), _shift(READY, 0, 0.40),
           _shift(READY, 0, 0.45)]
    r = _adapt([10.1, 10.2, 10.3, 10.4], pts, limits)
    assert len(r.times) == 2
    assert r.truncated == 2
    assert 'panda_joint1' in r.reason


def test_first_point_violation_rejects_all(limits):
    r = _adapt([10.1, 10.2], [_shift(READY, 1, 0.5), _shift(READY, 1, 0.5)], limits)
    assert r.empty and r.truncated == 2


def test_first_point_checked_against_reference_and_its_lead(limits):
    # 남은 시간이 짧으면 같은 거리라도 더 빠른 속도가 필요하다 — 첫 점은 now 기준이다
    q = _shift(READY, 0, 0.05)
    assert not _adapt([10.1], [q], limits, now=10.0).empty        # 0.5 rad/s
    r = _adapt([10.1], [q], limits, now=10.06)                    # 1.25 rad/s > 1.0875
    assert r.empty and 'panda_joint1' in r.reason


def test_truncated_count_with_dropped_points(limits):
    pts = [READY, READY, _shift(READY, 0, 1.0), READY]
    r = _adapt([9.9, 10.1, 10.2, 10.3], pts, limits)
    assert r.dropped_past == 1
    assert len(r.times) == 1
    assert r.truncated == 2


def test_non_increasing_times_rejected(limits):
    with pytest.raises(AdapterError, match='increase'):
        _adapt([10.2, 10.1], [READY, READY], limits)


def test_point_length_mismatch_rejected(limits):
    with pytest.raises(AdapterError):
        _adapt([10.1], [READY[:6]], limits)


def test_scale_must_be_positive(limits):
    with pytest.raises(AdapterError):
        _adapt([10.1], [READY], limits, velocity_scale=0.0)


# ----- 명령 기억 ----------------------------------------------------------------

def test_memory_interpolates_and_holds_ends():
    m = CommandMemory()
    assert m.empty
    m.record(1.0, [0.0], [1.1, 1.3], [[1.0], [3.0]])
    assert m.position_at(0.5) == [0.0]
    assert m.position_at(1.05) == pytest.approx([0.5])
    assert m.position_at(1.2) == pytest.approx([2.0])
    assert m.position_at(9.0) == [3.0]          # 끝 뒤 — JTC 가 마지막 점에 선다
    m.clear()
    with pytest.raises(AdapterError):
        m.position_at(1.0)


# ----- 속도 --------------------------------------------------------------------

def test_central_velocities():
    v = central_velocities([0.1, 0.2, 0.3], [[1.0], [2.0], [3.0]], [0.0])
    assert v[0] == pytest.approx([10.0])        # (2 − 0) / 0.2
    assert v[1] == pytest.approx([10.0])        # (3 − 1) / 0.2
    assert v[2] == [0.0]                        # 끝 — 다음 메시지가 없으면 선다
    assert central_velocities([], [], [0.0]) == []


def test_joint_limit_is_frozen():
    lim = JointLimit(-1.0, 1.0, 2.0)
    with pytest.raises(Exception):
        lim.lower = 0.0
