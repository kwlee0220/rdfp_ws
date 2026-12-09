"""시작 차트 종료 판정 — 끝나기 전에 "끝났다"고 하면 다음 명령이 차트를 끊는다.

차트가 끊기면 팔이 중간 자세에 남고, 그 뒤의 리셋 확인이나 수집이 엉뚱한 자세에서
시작한다. 반대로 끝났는데 안 끝났다고 하면 리셋이 타임아웃으로 실패한다.
"""

from __future__ import annotations

import os

import pytest

from robot_control.functionbay import chart_wait
from robot_control.functionbay.chart_wait import ChartWatcher

FINAL = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
REAL_DATABASE = '/mnt/d/MMR-Build_261002/MMR_Database'


def _feed(watcher, start, end, arm, gripper=(0.0,), rate=50.0):
    t = start
    while t <= end + 1e-9:
        watcher.add_arm(t, arm(t) if callable(arm) else arm)
        watcher.add_gripper(t, gripper)
        t += 1.0 / rate


def test_not_done_before_a_full_still_window():
    """멈춘 지 1 s 만에 끝이라고 하지 않는다 (2026-10-01 첫 실행이 1.3 s 에 통과했다)."""
    w = ChartWatcher(4.0, FINAL, began=0.0)
    _feed(w, 0.0, 1.0, FINAL)

    assert w.done(1.0)[0] is False


def test_done_when_still_at_the_end_pose():
    w = ChartWatcher(4.0, FINAL, began=0.0)
    _feed(w, 0.0, 3.5, FINAL)

    finished, why = w.done(3.5)
    assert finished and 'end pose' in why


def test_moving_arm_is_not_done():
    w = ChartWatcher(4.0, FINAL, began=0.0)
    _feed(w, 0.0, 5.0, lambda t: [q + 0.01 * t for q in FINAL])

    assert w.done(5.0)[0] is False


def test_still_elsewhere_counts_only_after_the_chart_length():
    """토픽 명령으로 차트가 끊겨 끝 자세에 못 온 경우 — 차트 길이가 지나야 끝으로 본다."""
    elsewhere = [q + 0.2 for q in FINAL]
    w = ChartWatcher(4.0, FINAL, began=0.0)
    _feed(w, 0.0, 3.5, elsewhere)
    assert w.done(3.5)[0] is False

    _feed(w, 3.52, 4.5, elsewhere)
    assert w.done(4.5)[0] is True


def test_reports_before_the_start_are_ignored():
    """stop 상태의 멈춤을 차트의 끝으로 읽으면 안 된다."""
    w = ChartWatcher(4.0, FINAL, began=10.0)
    _feed(w, 0.0, 9.9, FINAL)

    assert not w.arm and w.done(10.0)[0] is False


def test_a_reporting_gap_is_not_stillness():
    """수신이 끊긴 동안(체크리스트 A-17)은 멈춤으로 세지 않는다."""
    w = ChartWatcher(4.0, FINAL, began=0.0)
    _feed(w, 0.0, 3.5, FINAL, rate=5.0)

    assert w.done(3.5)[0] is False


def test_the_gripper_must_be_still_too():
    w = ChartWatcher(4.0, FINAL, began=0.0)
    t = 0.0
    while t <= 3.5:
        w.add_arm(t, FINAL)
        w.add_gripper(t, (0.1 * t,))
        t += 0.02

    assert w.done(3.5)[0] is False


@pytest.mark.skipif(not os.path.isdir(os.path.join(REAL_DATABASE, 'Database')),
                    reason='simulator build is not mounted')
def test_the_installed_start_chart_parses():
    """설치한 시작 차트(`rdfp_ready_t1`, 4 s)를 읽는다 — 형식이 바뀌면 여기서 드러난다."""
    name, length, final = chart_wait.chart_of(REAL_DATABASE, 't1')

    assert name and length > 0 and len(final) == 7
