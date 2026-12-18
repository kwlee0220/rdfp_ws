"""실행 중 멈춤의 레이블 가림 (2026-12-18).

펑션베이 peg 수집에서 WSL 전체가 약 2.4 s 멈춘 순간이 이동 한가운데 걸리면, 수집 스트리머는 남은
궤적을 늦게 이어 보내고 관절-계획 레이블은 예정대로 앞서 가서 0.27~0.29 rad 어긋났다.
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from rdfp.dataset.export.stall_mask import (MASK_RULE, STALL_DELAY_SEC, find_stalls,
                                            mask_stalls)


def _op(t0: float, end: float, event_t, op_id: str = 'op', result: str = 'succeeded'):
    return SimpleNamespace(t0=t0, end=end, event_t=event_t, operation_id=op_id, result=result)


def _frames(t0: float, t1: float, gap=None) -> list:
    """0.1 s 간격 프레임. ``gap=(a, b)`` 면 그 사이 프레임이 없다(카메라도 멈췄다)."""
    t = np.arange(t0, t1, 0.1)
    if gap is not None:
        t = t[(t <= gap[0]) | (t >= gap[1])]
    return t.tolist()


def test_an_on_time_event_is_not_a_stall() -> None:
    ops = [_op(10.0, 15.0, 15.004)]
    assert find_stalls(ops, _frames(9, 20)) == ()


def test_a_late_event_masks_from_the_camera_gap_to_the_event() -> None:
    """에피소드 56 의 모양 — 연산 중 카메라 공백, 이벤트가 2.4 s 늦다."""
    ops = [_op(28.1, 33.8, 36.2, 'move')]
    (stall,) = find_stalls(ops, _frames(20, 40, gap=(29.25, 31.85)))
    assert stall.gap_found
    assert abs(stall.start - 29.2) < 0.06            # 공백 앞 프레임
    assert stall.end == 36.2
    assert abs(stall.delay_sec - 2.4) < 1e-9


def test_without_a_camera_gap_the_whole_operation_is_masked() -> None:
    (stall,) = find_stalls([_op(5.0, 8.0, 9.0)], _frames(0, 12))
    assert not stall.gap_found
    assert stall.start == 5.0 and stall.end == 9.0


def test_a_gap_outside_the_operation_does_not_move_the_start() -> None:
    (stall,) = find_stalls([_op(5.0, 8.0, 9.0)], _frames(0, 12, gap=(1.0, 3.0)))
    assert not stall.gap_found and stall.start == 5.0


def test_operations_without_an_event_or_failed_are_not_judged() -> None:
    ops = [_op(1.0, 2.0, None), _op(3.0, 4.0, 9.0, result='failed')]
    assert find_stalls(ops, _frames(0, 12)) == ()


def test_threshold_is_exclusive() -> None:
    assert find_stalls([_op(1.0, 2.0, 2.0 + STALL_DELAY_SEC)], _frames(0, 5)) == ()


def test_elements_whose_target_falls_in_the_window_are_masked() -> None:
    t = np.arange(0.0, 3.0, 0.1)
    pad = np.zeros((len(t), 4), dtype=bool)
    (stall,) = find_stalls([_op(1.0, 1.5, 2.0)], t.tolist())
    result = mask_stalls(pad, t, delta=0.1, step=0.1, stalls=[stall])
    taus = t[:, None] + 0.1 + np.arange(4)[None, :] * 0.1
    expected = (taus >= 1.0 - 1e-9) & (taus < 2.0 - 1e-9)
    assert (pad == expected).all()
    assert result.masked_elements == int(expected.sum())
    assert result.first_step_masked.tolist() == expected[:, 0].tolist()
    d = result.to_dict()
    assert d['operations'] == 1 and d['delays_sec'] == [0.5]


def test_mask_rule_names_the_window() -> None:
    assert MASK_RULE['window'] == 'stall_start_to_event'
    assert MASK_RULE['delay_threshold_sec'] == STALL_DELAY_SEC
