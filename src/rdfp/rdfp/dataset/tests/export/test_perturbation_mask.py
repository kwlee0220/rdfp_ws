"""바로잡기 시연의 레이블 가림 — 순수 계산 (ROS · DB 없음).

**가장 중요한 성질: P 와 C 사이 공백이 가려진다.** P 의 실행 구간만 가리는 구현도 다른
시험은 전부 통과한다 — 그러면 공백 동안 레이블이 빗나간 자세에 머물러 "빗나간 자리에
머물러라"를 가르친다(`stack_v1` 실측 공백 중앙값 1.00 s).
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from rdfp.dataset.export.perturbation_mask import (
    MASK_RULE, Perturbation, UnsupportedPerturbation, apply_mask, mask_episode, mask_windows, parse)


def _op(op_id: str, t0: float, end: float) -> SimpleNamespace:
    return SimpleNamespace(operation_id=op_id, t0=t0, end=end)


# above(0~3) → P(4~5, 공백 5~6) → C(6~7) → grasp(8~10)
OPS = [_op('above', 0.0, 3.0), _op('P', 4.0, 5.0), _op('C', 6.0, 7.0), _op('grasp', 8.0, 10.0)]


# ----- metadata 읽기 --------------------------------------------------------

def test_missing_key_means_no_perturbation() -> None:
    assert parse({'seed': 1}) is None
    assert parse({}) is None


def test_reads_the_masked_ids_and_completeness() -> None:
    got = parse({'perturbation': {'version': 1, 'masked_operations': ['a', 'b'],
                                  'complete': False}})
    assert got == Perturbation(masked_operations=('a', 'b'), complete=False)


@pytest.mark.parametrize('body', [{'version': 2, 'masked_operations': []},
                                  {'masked_operations': []},
                                  {'version': 1, 'masked_operations': 'P'},
                                  {'version': 1, 'masked_operations': ['']},
                                  'P'])
def test_unreadable_perturbation_is_refused(body) -> None:
    """모르는 버전 · 모양을 조용히 넘기면 가려야 할 동작이 학습된다."""
    with pytest.raises(UnsupportedPerturbation):
        parse({'perturbation': body})


# ----- 구간 -----------------------------------------------------------------

def test_window_runs_from_p_start_to_the_next_operation_start() -> None:
    windows, unmatched = mask_windows(['P'], OPS)
    assert windows == [(4.0, 6.0)]           # P 의 끝(5.0)이 아니라 C 의 시작(6.0)까지
    assert unmatched == ()


def test_operations_need_not_arrive_sorted() -> None:
    windows, _ = mask_windows(['P'], list(reversed(OPS)))
    assert windows == [(4.0, 6.0)]


def test_unknown_id_and_last_operation_are_unmatched() -> None:
    _, unmatched = mask_windows(['nope', 'grasp'], OPS)
    assert unmatched == ('nope', 'grasp')    # grasp 뒤에는 다음 연산이 없어 구간을 닫을 수 없다


# ----- 원소 가림 -------------------------------------------------------------

def _grid(t: list, k: int = 4) -> np.ndarray:
    return np.zeros((len(t), k), dtype=bool), np.asarray(t, dtype=np.float64)


def test_elements_whose_target_falls_in_the_window_are_masked() -> None:
    pad, t = _grid([3.0, 4.5, 5.5, 6.0])
    count, first = apply_mask(pad, t, delta=0.1, step=0.5, windows=[(4.0, 6.0)])
    # τ_j = t + 0.1 + 0.5 j
    assert pad[0].tolist() == [False, False, True, True]    # 3.1 3.6 | 4.1 4.6
    assert pad[1].tolist() == [True, True, True, False]     # 4.6 5.1 5.6 | 6.1
    assert pad[2].tolist() == [True, False, False, False]   # 5.6 | 6.1 ...
    assert not pad[3].any()                                 # 6.1 부터 — C 이후
    assert count == 2 + 3 + 1
    assert first.tolist() == [False, True, True, False]


def test_gap_between_p_and_c_is_masked() -> None:
    """P 가 끝난 뒤(5.0~6.0) 목표가 공백에 떨어지는 원소도 가린다."""
    pad, t = _grid([5.2])
    apply_mask(pad, t, delta=0.1, step=0.2, windows=mask_windows(['P'], OPS)[0])
    assert pad[0].tolist() == [True, True, True, True]      # 5.3 5.5 5.7 5.9 — 전부 공백


def test_next_operation_start_is_not_masked() -> None:
    pad, t = _grid([5.9], k=1)
    apply_mask(pad, t, delta=0.1, step=0.1, windows=[(4.0, 6.0)])
    assert not pad[0, 0]                                    # τ = 6.0 은 C 의 시작


def test_existing_padding_is_kept_and_not_counted() -> None:
    """에피소드 끝 뒤의 원래 패딩은 그대로 두고, 새로 가린 것만 센다."""
    pad, t = _grid([4.0])
    pad[0, 3] = True
    count, _ = apply_mask(pad, t, delta=0.0, step=0.5, windows=[(4.0, 6.0)])
    assert pad[0].all()
    assert count == 3


def test_mask_episode_reports_what_it_did() -> None:
    pad, t = _grid([4.0, 7.0])
    result = mask_episode(pad, t, delta=0.0, step=0.5,
                          perturbation=Perturbation(('P', 'ghost'), True), operations=OPS)
    assert result.masked_operations == 2
    assert result.unmatched == ('ghost',)
    assert result.to_dict()['masked_ratio'] == pytest.approx(result.masked_elements / 8)


def test_mask_rule_names_the_window() -> None:
    assert MASK_RULE == {'version': 1, 'window': 'p_start_to_next_start'}
