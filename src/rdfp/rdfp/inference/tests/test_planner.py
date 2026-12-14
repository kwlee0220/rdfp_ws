"""planner — 슬롯 격자 · 앙상블 · chunk 실행 · 그리퍼 래치 (ROS · torch 없음)."""
from __future__ import annotations

import math

import numpy as np
import pytest

from rdfp.inference.planner import (
    ChunkExecutor, GripperLatch, NonMonotonicFrameError, OffGridError, SlotGrid, TimestampEnsembler,
    make_planner)

K = 20
STEP = 0.1
T0 = 12.083333333      # Isaac 실측 위상


def _chunks(n: int, dim: int = 10, seed: int = 0) -> list:
    rng = np.random.default_rng(seed)
    return [rng.normal(size=(K, dim)) for _ in range(n)]


def _offline(chunks: dict, slot: int, coeff: float) -> np.ndarray:
    """칸 ``slot`` 의 기대값 — 기여한 프레임을 도착 순서로 정렬해 가중 평균한다 (Δ = 1 스텝)."""
    contrib = [(f, slot - 1 - f) for f in sorted(chunks) if 0 <= slot - 1 - f < K]
    w = np.array([math.exp(-coeff * i) for i in range(len(contrib))])
    vals = np.stack([chunks[f][j] for f, j in contrib])
    return (w[:, None] * vals).sum(0) / w.sum()


def test_grid_rounds_nanosecond_error_and_rejects_off_grid():
    grid = SlotGrid(STEP)
    assert grid.slot(T0) == 0
    assert grid.slot(T0 + 0.3 - 2e-9) == 3
    assert grid.time(3) == pytest.approx(T0 + 0.3)
    with pytest.raises(OffGridError):
        grid.slot(T0 + 0.35)


def test_ensembler_matches_offline_average_without_gaps():
    chunks = _chunks(40)
    ens = TimestampEnsembler(0.01, K, STEP, STEP)
    for i, c in enumerate(chunks):
        n0 = ens.add(T0 + i * STEP + 1e-9 * (i % 3), c)
        assert n0 == i
        expected = _offline({f: chunks[f] for f in range(i + 1)}, i + 1, 0.01)
        np.testing.assert_allclose(ens.value(i + 1), expected, atol=1e-12)
    assert ens.count(40) == K


def test_ensembler_keeps_slots_when_a_frame_is_missing():
    chunks = _chunks(30)
    used = [i for i in range(30) if i != 5]
    ens = TimestampEnsembler(0.01, K, STEP, STEP)
    seen = {}
    for i in used:
        ens.add(T0 + i * STEP, chunks[i])
        seen[i] = chunks[i]
        np.testing.assert_allclose(ens.value(i + 1), _offline(seen, i + 1, 0.01), atol=1e-12)
    # 프레임 5 가 빠져 슬롯 6 은 그 앞 프레임들의 예측만으로 채워져 있다
    assert ens.count(6) == 5


def test_ensembler_rejects_repeated_frame():
    ens = TimestampEnsembler(0.01, K, STEP, STEP)
    c = _chunks(1)[0]
    ens.add(T0, c)
    with pytest.raises(NonMonotonicFrameError):
        ens.add(T0, c)


def test_targets_stop_at_missing_slot_and_drop_before():
    ens = TimestampEnsembler(0.0, K, STEP, STEP)
    ens.add(T0, _chunks(1)[0])
    got = ens.targets(1, 50)
    assert [n for n, _ in got] == list(range(1, K + 1))
    ens.drop_before(5)
    assert ens.value(4) is None and ens.value(5) is not None
    assert ens.targets(1, 10) == []


def test_reset_clears_reference_and_values():
    ens = TimestampEnsembler(0.01, K, STEP, STEP)
    ens.add(T0, _chunks(1)[0])
    ens.reset()
    assert ens.value(1) is None
    assert ens.add(T0 - 100.0, _chunks(1)[0]) == 0     # 새 회차는 새 기준점


def test_chunk_executor_replans_after_n_steps():
    ex = ChunkExecutor(5, K, STEP, STEP)
    chunks = _chunks(20)
    assert ex.wants(T0)
    ex.add(T0, chunks[0])
    assert [n for n, _ in ex.targets(1, 50)] == [1, 2, 3, 4, 5]
    np.testing.assert_array_equal(ex.value(1), chunks[0][0])
    for i in range(1, 5):
        assert not ex.wants(T0 + i * STEP)
    assert ex.wants(T0 + 5 * STEP)
    ex.add(T0 + 5 * STEP, chunks[5])
    np.testing.assert_array_equal(ex.value(6), chunks[5][0])
    assert [n for n, _ in ex.targets(6, 50)] == [6, 7, 8, 9, 10]


def test_make_planner_validates():
    assert isinstance(make_planner('ensemble', chunk_len=K, step=STEP, delta=STEP, ensemble_coeff=0.01,
                                   chunk_exec_steps=5), TimestampEnsembler)
    assert isinstance(make_planner('chunk', chunk_len=K, step=STEP, delta=STEP, ensemble_coeff=0.01,
                                   chunk_exec_steps=5), ChunkExecutor)
    with pytest.raises(ValueError):
        make_planner('select_action', chunk_len=K, step=STEP, delta=STEP, ensemble_coeff=0.01,
                     chunk_exec_steps=5)
    with pytest.raises(ValueError):
        TimestampEnsembler(0.01, K, STEP, 0.15)          # Δ 가 스텝의 정수배가 아니다
    with pytest.raises(ValueError):
        ChunkExecutor(K + 1, K, STEP, STEP)


def test_gripper_latch_emits_only_on_change():
    latch = GripperLatch(('open', 'close', 'grasp'))
    assert latch.update(np.array([0.9, 0.1, 0.0])) == 'open'
    assert latch.update(np.array([0.6, 0.3, 0.1])) is None
    assert latch.update(np.array([0.2, 0.1, 0.7])) == 'grasp'
    latch.reset()
    assert latch.update(np.array([0.2, 0.1, 0.7])) == 'grasp'
    with pytest.raises(ValueError):
        latch.update(np.array([1.0, 0.0]))
