"""추론 노드(P1) 의 초 → `Duration` 변환 시험 — 격자 시간의 부동소수 오차에서 1 초를 잃지 않는가."""
from __future__ import annotations

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('builtin_interfaces')

from rdfp.inference.act_inference_node import _duration  # noqa: E402


def _sec(d) -> float:
    return d.sec + d.nanosec * 1e-9


@pytest.mark.parametrize('value', [0.0, 0.1, 0.9999999999999716, 1.0, 1.9999999999999716, 2.5])
def test_duration_keeps_whole_seconds(value):
    d = _duration(value)
    assert 0 <= d.nanosec < 1_000_000_000
    assert _sec(d) == pytest.approx(value, abs=1e-9)


def test_grid_offsets_increase():
    """Isaac 위상(.083333333)의 격자에서 프레임 기준 오프셋 20 칸이 늘어나기만 한다 (2026-12-13 실측 회귀)."""
    t_ref = 140.083333333
    for n0 in range(0, 2000, 7):
        t_frame = t_ref + n0 * 0.1
        offsets = [_sec(_duration((t_ref + (n0 + k) * 0.1) - t_frame)) for k in range(1, 21)]
        assert all(b > a for a, b in zip(offsets, offsets[1:])), (n0, offsets)


def test_negative_clamps_to_zero():
    d = _duration(-0.5)
    assert (d.sec, d.nanosec) == (0, 0)
