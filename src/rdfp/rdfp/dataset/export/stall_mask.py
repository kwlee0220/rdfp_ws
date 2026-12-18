"""실행 중 멈춤의 레이블 가림 — 시스템이 멈춰 늦어진 연산의 멈춤 이후 구간을 학습 손실에서 뺀다.

관절-계획 레이블은 연산의 궤적을 ``t0 + time_from_start`` 에서 평가한다 — **예정대로 실행됐다**는
가정이다. 그런데 수집 스트리머(`TrajectoryStreamer`)는 일정을 ``time.monotonic`` 으로 잡고, WSL
전체가 멈추면 그 시계도 멈춘다. 재개 뒤에는 남은 궤적을 **멈춘 시간만큼 늦게** 그대로 이어 보내므로,
멈춤 이후 그 연산이 끝날 때까지 레이블이 실제보다 그만큼 앞서 간다. 펑션베이 peg 수집(2026-12-17)
에서 약 2.4 s 멈춤이 peg 를 옮기는 이동 한가운데 걸린 에피소드 둘은 레이블이 0.27~0.29 rad 앞섰고,
연산은 모두 ``succeeded`` 라 기존 판정이 하나도 거르지 못했다.

**판정은 R2 이벤트의 늦음으로 한다** — 이벤트는 실행이 실제로 끝났을 때 찍히므로
``지연 = event_t − end`` (``end = t0 + truncated_at``)가 멈춘 시간이다. 정상 회차는 지연이 10 ms
아래이고 멈춘 회차는 0.45~2.6 s 였다.

**구간은 멈춤 시작부터 이벤트 시각까지다** — ``[stall_start, event_t)``. 멈춤 시작은 그 연산 실행 중의
첫 카메라 프레임 공백(카메라도 함께 멈춘다)의 앞 프레임이고, 공백이 없으면 연산 시작 ``t0`` 로 잡는다
(멈춤 앞 구간까지 가려 보수적이다). 이벤트 뒤에는 레이블이 끝점에 머물고 팔도 끝점에 있으므로 맞다.

샘플(행)은 지우지 않고 원소만 가린다 — 섭동 가림(:mod:`.perturbation_mask`)과 같은 이유다.
ROS · DB 를 모른다 — 연산 목록과 프레임 timestamp만 받는다.
"""

from __future__ import annotations

from typing import Optional, Sequence

from dataclasses import dataclass

import numpy as np

from .perturbation_mask import apply_mask

#: 이벤트가 계획상 끝보다 이만큼 넘게 늦으면 실행 중 멈춘 것으로 본다(초).
STALL_DELAY_SEC = 0.3
#: 멈춤 시작을 찾는 카메라 프레임 공백(초). 10 Hz 카메라의 정상 간격은 약 0.1 s 다.
STALL_GAP_SEC = 0.5

#: 가림 규칙 — ``manifest.json`` 의 ``stall_mask`` 로 남는다. 규칙을 바꾸면 이 값을 바꾼다.
MASK_RULE = {'version': 1, 'window': 'stall_start_to_event', 'delay_threshold_sec': STALL_DELAY_SEC,
             'gap_threshold_sec': STALL_GAP_SEC}


@dataclass(frozen=True)
class Stall:
    """멈춘 연산 하나."""

    operation_id: str
    #: 이벤트가 계획상 끝보다 늦은 시간(초) — 멈춘 시간에 해당한다.
    delay_sec: float
    #: 가림 구간 ``[start, end)`` (절대 timestamp).
    start: float
    end: float
    #: 멈춤 시작을 카메라 공백에서 찾았는가. False 면 연산 시작부터 가렸다.
    gap_found: bool


@dataclass(frozen=True)
class StallMaskResult:
    """한 에피소드에 가림을 적용한 결과 — ``episodes.jsonl`` 에 남긴다."""

    stalls: tuple
    #: 새로 가린 chunk 원소 수(이미 가려진 원소는 세지 않는다).
    masked_elements: int
    total_elements: int
    #: 첫 원소(j=0)가 새로 가려진 행 — 행동 통계에서 뺀다.
    first_step_masked: np.ndarray

    def to_dict(self) -> dict:
        ratio = self.masked_elements / self.total_elements if self.total_elements else 0.0
        return {'operations': len(self.stalls),
                'delays_sec': [round(s.delay_sec, 3) for s in self.stalls],
                'gap_found': [s.gap_found for s in self.stalls],
                'masked_elements': self.masked_elements,
                'masked_ratio': round(ratio, 6)}


def find_stalls(operations: Sequence, frame_times: Sequence[float], *,
                delay_threshold: float = STALL_DELAY_SEC,
                gap_threshold: float = STALL_GAP_SEC) -> tuple:
    """멈춘 연산과 그 가림 구간을 찾는다.

    Args:
        operations: ``t0`` · ``end`` · ``event_t`` · ``result`` · ``operation_id`` 를 가진 연산들
            (``motion_label.Operation``). ``event_t`` 가 없는 연산(이벤트 없음 · servo)은 판정하지 않는다.
        frame_times: 카메라 프레임 timestamp(초) — 오름차순.
    """
    times = np.asarray(frame_times, dtype=np.float64)
    gaps = np.flatnonzero(np.diff(times) > gap_threshold) if len(times) > 1 else np.array([], int)
    stalls = []
    for op in operations:
        event_t = getattr(op, 'event_t', None)
        if event_t is None or getattr(op, 'result', 'succeeded') == 'failed':
            continue
        delay = event_t - op.end
        if delay <= delay_threshold:
            continue
        start, found = op.t0, False
        for i in gaps:
            before, after = times[i], times[i + 1]
            if after > op.t0 and before < event_t:
                start, found = max(before, op.t0), True
                break
        stalls.append(Stall(operation_id=str(getattr(op, 'operation_id', '') or ''),
                            delay_sec=float(delay), start=float(start), end=float(event_t),
                            gap_found=found))
    return tuple(stalls)


def mask_stalls(pad: np.ndarray, t: np.ndarray, *, delta: float, step: float, stalls: Sequence,
                targets: Optional[np.ndarray] = None) -> StallMaskResult:
    """멈춘 연산들의 구간에 목표 timestamp가 드는 원소를 ``pad`` 에 OR 로 더한다(제자리 수정)."""
    count, first = apply_mask(pad, t, delta=delta, step=step,
                              windows=[(s.start, s.end) for s in stalls], targets=targets)
    return StallMaskResult(stalls=tuple(stalls), masked_elements=count,
                           total_elements=int(pad.size), first_step_masked=first)
