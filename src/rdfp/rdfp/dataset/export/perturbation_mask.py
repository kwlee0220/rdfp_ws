"""바로잡기 시연의 레이블 가림 — 섭동 연산(P)이 가리키는 목표를 학습 손실에서 뺀다.

수집 클라이언트는 하강 경로에 일부러 빗나가는 연산(P)과 바로잡는 연산(C)을 끼우고, P 의
``operation_id`` 를 에피소드 metadata 의 ``perturbation.masked_operations`` 에 남긴다. 여기서는
그 연산마다 구간을 정하고, 목표 timestamp 가 그 구간에 드는 chunk 원소를 ``is_pad`` 로 가린다.
``rdfp-train`` 이 ``action_is_pad`` 를 이미 손실 마스크로 쓰므로 학습 코드는 그대로다.

**구간은 P 의 시작부터 다음 연산(C)의 시작 직전까지다** — ``[t0(P), t0(next))``.
P 의 실행 구간 ``[t0, t0 + truncated_at]`` 만 가리면 안 된다. P 가 끝난 뒤 C 가 시작되기까지
정착 대기와 REST 왕복으로 공백이 있고(``stack_v1`` 70 에피소드 실측: 중앙값 1.00 s, 최대 1.49 s),
그동안 관절-계획 레이블은 P 의 끝점, 즉 **빗나간 자세에 머문다.**

샘플(행)은 지우지 않고 원소만 가린다 — ``frame_index`` 와 mp4 프레임의 대응을 지켜야 하고,
P 를 실행하는 중의 프레임(빗나간 장면 → C 이후 목표)이 바로잡기를 가르치는 핵심 샘플이다.

ROS · DB 를 모른다 — 연산 목록과 배열만 받는다.
설계: docs/learning/바로잡기_시연_수집_설계.md §4.
"""

from __future__ import annotations

from typing import Optional, Sequence

from dataclasses import dataclass

import numpy as np

#: 이 코드가 읽을 수 있는 metadata ``perturbation`` 형식 버전.
SUPPORTED_VERSIONS = (1,)

#: 가림 규칙 — ``manifest.json`` 의 ``perturbation_mask`` 로 남는다. 규칙을 바꾸면 이 값을 바꾼다.
MASK_RULE = {'version': 1, 'window': 'p_start_to_next_start'}


class UnsupportedPerturbation(ValueError):
    """metadata ``perturbation`` 을 읽을 수 없다 — 모르는 버전이거나 모양이 틀렸다.

    조용히 무시하면 가려야 할 섭동 동작이 학습되므로 export 를 멈춘다.
    """


@dataclass(frozen=True)
class Perturbation:
    """에피소드 metadata 의 ``perturbation`` 중 export 가 쓰는 부분."""

    masked_operations: tuple
    #: False 면 수집이 P 의 식별자를 빠짐없이 남겼다고 장담할 수 없다 — 에피소드를 뺀다.
    complete: bool


@dataclass(frozen=True)
class MaskResult:
    """한 에피소드에 가림을 적용한 결과 — ``episodes.jsonl`` 에 남긴다."""

    masked_operations: int
    #: 새로 가린 chunk 원소 수(원래 패딩이던 원소는 세지 않는다).
    masked_elements: int
    total_elements: int
    #: 연산 목록에 없거나, 뒤에 다음 연산이 없어 구간을 닫을 수 없는 식별자.
    unmatched: tuple
    #: 첫 원소(j=0)가 새로 가려진 행 — 행동 통계에서 뺀다.
    first_step_masked: np.ndarray

    def to_dict(self) -> dict:
        ratio = self.masked_elements / self.total_elements if self.total_elements else 0.0
        return {'masked_operations': self.masked_operations,
                'masked_elements': self.masked_elements,
                'masked_ratio': round(ratio, 6),
                'unmatched': list(self.unmatched)}


def parse(metadata: dict) -> Optional[Perturbation]:
    """에피소드 metadata 에서 ``perturbation`` 을 읽는다. 키가 없으면 None(섭동 기능 이전과 같다)."""
    body = metadata.get('perturbation') if isinstance(metadata, dict) else None
    if body is None:
        return None
    if not isinstance(body, dict):
        raise UnsupportedPerturbation(f'perturbation must be an object, got {type(body).__name__}')
    version = body.get('version')
    if version not in SUPPORTED_VERSIONS:
        raise UnsupportedPerturbation(
            f'perturbation version {version!r} is not supported (know {list(SUPPORTED_VERSIONS)})')
    masked = body.get('masked_operations', [])
    if not isinstance(masked, list) or not all(isinstance(m, str) and m for m in masked):
        raise UnsupportedPerturbation('perturbation.masked_operations must be a list of ids')
    return Perturbation(masked_operations=tuple(masked), complete=bool(body.get('complete', True)))


def mask_windows(masked_operations: Sequence[str], operations: Sequence) -> tuple:
    """가릴 구간 ``[t0(P), t0(next))`` 목록과, 구간을 정할 수 없는 식별자를 돌려준다.

    Args:
        operations: ``t0`` · ``operation_id`` 를 가진 연산들(``motion_label.Operation``). 순서는
            상관없다 — t0 로 정렬해 "다음 연산"을 찾는다.

    Returns:
        ``(windows, unmatched)`` — ``windows`` 는 ``(start, end)`` 초 튜플의 목록.
    """
    ordered = sorted(operations, key=lambda op: op.t0)
    index = {op.operation_id: i for i, op in enumerate(ordered) if op.operation_id}
    windows, unmatched = [], []
    for op_id in masked_operations:
        i = index.get(op_id)
        if i is None or i + 1 >= len(ordered):
            unmatched.append(op_id)
            continue
        windows.append((ordered[i].t0, ordered[i + 1].t0))
    return windows, tuple(unmatched)


def apply_mask(pad: np.ndarray, t: np.ndarray, *, delta: float, step: float,
               windows: Sequence[tuple], targets: Optional[np.ndarray] = None) -> tuple:
    """목표 timestamp ``τ_j = t + delta + j × step`` 가 구간에 드는 원소를 ``pad`` 에 OR 로 더한다.

    ``pad`` 를 제자리에서 바꾼다. 경계는 ``start ≤ τ < end`` — 다음 연산의 시작은 가리지 않는다.
    ``targets`` (``[rows, k]``)를 주면 목표 timestamp를 계산하지 않고 그것을 쓴다 — 정지 구간을
    잘라낸 export(`still_trim`)는 목표가 등간격이 아니다.

    Returns:
        ``(새로 가린 원소 수, 첫 원소가 새로 가려진 행의 bool 배열)``.
    """
    rows, k = pad.shape
    inside = np.zeros((rows, k), dtype=bool)
    if windows and rows:
        taus = (targets if targets is not None
                else t[:, None] + delta + np.arange(k)[None, :] * step)
        for start, end in windows:
            inside |= (taus >= start) & (taus < end)
    newly = inside & ~pad
    pad |= inside
    return int(newly.sum()), newly[:, 0].copy()


def mask_episode(pad: np.ndarray, t: np.ndarray, *, delta: float, step: float,
                 perturbation: Perturbation, operations: Sequence,
                 targets: Optional[np.ndarray] = None) -> MaskResult:
    """한 에피소드의 ``pad`` 에 가림을 적용한다. 구간을 못 정한 식별자는 ``unmatched`` 에 남긴다."""
    windows, unmatched = mask_windows(perturbation.masked_operations, operations)
    count, first = apply_mask(pad, t, delta=delta, step=step, windows=windows,
                              targets=targets)
    return MaskResult(masked_operations=len(perturbation.masked_operations),
                      masked_elements=count, total_elements=int(pad.size),
                      unmatched=unmatched, first_step_masked=first)
