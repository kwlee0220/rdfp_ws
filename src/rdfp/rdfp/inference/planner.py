"""행동 chunk 를 목표 시점 슬롯에 놓고, 내보낼 목표 열을 만든다.

두 방식이 같은 인터페이스(:class:`SlotPlanner`)를 갖는다.

- :class:`TimestampEnsembler` — 방식 (b). 매 프레임 추론하고, 같은 목표 시점을 가리키는
  예측들을 도착 순서 가중 평균한다(Temporal_Ensembling_설명.md §5).
- :class:`ChunkExecutor` — 방식 (c), 비교 기준선. chunk 의 앞 n 스텝을 실행한 뒤 다시
  추론한다.

**슬롯은 호출 횟수가 아니라 프레임 stamp 로 정한다.** lerobot 의 ``ACTTemporalEnsembler`` 는
호출 한 번을 한 스텝으로 세어, 프레임이 빠지면 서로 다른 목표 시점의 예측을 한 칸에서
평균한다(오류 없이 동작만 흐려진다). 여기서는 프레임 stamp 를 100 ms 격자의 슬롯 번호로
바꾸어 칸을 정한다.

값은 **정규화 공간**의 행동 벡터다(numpy). 역정규화는 내보낼 값에만 건다 — 평균과
역정규화(affine)는 순서를 바꿔도 같다(설명서 §3.3).
"""
from __future__ import annotations

from typing import Optional

import math

import numpy as np


class PlannerError(ValueError):
    """슬롯을 정할 수 없을 때의 기반 예외."""


class NonMonotonicFrameError(PlannerError):
    """프레임 슬롯이 앞으로 가지 않았다 — 중복 · 순서 뒤바뀜 · sim 시계 되감김."""


class OffGridError(PlannerError):
    """프레임 stamp 가 격자 위에 있지 않다 — 이 백엔드에 격자 전제가 맞지 않는다."""


class SlotGrid:
    """프레임 stamp ↔ 슬롯 번호. 첫 프레임 stamp 가 슬롯 0 이다.

    Isaac 프레임 stamp 는 100 ms 격자 위에 있지만 0 에서 시작하지 않고(실측 위상
    ``.083333333`` s) 1~2 ns 반올림 오차가 있어 ``==`` 가 아니라 반올림으로 칸을 정한다.
    """

    def __init__(self, step: float, tolerance: float = 0.1) -> None:
        if step <= 0:
            raise ValueError(f'step must be positive, got {step}')
        self.step = step
        self.tolerance = tolerance
        self.t_ref: Optional[float] = None

    def reset(self) -> None:
        self.t_ref = None

    def slot(self, t: float) -> int:
        """stamp ``t`` 의 슬롯 번호. 첫 호출이 기준점을 잡는다."""
        if self.t_ref is None:
            self.t_ref = t
        x = (t - self.t_ref) / self.step
        n = round(x)
        if abs(x - n) > self.tolerance:
            raise OffGridError(f'frame stamp {t:.9f} is off the {self.step}s grid '
                               f'(t_ref {self.t_ref:.9f}, residual {abs(x - n):.3f} step)')
        return n

    def time(self, n: int) -> float:
        """슬롯 ``n`` 의 목표 timestamp."""
        if self.t_ref is None:
            raise RuntimeError('grid reference is not set yet')
        return self.t_ref + n * self.step


class SlotPlanner:
    """슬롯 → 정규화 행동 값. 두 방식의 공통 부분이다."""

    def __init__(self, chunk_len: int, step: float, delta: float) -> None:
        if chunk_len <= 0:
            raise ValueError(f'chunk_len must be positive, got {chunk_len}')
        self.chunk_len = chunk_len
        self.grid = SlotGrid(step)
        self.delta_steps = round(delta / step)
        if self.delta_steps < 0 or abs(delta / step - self.delta_steps) > 1e-6:
            raise ValueError(f'delta ({delta}) must be a non-negative integer multiple of step ({step})')
        self.reset()

    def reset(self) -> None:
        """회차 시작 — 기준점과 쌓인 값을 모두 비운다."""
        self.grid.reset()
        self._last_frame_slot = None
        self._values = {}

    def wants(self, t_frame: float) -> bool:
        """이 프레임으로 추론할 필요가 있는가."""
        raise NotImplementedError

    def add(self, t_frame: float, chunk: np.ndarray) -> int:
        """프레임 ``t_frame`` 에서 예측한 chunk ``(chunk_len, D)`` 를 넣고 프레임 슬롯을 돌려준다."""
        raise NotImplementedError

    def first_target_slot(self, frame_slot: int) -> int:
        """프레임 슬롯 다음으로 내보낼 첫 슬롯(= chunk 의 j=0 이 가리키는 칸)."""
        return frame_slot + self.delta_steps

    def value(self, n: int) -> Optional[np.ndarray]:
        """슬롯 ``n`` 의 값. 없으면 ``None``."""
        raise NotImplementedError

    def targets(self, first: int, max_points: int) -> list:
        """``first`` 부터 값이 이어지는 동안 최대 ``max_points`` 개의 ``(슬롯, 값)``.

        값이 빈 슬롯에서 끊는다 — 그 너머를 보내면 JTC 가 빈 구간을 건너뛴 보간을 한다.
        """
        out = []
        n = first
        while len(out) < max_points:
            v = self.value(n)
            if v is None:
                break
            out.append((n, v))
            n += 1
        return out

    def drop_before(self, n: int) -> None:
        """슬롯 ``n`` 미만을 버린다 — 이미 내보낸 칸이다."""
        for key in [k for k in self._values if k < n]:
            del self._values[key]

    def _frame_slot(self, t_frame: float) -> int:
        n0 = self.grid.slot(t_frame)
        if self._last_frame_slot is not None and n0 <= self._last_frame_slot:
            raise NonMonotonicFrameError(f'non-monotonic frame slot: {n0} <= {self._last_frame_slot}')
        return n0

    def _check_chunk(self, chunk: np.ndarray) -> np.ndarray:
        chunk = np.asarray(chunk, dtype=np.float64)
        if chunk.ndim != 2 or chunk.shape[0] < self.chunk_len:
            raise ValueError(f'chunk must be (>= {self.chunk_len}, D), got {chunk.shape}')
        return chunk


class TimestampEnsembler(SlotPlanner):
    """방식 (b) — 같은 목표 슬롯의 예측을 **도착 순서** 가중 평균한다.

    가중치는 lerobot · ACT 원 논문과 같다: 그 칸에 i 번째로 도착한 예측(i=0 이 가장 오래된
    것)에 ``exp(-coeff * i)``. 칸마다 실제로 모인 가중치 합으로 나누므로 프레임이 빠진 뒤의
    칸도 평균이 옳다(기여 수만 적다). 누락이 없으면 lerobot 과 같은 값을 낸다.
    """

    def __init__(self, coeff: float, chunk_len: int, step: float, delta: float) -> None:
        super().__init__(chunk_len, step, delta)
        self.coeff = coeff

    def reset(self) -> None:
        super().reset()
        self._wsum: dict = {}
        self._count: dict = {}

    def wants(self, t_frame: float) -> bool:
        return True

    def add(self, t_frame: float, chunk: np.ndarray) -> int:
        chunk = self._check_chunk(chunk)
        n0 = self._frame_slot(t_frame)
        self._last_frame_slot = n0
        for j in range(self.chunk_len):
            n = n0 + self.delta_steps + j
            i = self._count.get(n, 0)
            w = math.exp(-self.coeff * i)
            if n in self._values:
                self._values[n] = self._values[n] + w * chunk[j]
            else:
                self._values[n] = w * chunk[j]
            self._wsum[n] = self._wsum.get(n, 0.0) + w
            self._count[n] = i + 1
        return n0

    def value(self, n: int) -> Optional[np.ndarray]:
        if n not in self._values:
            return None
        return self._values[n] / self._wsum[n]

    def count(self, n: int) -> int:
        """슬롯 ``n`` 에 모인 예측 수."""
        return self._count.get(n, 0)

    def drop_before(self, n: int) -> None:
        super().drop_before(n)
        for table in (self._wsum, self._count):
            for key in [k for k in table if k < n]:
                del table[key]


class ChunkExecutor(SlotPlanner):
    """방식 (c) — chunk 의 앞 ``n_exec`` 스텝을 계획으로 두고, 다 쓸 때가 되면 다시 추론한다.

    프레임 슬롯 n0 에서 추론하면 계획은 슬롯 ``n0+Δ … n0+Δ+n_exec-1`` 이다. 다음 추론은 그
    다음 칸이 필요한 프레임 — 프레임 슬롯이 ``n0 + n_exec`` 이상 — 에서 한다. 그 프레임이
    빠지면 다음 프레임까지 계획이 끊긴다(기준선이라 보완하지 않는다).
    """

    def __init__(self, n_exec: int, chunk_len: int, step: float, delta: float) -> None:
        super().__init__(chunk_len, step, delta)
        if not 1 <= n_exec <= chunk_len:
            raise ValueError(f'n_exec must be in [1, {chunk_len}], got {n_exec}')
        self.n_exec = n_exec
        self._plan_end: Optional[int] = None

    def reset(self) -> None:
        super().reset()
        self._plan_end = None

    def wants(self, t_frame: float) -> bool:
        if self._plan_end is None:
            return True
        n = self.grid.slot(t_frame)
        return n + self.delta_steps >= self._plan_end

    def add(self, t_frame: float, chunk: np.ndarray) -> int:
        chunk = self._check_chunk(chunk)
        n0 = self._frame_slot(t_frame)
        self._last_frame_slot = n0
        first = n0 + self.delta_steps
        for j in range(self.n_exec):
            self._values[first + j] = chunk[j].copy()
        self._plan_end = first + self.n_exec
        return n0

    def value(self, n: int) -> Optional[np.ndarray]:
        return self._values.get(n)


def make_planner(mode: str, *, chunk_len: int, step: float, delta: float, ensemble_coeff: float,
                 chunk_exec_steps: int) -> SlotPlanner:
    """파라미터 ``mode`` 로 방식을 고른다 — ``ensemble`` (b) · ``chunk`` (c)."""
    if mode == 'ensemble':
        return TimestampEnsembler(ensemble_coeff, chunk_len, step, delta)
    if mode == 'chunk':
        return ChunkExecutor(chunk_exec_steps, chunk_len, step, delta)
    raise ValueError(f"mode must be 'ensemble' or 'chunk', got {mode!r}")


class GripperLatch:
    """그리퍼 one-hot → 심볼, **바뀔 때만** 내보낸다.

    같은 심볼을 매 스텝 보내면 ``GripperActionNode`` 가 매번 새 goal 로 진행 중인 동작을
    선점한다(추론기_배치_스택_구성.md §4.2). 심볼 순서가 배치 계약이다.
    """

    def __init__(self, symbols: tuple) -> None:
        if not symbols:
            raise ValueError('gripper symbols must not be empty')
        self.symbols = tuple(symbols)
        self._last: Optional[str] = None

    def reset(self) -> None:
        self._last = None

    def symbol(self, one_hot: np.ndarray) -> str:
        values = np.asarray(one_hot, dtype=np.float64)
        if values.shape != (len(self.symbols),):
            raise ValueError(f'gripper vector must have shape ({len(self.symbols)},), got {values.shape}')
        return self.symbols[int(np.argmax(values))]

    def update(self, one_hot: np.ndarray) -> Optional[str]:
        """새로 내보낼 심볼. 직전과 같으면 ``None``."""
        sym = self.symbol(one_hot)
        if sym == self._last:
            return None
        self._last = sym
        return sym
