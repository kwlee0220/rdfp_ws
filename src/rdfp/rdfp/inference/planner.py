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

**격자 밖 프레임은 보간해 넣는다 (``resample``, 2026-12-17).** 펑션베이는 벽시계 timestamp 이고
카메라가 정확히 10 Hz 가 아니라(실측 10.2~10.5 Hz, 간격도 흔들린다) 둘째 프레임부터 격자를 벗어난다.
학습 레이블은 프레임마다 ``t_frame + δ + j·T_a`` 시점의 계획이므로(격자가 아니다), chunk 를 그 시점들
위의 연속 궤적으로 보고 출력 격자(첫 프레임 기준 100 ms)의 칸 값을 선형 보간한다. 엄격 모드(기본)는
지금처럼 격자 밖 프레임에서 멈춘다 — Isaac 은 sim 시계라 격자에 있어야 하고, 벗어나면 고장이다.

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

    def position(self, t: float) -> float:
        """stamp ``t`` 의 연속 격자 좌표(슬롯 단위). 첫 호출이 기준점을 잡는다 — 허용 오차를 보지 않는다."""
        if self.t_ref is None:
            self.t_ref = t
        return (t - self.t_ref) / self.step

    def time(self, n: int) -> float:
        """슬롯 ``n`` 의 목표 timestamp."""
        if self.t_ref is None:
            raise RuntimeError('grid reference is not set yet')
        return self.t_ref + n * self.step


class SlotPlanner:
    """슬롯 → 정규화 행동 값. 두 방식의 공통 부분이다."""

    def __init__(self, chunk_len: int, step: float, delta: float, resample: bool = False) -> None:
        self.resample = resample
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
        self._last_x: Optional[float] = None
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

    def _frame_position(self, t_frame: float) -> float:
        """보간 모드의 프레임 좌표. 앞으로 가지 않으면 거부한다."""
        x = self.grid.position(t_frame)
        if self._last_x is not None and x <= self._last_x:
            raise NonMonotonicFrameError(f'non-monotonic frame position: {x:.3f} <= {self._last_x:.3f}')
        return x

    def _resampled(self, x: float, chunk: np.ndarray, first: int, count: int) -> list:
        """chunk(점 j 의 시점 = 좌표 ``x + Δ + j``)를 칸 ``first … first+count-1`` 에 선형 보간한다.

        chunk 범위를 넘는 칸은 넣지 않는다(외삽하지 않는다).
        """
        out = []
        last = self.chunk_len - 1
        for n in range(first, first + count):
            u = n - x - self.delta_steps
            if u < -1e-9 or u > last + 1e-9:
                break
            u = min(max(u, 0.0), float(last))
            k = min(int(math.floor(u)), last - 1) if last > 0 else 0
            a = u - k
            value = chunk[k] if last == 0 else (1.0 - a) * chunk[k] + a * chunk[k + 1]
            out.append((n, value))
        return out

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

    def __init__(self, coeff: float, chunk_len: int, step: float, delta: float,
                 resample: bool = False) -> None:
        super().__init__(chunk_len, step, delta, resample)
        self.coeff = coeff

    def reset(self) -> None:
        super().reset()
        self._wsum: dict = {}
        self._count: dict = {}

    def wants(self, t_frame: float) -> bool:
        return True

    def add(self, t_frame: float, chunk: np.ndarray) -> int:
        chunk = self._check_chunk(chunk)
        if self.resample:
            x = self._frame_position(t_frame)
            self._last_x = x
            first = int(math.ceil(x + self.delta_steps - 1e-9))
            for n, value in self._resampled(x, chunk, first, self.chunk_len):
                self._accumulate(n, value)
            return first - self.delta_steps
        n0 = self._frame_slot(t_frame)
        self._last_frame_slot = n0
        for j in range(self.chunk_len):
            self._accumulate(n0 + self.delta_steps + j, chunk[j])
        return n0

    def _accumulate(self, n: int, value: np.ndarray) -> None:
        """칸 ``n`` 에 도착 순서 가중치로 값을 더한다."""
        i = self._count.get(n, 0)
        w = math.exp(-self.coeff * i)
        if n in self._values:
            self._values[n] = self._values[n] + w * value
        else:
            self._values[n] = w * value
        self._wsum[n] = self._wsum.get(n, 0.0) + w
        self._count[n] = i + 1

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

    def __init__(self, n_exec: int, chunk_len: int, step: float, delta: float,
                 resample: bool = False) -> None:
        super().__init__(chunk_len, step, delta, resample)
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
        if self.resample:
            x = self.grid.position(t_frame)
            return int(math.ceil(x + self.delta_steps - 1e-9)) >= self._plan_end
        n = self.grid.slot(t_frame)
        return n + self.delta_steps >= self._plan_end

    def add(self, t_frame: float, chunk: np.ndarray) -> int:
        chunk = self._check_chunk(chunk)
        if self.resample:
            x = self._frame_position(t_frame)
            self._last_x = x
            first = int(math.ceil(x + self.delta_steps - 1e-9))
            planned = self._resampled(x, chunk, first, self.n_exec)
            for n, value in planned:
                self._values[n] = np.array(value, copy=True)
            self._plan_end = first + len(planned)
            return first - self.delta_steps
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
                 chunk_exec_steps: int, resample: bool = False) -> SlotPlanner:
    """파라미터 ``mode`` 로 방식을 고른다 — ``ensemble`` (b) · ``chunk`` (c).

    ``resample`` 이면 격자 밖 프레임의 chunk 를 격자 칸에 보간해 넣는다(모듈 머리말).
    """
    if mode == 'ensemble':
        return TimestampEnsembler(ensemble_coeff, chunk_len, step, delta, resample)
    if mode == 'chunk':
        return ChunkExecutor(chunk_exec_steps, chunk_len, step, delta, resample)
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
