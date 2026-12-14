"""어댑터(P2)의 순수 계산 — ROS · numpy 없이 돈다.

입력은 **절대 목표 timestamp** 가 붙은 관절 목표 열이고(추론 노드가 프레임 stamp 기준으로 만든다),
출력은 지금(``now``) 기준 ``time_from_start`` 열이다. 그 사이에서 세 가지를 한다.

1. **이미 지난 점은 뺀다** — ``τ − now < min_lead`` 인 점. 0 으로 잘라 보내면 그 자체가 계단
   명령이 된다(스택 구성 문서 §9 질문 6).
2. **관절 한계로 클램핑한다** — ``panda_real_joint_limits.yaml`` 의 위치 한계에서 ``margin`` 만큼
   안쪽. ``panda_joint6`` 하한은 손목 특이점과 겹쳐, 들어가면 무엇으로도 못 뺀다.
3. **속도 상한을 넘는 점에서 궤적을 자른다** — 직전 점(첫 점은 지금의 명령 자세)에서 그 점까지
   가려면 필요한 관절 속도가 ``velocity_scale × max_velocity`` 를 넘으면 그 점부터 버린다.
   역정규화 오류나 관측 이상치로 생긴 점프를 컨트롤러에 넘기지 않으려는 것이다. 첫 점부터
   넘으면 메시지 전체를 버린다 — JTC 는 받아 둔 궤적을 이어 간다.

크기를 줄여 보내지(스케일링) 않고 자르는 이유: 줄인 목표는 정책이 내지 않은 자세라 다음 메시지가
그것을 다시 고치며 흔들린다. 버리면 JTC 가 직전 궤적의 끝에서 선다 — 원인이 로그로 남는다.
"""
from __future__ import annotations

from typing import Optional, Sequence

import bisect
import math
from dataclasses import dataclass, field

import yaml


class AdapterError(ValueError):
    """입력이 계약을 어겼을 때(관절 누락 · 길이 불일치 · 시간 역행)."""


@dataclass(frozen=True)
class JointLimit:
    """관절 하나의 위치 · 속도 한계 (rad, rad/s)."""

    lower: float
    upper: float
    max_velocity: float


def load_joint_limits(path: str, joint_names: Sequence[str]) -> list[JointLimit]:
    """MoveIt ``joint_limits`` YAML 에서 ``joint_names`` 순서로 한계를 읽는다.

    Raises:
        AdapterError: 관절이 없거나 위치 · 속도 한계가 빠졌을 때 — 한계 없이 도는 것을 막는다.
    """
    with open(path, 'r', encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    table = doc.get('joint_limits') or {}
    limits = []
    for name in joint_names:
        entry = table.get(name)
        if entry is None:
            raise AdapterError(f'joint {name!r} not found in {path}')
        if not entry.get('has_position_limits') or not entry.get('has_velocity_limits'):
            raise AdapterError(f'joint {name!r} in {path} lacks position or velocity limits')
        limits.append(JointLimit(lower=float(entry['min_position']),
                                 upper=float(entry['max_position']),
                                 max_velocity=float(entry['max_velocity'])))
    return limits


def select_positions(names: Sequence[str], positions: Sequence[float],
                     joint_names: Sequence[str]) -> list[float]:
    """``names``/``positions`` 에서 ``joint_names`` 순서로 값을 뽑는다.

    Raises:
        AdapterError: 관절이 빠졌거나 길이가 다를 때. 일부만 보내면 나머지가 엉뚱한 값을 받는다.
    """
    if len(names) != len(positions):
        raise AdapterError(f'{len(names)} names but {len(positions)} positions')
    index = {str(n): i for i, n in enumerate(names)}
    missing = [j for j in joint_names if j not in index]
    if missing:
        raise AdapterError(f'missing joint(s) {missing} in {list(names)}')
    return [float(positions[index[j]]) for j in joint_names]


@dataclass
class CommandMemory:
    """마지막으로 보낸 궤적 — 지금 컨트롤러가 명령하고 있는 자세를 구하는 데 쓴다.

    JTC 는 ``open_loop_control: true`` 라 새 궤적을 **직전 명령 상태**에서 이어 간다. 그래서 속도
    검사의 출발점도 측정 자세가 아니라 이것이어야 한다. 보간은 선형이다(JTC 가 속도 없이 받은
    궤적을 선형으로 잇는 것과 같다).
    """

    times: list = field(default_factory=list)
    positions: list = field(default_factory=list)

    @property
    def empty(self) -> bool:
        return not self.times

    @property
    def start(self) -> Optional[float]:
        return self.times[0] if self.times else None

    @property
    def end(self) -> Optional[float]:
        return self.times[-1] if self.times else None

    def clear(self) -> None:
        self.times = []
        self.positions = []

    def record(self, start_time: float, start_q: Sequence[float], times: Sequence[float],
               positions: Sequence[Sequence[float]]) -> None:
        """보낸 궤적을 기억한다. ``times`` 는 절대 timestamp(초)이고 ``start_time`` 보다 뒤다."""
        self.times = [float(start_time)] + [float(t) for t in times]
        self.positions = [list(start_q)] + [list(q) for q in positions]

    def position_at(self, t: float) -> list:
        """``t`` 의 명령 자세. 처음보다 앞이면 처음, 끝 뒤면 끝(JTC 가 마지막 점에 선다)."""
        if not self.times:
            raise AdapterError('no trajectory recorded')
        if t <= self.times[0]:
            return list(self.positions[0])
        if t >= self.times[-1]:
            return list(self.positions[-1])
        k = bisect.bisect_right(self.times, t)
        t0, t1 = self.times[k - 1], self.times[k]
        a = (t - t0) / (t1 - t0)
        q0, q1 = self.positions[k - 1], self.positions[k]
        return [x0 + a * (x1 - x0) for x0, x1 in zip(q0, q1)]


@dataclass
class AdaptResult:
    """:func:`adapt_targets` 의 결과. ``times`` 는 ``now`` 기준 ``time_from_start`` (초)."""

    times: list
    positions: list
    absolute_times: list
    dropped_past: int = 0
    clamped: int = 0
    truncated: int = 0
    #: 자른 까닭(첫 위반) — 관절 이름 · 필요 속도 · 한계. 자르지 않았으면 ``None``.
    reason: Optional[str] = None

    @property
    def empty(self) -> bool:
        return not self.times


def adapt_targets(absolute_times: Sequence[float], positions: Sequence[Sequence[float]], *,
                  now: float, reference: Sequence[float], limits: Sequence[JointLimit],
                  joint_names: Sequence[str], margin: float = 0.0, velocity_scale: float = 1.0,
                  min_lead: float = 0.0) -> AdaptResult:
    """절대 목표 열을 ``now`` 기준 궤적으로 바꾼다 (모듈 머리말의 1~3).

    Args:
        absolute_times: 점마다 목표 timestamp(초) — 늘어나야 한다.
        positions: 점마다 ``joint_names`` 순서의 관절값.
        now: 지금(초, 목표와 같은 시계).
        reference: 지금 컨트롤러가 명령하고 있는 자세 — 속도 검사의 출발점.
        limits: ``joint_names`` 순서의 한계.
        margin: 위치 한계에서 안쪽으로 둘 여유(rad).
        velocity_scale: 허용 속도 = 이 값 × ``max_velocity``.
        min_lead: 이보다 가까운 점은 지난 점으로 본다(초).

    Raises:
        AdapterError: 길이가 맞지 않거나 시간이 늘어나지 않을 때.
    """
    n_joints = len(joint_names)
    if len(limits) != n_joints or len(reference) != n_joints:
        raise AdapterError(f'expected {n_joints} limits and reference values, '
                           f'got {len(limits)} and {len(reference)}')
    if len(absolute_times) != len(positions):
        raise AdapterError(f'{len(absolute_times)} times but {len(positions)} points')
    for a, b in zip(absolute_times, absolute_times[1:]):
        if not b > a:
            raise AdapterError(f'target times must increase, got {a} then {b}')
    if not 0.0 < velocity_scale:
        raise AdapterError(f'velocity_scale must be > 0, got {velocity_scale}')

    result = AdaptResult(times=[], positions=[], absolute_times=[])
    prev_t, prev_q = float(now), [float(v) for v in reference]
    for i, (tau, q) in enumerate(zip(absolute_times, positions)):
        if len(q) != n_joints:
            raise AdapterError(f'point has {len(q)} values, expected {n_joints}')
        if tau - now < min_lead:
            result.dropped_past += 1
            continue
        clamped_q = []
        for value, lim in zip(q, limits):
            lo, hi = lim.lower + margin, lim.upper - margin
            v = min(max(float(value), lo), hi)
            if v != float(value):
                result.clamped += 1
            clamped_q.append(v)
        dt = tau - prev_t
        violation = _velocity_violation(prev_q, clamped_q, dt, limits, joint_names,
                                        velocity_scale)
        if violation is not None:
            result.reason = violation
            result.truncated = len(absolute_times) - i
            break
        result.times.append(tau - now)
        result.absolute_times.append(float(tau))
        result.positions.append(clamped_q)
        prev_t, prev_q = tau, clamped_q
    return result


def _velocity_violation(q0: Sequence[float], q1: Sequence[float], dt: float,
                        limits: Sequence[JointLimit], joint_names: Sequence[str],
                        scale: float) -> Optional[str]:
    """``q0 → q1`` 을 ``dt`` 안에 가려면 상한을 넘는 관절이 있으면 그 설명, 없으면 ``None``."""
    for name, a, b, lim in zip(joint_names, q0, q1, limits):
        allowed = scale * lim.max_velocity
        need = abs(b - a) / dt if dt > 0 else math.inf
        if need > allowed:
            return f'{name} needs {need:.3f} rad/s over {dt * 1e3:.0f} ms (limit {allowed:.3f})'
    return None


def central_velocities(times: Sequence[float], positions: Sequence[Sequence[float]],
                       reference: Sequence[float]) -> list:
    """점마다 속도를 중앙 차분으로 구한다 — JTC 가 위치 · 속도로 3차 보간하게.

    첫 점은 ``reference``(시간 0)와 둘째 점 사이, 마지막 점은 0 이다 — 다음 메시지가 오지 않으면
    거기서 서야 하므로. ``times`` 는 ``time_from_start`` (초).
    """
    if not times:
        return []
    ts = [0.0] + [float(t) for t in times]
    qs = [list(reference)] + [list(q) for q in positions]
    out = []
    for k in range(1, len(ts)):
        if k == len(ts) - 1:
            out.append([0.0] * len(qs[k]))
            continue
        span = ts[k + 1] - ts[k - 1]
        out.append([(b - a) / span for a, b in zip(qs[k - 1], qs[k + 1])])
    return out


__all__ = ['AdaptResult', 'AdapterError', 'CommandMemory', 'JointLimit', 'adapt_targets',
           'central_velocities', 'load_joint_limits', 'select_positions']
