"""시연의 정지 구간을 시간축에서 잘라낸다 — export `--trim-still`.

평가(2026-12-16)에서 정책이 회차 시간의 약 69 % 를 멈춰 있었다(시연은 약 31 %). 시연에는 트윈
연산 사이마다 정착 대기 · REST 왕복으로 약 1 s 의 정지가 있고(에피소드당 약 14 번), 그 정지
직전 프레임의 레이블은 "잠시 그대로 있다가 움직인다"이다. 정책은 그것을 "장면이 멈춰 있으면
그대로 있는다"로 배워, 한 번 멈추면 관측이 안 바뀌어 빠져나오지 못한다.

여기서는 정지 구간의 앞 ``keep_sec`` 만 남기고 나머지를 **시간축에서 지운다** — 그 구간의 행을
빼고, 남은 행의 action chunk 목표 timestamp를 압축된 시간축에서 고른 뒤 원래 시간으로 되돌려
레이블을 읽는다. 그래서 정지 직전 행의 chunk 가 곧바로 다음 동작을 가리킨다.

정지 판정은 **넷이 모두 성립하는 프레임 간격**이다 — 관측 팔 속도 · 레이블 팔 속도가
``speed`` 미만, 그리퍼 폭 변화율이 ``width_speed`` 미만, 그리퍼 명령이 그대로. 그리퍼가 닫히는
동안 팔은 서 있으므로 폭과 명령을 함께 봐야 쥐는 장면이 잘리지 않는다. 레이블 속도를 함께
보는 것은 관측보다 먼저 시작하는 다음 연산의 첫머리를 자르지 않기 위해서다.

**에피소드 끝에 닿은 정지는 자르지 않는다** — 일을 마친 뒤 그대로 있는 것은 배울 동작이다.
행을 빼도 `frame_index` 는 mp4 프레임 번호 그대로라 영상과의 대응은 유지된다(번호가 띄엄띄엄이
될 뿐이다). `t` 도 원래 timestamp다.

ROS · DB 를 모른다 — 배열만 받는다.
"""

from __future__ import annotations

from typing import Optional, Sequence

import bisect
from dataclasses import dataclass

import numpy as np

#: 잘라내기 규칙 버전 — ``manifest.json`` 의 ``still_trim`` 으로 남는다. 규칙을 바꾸면 올린다.
RULE_VERSION = 1


@dataclass(frozen=True)
class StillTrim:
    """정지 구간 잘라내기 설정."""

    #: 팔 관절 속도 노름(rad/s) 상한 — 관측과 레이블 모두 이보다 느려야 정지다.
    speed: float = 0.05
    #: 정지 구간마다 앞에서 남길 길이(초). 정착 직후의 짧은 머무름은 실제 동작이다.
    keep_sec: float = 0.2
    #: 그리퍼 폭 변화율(m/s) 상한.
    width_speed: float = 0.005

    def __post_init__(self) -> None:
        if self.speed <= 0:
            raise ValueError(f'speed must be positive, got {self.speed}')
        if self.keep_sec < 0:
            raise ValueError(f'keep_sec must be non-negative, got {self.keep_sec}')
        if self.width_speed <= 0:
            raise ValueError(f'width_speed must be positive, got {self.width_speed}')

    def describe(self) -> dict:
        return {'version': RULE_VERSION, 'speed': self.speed, 'keep_sec': self.keep_sec,
                'width_speed': self.width_speed, 'keeps_final_still': True}


def still_intervals(t: np.ndarray, still: np.ndarray) -> list:
    """프레임 간격 정지 여부(``still[i]`` = ``t[i]→t[i+1]``)에서 정지 구간 ``(t_s, t_e)`` 목록.

    에피소드 끝 프레임에 닿은 구간은 빼고 돌려준다.
    """
    out = []
    start = None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        elif not s and start is not None:
            out.append((float(t[start]), float(t[i])))
            start = None
    # 끝까지 이어진 구간(start 가 남은 경우)은 일부러 버린다 — 마친 뒤의 정지는 남긴다.
    return out


def find_cuts(t: np.ndarray, arm_obs: np.ndarray, arm_label: np.ndarray, width: np.ndarray,
              grip_goal: Sequence, cfg: StillTrim) -> list:
    """지울 구간 ``(a, b)`` 목록 — 정지 구간 ``(t_s, t_e)`` 마다 ``(t_s + keep, t_e)``.

    Args:
        t: [N] 프레임 timestamp(초), 오름차순.
        arm_obs: [N, n] 관측 팔 관절. arm_label: [N, n] 그 시점의 레이블(`label.at(t)`).
        width: [N] 그리퍼 폭. ``NaN`` 인 간격은 변화가 없다고 본다(모르는 값으로 정지를 깨지 않는다).
        grip_goal: [N] 그 시점의 그리퍼 명령 심볼.
    """
    rows = len(t)
    if rows < 2:
        return []
    dt = np.diff(t)
    dt = np.where(dt > 0, dt, np.inf)
    v_obs = np.linalg.norm(np.diff(arm_obs, axis=0), axis=1) / dt
    v_lab = np.linalg.norm(np.diff(arm_label, axis=0), axis=1) / dt
    dw = np.abs(np.diff(width)) / dt
    dw = np.where(np.isnan(dw), 0.0, dw)
    goal = list(grip_goal)
    same_goal = np.array([goal[i] == goal[i + 1] for i in range(rows - 1)], dtype=bool)
    still = (v_obs < cfg.speed) & (v_lab < cfg.speed) & (dw < cfg.width_speed) & same_goal
    cuts = []
    for ts, te in still_intervals(t, still):
        a = ts + cfg.keep_sec
        if te > a:
            cuts.append((a, te))
    return cuts


class TimeWarp:
    """지운 구간을 뺀 압축 시간축과 원래 시간축 사이의 변환.

    지운 구간 ``(a, b]`` 은 압축 축에서 점 하나(``a`` 의 압축 위치)로 접힌다.
    """

    def __init__(self, cuts: Sequence[tuple]) -> None:
        self.cuts = sorted((float(a), float(b)) for a, b in cuts)
        removed = 0.0
        self._compressed_starts = []
        self._removed_after = []
        for a, b in self.cuts:
            self._compressed_starts.append(a - removed)
            removed += b - a
            self._removed_after.append(removed)
        self.removed_sec = removed

    def keep(self, t: np.ndarray) -> np.ndarray:
        """지운 구간 ``(a, b]`` 밖의 프레임인가."""
        keep = np.ones(len(t), dtype=bool)
        for a, b in self.cuts:
            keep &= ~((t > a) & (t <= b))
        return keep

    def compress(self, t: float) -> float:
        """원래 시간 → 압축 시간. 지운 구간 안의 시점은 그 구간의 시작으로 접힌다."""
        removed = 0.0
        for a, b in self.cuts:
            if t <= a:
                break
            if t <= b:
                return a - removed
            removed += b - a
        return t - removed

    def expand(self, s: float) -> float:
        """압축 시간 → 원래 시간. 접힌 점 바로 뒤는 지운 구간의 끝 뒤로 간다."""
        i = bisect.bisect_left(self._compressed_starts, s)
        # s 보다 압축 시작이 작은 구간(앞의 i 개)이 모두 지나갔다.
        return s + (self._removed_after[i - 1] if i else 0.0)

    def targets(self, t: np.ndarray, *, k: int, delta: float, step: float) -> np.ndarray:
        """행마다 action chunk 의 목표 timestamp ``[rows, k]`` — 압축 축에서 고르고 원래 축으로."""
        out = np.empty((len(t), k), dtype=np.float64)
        for i, ti in enumerate(t):
            s0 = self.compress(float(ti))
            for j in range(k):
                out[i, j] = self.expand(s0 + delta + j * step)
        return out


def plan_trim(t: np.ndarray, arm_obs: np.ndarray, arm_label: np.ndarray, width: np.ndarray,
              grip_goal: Sequence, cfg: Optional[StillTrim]) -> Optional[TimeWarp]:
    """설정이 없으면 ``None``, 있으면 이 에피소드의 :class:`TimeWarp`."""
    if cfg is None:
        return None
    return TimeWarp(find_cuts(t, arm_obs, arm_label, width, grip_goal, cfg))


__all__ = ['RULE_VERSION', 'StillTrim', 'TimeWarp', 'find_cuts', 'plan_trim',
           'still_intervals']
