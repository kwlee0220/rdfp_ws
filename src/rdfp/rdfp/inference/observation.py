"""추론 노드의 관측 — 학습 샘플과 **같은 규칙**으로 만든다.

학습 샘플의 ``qpos`` 는 export 가 만들었다(``rdfp.dataset.export.observation``):
팔은 ``/joint_states`` 를 프레임 stamp 에서 **선형 보간**, 그리퍼는 ``/gripper_states`` 의
``width`` **최근접**. 여기서는 최근 메시지를 버퍼에 두고 **같은 클래스**
(:class:`JointSeries` · :class:`GripperWidthSeries`)로 평가한다 — 규칙을 다시 쓰면 둘이
조용히 갈라진다.

영상은 학습 로더가 mp4 를 ``rgb24`` 로 디코드했으므로 **RGB HWC uint8** 로 맞춘다.

ROS 메시지 타입을 import 하지 않는다 — 필드 값만 받는다.
"""
from __future__ import annotations

from typing import Optional, Sequence

import collections
import math

import numpy as np

from rdfp.dataset.export.observation import NS, GripperWidthSeries, JointSeries, ObservationError

__all__ = ['FrameRateMeter', 'GripperWidthBuffer', 'JointStateBuffer', 'ObservationError', 'rgb_from_image']


def rgb_from_image(encoding: str, height: int, width: int, step: int, data: bytes) -> np.ndarray:
    """``sensor_msgs/Image`` 의 필드에서 RGB ``(H, W, 3)`` uint8 배열을 만든다.

    ``bgr8`` 은 RGB 로 뒤집는다 — 그 카메라로 녹화한 mp4 도 레코더가 ``pixel_format: bgr8``
    로 받아 올바른 색으로 담았고 학습 로더는 RGB 로 풀었다. 다른 encoding 은 거부한다
    (조용히 받으면 색이 뒤바뀐 영상이 정책에 들어간다).
    """
    if encoding not in ('rgb8', 'bgr8'):
        raise ObservationError(f'unsupported image encoding {encoding!r} (expected rgb8 or bgr8)')
    row = width * 3
    if step < row:
        raise ObservationError(f'image step {step} is smaller than width*3 ({row})')
    # bytearray — 쓰기 가능한 버퍼라 torch.from_numpy 가 경고하지 않는다(bytes 와 같이 한 번 복사한다).
    buf = np.frombuffer(bytearray(data), dtype=np.uint8)
    if buf.size < step * height:
        raise ObservationError(f'image data has {buf.size} bytes, expected {step * height}')
    img = buf[:step * height].reshape(height, step)[:, :row].reshape(height, width, 3)
    if encoding == 'bgr8':
        img = img[:, :, ::-1]
    return np.ascontiguousarray(img)


class JointStateBuffer:
    """최근 ``/joint_states`` 를 이름으로 골라 두고, 프레임 stamp 에서 선형 보간한다.

    **관절은 이름으로 고른다** — ``/joint_states`` 에는 손가락 관절이 섞여 있어 배열을 잘라
    쓰면 안 된다. 필요한 관절이 하나라도 빠진 메시지는 버린다(그리퍼만 싣는 발행자가
    있을 수 있다).
    """

    def __init__(self, joint_names: Sequence[str], horizon_sec: float = 2.0) -> None:
        self.joint_names = tuple(joint_names)
        self.horizon_ns = int(horizon_sec * NS)
        self._buf: collections.deque = collections.deque()

    def __len__(self) -> int:
        return len(self._buf)

    def clear(self) -> None:
        self._buf.clear()

    def push(self, stamp_sec: float, names: Sequence[str], positions: Sequence[float]) -> bool:
        """메시지 하나를 넣는다. 필요한 관절이 다 없으면 ``False``."""
        index = {name: i for i, name in enumerate(names)}
        try:
            values = tuple(float(positions[index[name]]) for name in self.joint_names)
        except (KeyError, IndexError):
            return False
        ns = int(round(stamp_sec * NS))
        if self._buf and ns <= self._buf[-1][0]:
            if ns < self._buf[-1][0] - self.horizon_ns:
                self._buf.clear()
            else:
                return False
        self._buf.append((ns, values))
        while self._buf and self._buf[0][0] < ns - self.horizon_ns:
            self._buf.popleft()
        return True

    def at(self, t: float) -> tuple:
        """시점 ``t`` 의 팔 관절. 범위 밖은 양 끝 값을 유지한다(export 와 같다)."""
        if not self._buf:
            raise ObservationError('no joint_states received yet')
        series = JointSeries(self.joint_names, tuple(s for s, _ in self._buf), tuple(p for _, p in self._buf))
        return series.at(t)


class GripperWidthBuffer:
    """최근 ``/gripper_states`` 의 ``width``. 프레임 stamp 에 가장 가까운 값을 쓴다."""

    def __init__(self, horizon_sec: float = 2.0) -> None:
        self.horizon_ns = int(horizon_sec * NS)
        self._buf: collections.deque = collections.deque()

    def __len__(self) -> int:
        return len(self._buf)

    def clear(self) -> None:
        self._buf.clear()

    def push(self, stamp_sec: float, width: float) -> None:
        ns = int(round(stamp_sec * NS))
        if self._buf and ns <= self._buf[-1][0]:
            if ns < self._buf[-1][0] - self.horizon_ns:
                self._buf.clear()
            else:
                return
        self._buf.append((ns, float(width)))
        while self._buf and self._buf[0][0] < ns - self.horizon_ns:
            self._buf.popleft()

    def at(self, t: float) -> float:
        """시점 ``t`` 의 폭. 받은 것이 없으면 ``NaN`` — 0 은 '닫혀 있다'는 거짓말이다."""
        series = GripperWidthSeries(tuple(s for s, _ in self._buf), tuple(w for _, w in self._buf))
        return series.at(t)


class FrameRateMeter:
    """최근 프레임 stamp 로 실측 주기(Hz)를 낸다 — P3 의 ``camera_hz`` 대조용.

    export 의 ``camera_hz`` 와 같은 정의(프레임 수 − 1 을 구간 길이로 나눈 평균)다.
    """

    def __init__(self, window: int) -> None:
        if window < 2:
            raise ValueError(f'window must be >= 2, got {window}')
        self.window = window
        self._stamps: collections.deque = collections.deque(maxlen=window)

    def clear(self) -> None:
        self._stamps.clear()

    def push(self, stamp_sec: float) -> None:
        if self._stamps and stamp_sec < self._stamps[-1]:
            self._stamps.clear()
        self._stamps.append(stamp_sec)

    @property
    def ready(self) -> bool:
        return len(self._stamps) >= self.window

    def hz(self) -> Optional[float]:
        if len(self._stamps) < 2:
            return None
        span = self._stamps[-1] - self._stamps[0]
        if span <= 0 or not math.isfinite(span):
            return None
        return (len(self._stamps) - 1) / span
