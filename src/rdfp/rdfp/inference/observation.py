"""추론 노드의 관측 — 학습 샘플과 **같은 규칙**으로 만든다.

학습 샘플의 ``qpos`` 는 export 가 만들었다(``rdfp.dataset.export.observation``):
팔은 ``/joint_states`` 를 프레임 stamp 에서 **선형 보간**, 그리퍼는 ``/gripper_states`` 의
``width`` **최근접**. 여기서는 최근 메시지를 버퍼에 두고 **같은 클래스**
(:class:`JointSeries` · :class:`GripperWidthSeries`)로 평가한다 — 규칙을 다시 쓰면 둘이
조용히 갈라진다.

영상은 학습 로더가 mp4 를 ``rgb24`` 로 디코드했으므로 **RGB HWC uint8** 로 맞춘다.
압축 카메라(펑션베이 — ``sensor_msgs/CompressedImage`` JPEG)는 **PyAV 로 풀어 ``rgb24``** 로
바꾼다. 레코더가 그 JPEG 을 그대로 mp4 에 담았고(``-c:v copy``) 학습 로더(``rdfp-train``)가
같은 PyAV · ffmpeg ``mjpeg`` 디코더로 ``rgb24`` 를 만들었으므로, 같은 디코더를 써야 학습과
같은 화소가 정책에 들어간다(OpenCV 로 풀면 디코더 · 색 변환이 달라 값이 조금씩 다르다).

ROS 메시지 타입을 import 하지 않는다 — 필드 값만 받는다.
"""
from __future__ import annotations

from typing import Optional, Sequence

import collections
import math

import numpy as np

from rdfp.dataset.export.observation import NS, GripperWidthSeries, JointSeries, ObservationError

__all__ = ['ExtraFrameBuffer', 'FrameRateMeter', 'GripperWidthBuffer', 'JointStateBuffer', 'ObservationError',
           'is_compressed_topic', 'require_jpeg_decoder', 'rgb_from_compressed', 'rgb_from_image']

#: image_transport 규약 — 압축 영상 토픽은 base 이름 뒤에 ``/compressed`` 가 붙는다.
_COMPRESSED_SUFFIX = '/compressed'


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


def is_compressed_topic(topic: str) -> bool:
    """``sensor_msgs/CompressedImage`` 로 구독할 토픽인가 — image_transport 의 이름 규약으로 판정한다.

    수집 레코더가 받은 토픽(체크포인트의 카메라 토픽)이 곧 이것이다 — 펑션베이는
    ``/camera_image_aligned/compressed`` · ``/camera_image_2_aligned/compressed`` 다. 타입이 다른데
    ``Image`` 로 구독하면 ROS 2 는 연결만 안 하고 오류를 내지 않는다.
    """
    return topic.rstrip('/').endswith(_COMPRESSED_SUFFIX)


def require_jpeg_decoder() -> None:
    """압축 카메라를 쓸 때 PyAV 가 있는지 기동 시점에 확인한다(첫 프레임에서 죽지 않게)."""
    try:
        import av  # noqa: F401
    except ImportError as exc:
        raise ImportError('compressed camera topics need PyAV (`av`) — it is in the rdfp-train venv; '
                          'run the node through scripts/run_act_inference.sh') from exc


def rgb_from_compressed(fmt: str, data: bytes) -> np.ndarray:
    """``sensor_msgs/CompressedImage`` (JPEG) 에서 RGB ``(H, W, 3)`` uint8 배열을 만든다.

    ``format`` 이 JPEG 이 아니면 거부한다 — 레코더 ``mjpeg`` 경로가 JPEG 만 받으므로 그 밖의 형식으로
    학습한 데이터는 없다.
    """
    if 'jpeg' not in fmt.lower() and 'jpg' not in fmt.lower():
        raise ObservationError(f'unsupported compressed image format {fmt!r} (expected jpeg)')
    import av
    codec = av.CodecContext.create('mjpeg', 'r')
    try:
        frames = codec.decode(av.Packet(bytes(data)))
    except av.error.FFmpegError as exc:      # 깨진 JPEG
        raise ObservationError(f'jpeg decode failed: {exc}') from exc
    if not frames:
        raise ObservationError('jpeg decode produced no frame')
    return np.ascontiguousarray(frames[0].to_ndarray(format='rgb24'))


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


class ExtraFrameBuffer:
    """추가 카메라(손목 등)의 최근 프레임 — 기준 프레임 시각에 짝을 고른다.

    규칙은 export(``frame_clock.pair_frames``)와 같다: 기준 프레임 stamp **이하**인 마지막
    프레임(같은 시각이거나 바로 앞)이고, 시차가 ``max_lag_sec`` 를 넘으면 짝이 없다. 미래
    프레임은 쓰지 않는다 — 학습 샘플도 그렇게 만들었다.

    두 카메라가 같은 tick 에 찍혀도 **도착 순서는 정해져 있지 않다.** 기준 프레임이 먼저 오면
    같은 시각의 짝이 아직 없으므로, 노드는 :meth:`reached` 가 참이 될 때까지 잠깐 기다린다 —
    안 기다리면 학습(시차 0)과 달리 늘 한 프레임 앞 영상을 먹이게 된다.

    프레임 내용(``payload``)은 모르는 값으로 둔다 — 노드는 ROS 메시지를 그대로 넣고, 고른
    것만 RGB 로 바꾼다.
    """

    def __init__(self, depth: int = 8) -> None:
        if depth < 1:
            raise ValueError(f'depth must be >= 1, got {depth}')
        self._buf: collections.deque = collections.deque(maxlen=depth)

    def __len__(self) -> int:
        return len(self._buf)

    def clear(self) -> None:
        self._buf.clear()

    def push(self, stamp_sec: float, payload) -> None:
        ns = int(round(stamp_sec * NS))
        if self._buf and ns <= self._buf[-1][0]:
            if ns == self._buf[-1][0]:
                return                       # 같은 프레임이 두 번 왔다
            self._buf.clear()                # 시계가 되감겼다
        self._buf.append((ns, payload))

    def latest_sec(self) -> Optional[float]:
        return self._buf[-1][0] / NS if self._buf else None

    def reached(self, t: float) -> bool:
        """``t`` 이상인 프레임을 받았는가 — 그러면 ``t`` 의 짝이 더는 바뀌지 않는다."""
        return bool(self._buf) and self._buf[-1][0] >= int(round(t * NS))

    def pick(self, t: float, max_lag_sec: float) -> tuple:
        """``(payload, 시차 초)``. 짝이 없으면 :class:`ObservationError`."""
        target = int(round(t * NS))
        chosen = None
        for ns, payload in reversed(self._buf):
            if ns <= target:
                chosen = (ns, payload)
                break
        if chosen is None:
            raise ObservationError(f'no extra-camera frame at or before {t:.3f}s')
        lag = (target - chosen[0]) / NS
        if lag > max_lag_sec:
            raise ObservationError(f'extra-camera frame lags {lag * 1000:.0f} ms (> {max_lag_sec * 1000:.0f} ms)')
        return chosen[1], lag
