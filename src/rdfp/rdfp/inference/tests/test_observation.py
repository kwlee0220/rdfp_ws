"""observation — 영상 변환 · 관절/그리퍼 버퍼 · 주기 측정 (ROS · torch 없음)."""
from __future__ import annotations

import math

import numpy as np
import pytest

from rdfp.inference.observation import (
    ExtraFrameBuffer, FrameRateMeter, GripperWidthBuffer, JointStateBuffer, ObservationError, is_compressed_topic,
    rgb_from_compressed, rgb_from_image)

ARM = tuple(f'panda_joint{i}' for i in range(1, 8))


def test_rgb8_passes_through_and_bgr8_is_flipped():
    img = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    out = rgb_from_image('rgb8', 2, 3, 9, img.tobytes())
    np.testing.assert_array_equal(out, img)
    # 쓰기 가능해야 torch.from_numpy 가 경고하지 않는다
    assert out.flags.writeable
    out = rgb_from_image('bgr8', 2, 3, 9, img.tobytes())
    np.testing.assert_array_equal(out, img[:, :, ::-1])
    assert out.flags.writeable


def test_row_padding_is_dropped():
    img = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    padded = np.zeros((2, 12), dtype=np.uint8)
    padded[:, :9] = img.reshape(2, 9)
    np.testing.assert_array_equal(rgb_from_image('rgb8', 2, 3, 12, padded.tobytes()), img)


def test_unsupported_or_short_image_is_rejected():
    with pytest.raises(ObservationError):
        rgb_from_image('mono8', 2, 3, 3, bytes(6))
    with pytest.raises(ObservationError):
        rgb_from_image('rgb8', 2, 3, 9, bytes(10))


def test_joint_buffer_selects_by_name_and_interpolates():
    buf = JointStateBuffer(ARM)
    names = ['panda_finger_joint1'] + list(reversed(ARM))
    buf.push(1.0, names, [0.04] + [float(i) for i in range(7, 0, -1)])       # joint k = k
    buf.push(1.1, names, [0.04] + [float(i) + 1.0 for i in range(7, 0, -1)])
    assert buf.at(1.0) == pytest.approx(tuple(float(k) for k in range(1, 8)))
    assert buf.at(1.05) == pytest.approx(tuple(k + 0.5 for k in range(1, 8)))
    assert buf.at(2.0) == pytest.approx(tuple(k + 1.0 for k in range(1, 8)))  # 범위 밖은 끝 값 유지


def test_joint_buffer_skips_messages_without_arm_joints():
    buf = JointStateBuffer(ARM)
    assert not buf.push(1.0, ['panda_finger_joint1'], [0.04])
    with pytest.raises(ObservationError):
        buf.at(1.0)


def test_joint_buffer_restarts_on_clock_rewind():
    buf = JointStateBuffer(ARM, horizon_sec=2.0)
    buf.push(100.0, ARM, [1.0] * 7)
    buf.push(5.0, ARM, [2.0] * 7)          # sim 시계 되감김 — 옛 값을 버린다
    assert len(buf) == 1
    assert buf.at(5.0) == pytest.approx((2.0,) * 7)


def test_gripper_width_nearest_and_nan_when_empty():
    buf = GripperWidthBuffer()
    assert math.isnan(buf.at(1.0))
    buf.push(1.0, 0.08)
    buf.push(1.1, 0.02)
    assert buf.at(1.04) == pytest.approx(0.08)
    assert buf.at(1.06) == pytest.approx(0.02)


def test_frame_rate_meter():
    meter = FrameRateMeter(5)
    for i in range(4):
        meter.push(10.0 + i * 0.1)
    assert not meter.ready
    meter.push(10.4)
    assert meter.ready
    assert meter.hz() == pytest.approx(10.0)
    meter.push(10.6)                       # 한 프레임 누락
    assert meter.hz() == pytest.approx(4 / 0.5)


# ── 추가 카메라 짝짓기 (손목, 2026-12-15) ──────────────────────────────────────

def test_extra_frame_same_stamp_is_paired():
    buf = ExtraFrameBuffer()
    for i in range(3):
        buf.push(10.0 + 0.1 * i, f'w{i}')
    assert buf.reached(10.2)
    assert buf.pick(10.2, 0.15) == ('w2', 0.0)


def test_extra_frame_never_from_the_future():
    buf = ExtraFrameBuffer()
    buf.push(10.0, 'w0')
    buf.push(10.1, 'w1')
    # 기준 프레임 10.05 — 10.1 은 미래라 쓰지 않는다
    payload, lag = buf.pick(10.05, 0.15)
    assert payload == 'w0' and abs(lag - 0.05) < 1e-9
    # 짝이 아직 안 온 시각: reached 가 거짓이라 노드가 기다린다
    assert not buf.reached(10.2)


def test_extra_frame_lag_limit_and_empty():
    buf = ExtraFrameBuffer()
    with pytest.raises(ObservationError):
        buf.pick(10.0, 0.15)
    buf.push(10.0, 'w0')
    with pytest.raises(ObservationError, match='lags'):
        buf.pick(10.2, 0.15)
    with pytest.raises(ObservationError, match='at or before'):
        buf.pick(9.9, 0.15)


def test_extra_frame_buffer_resets_on_clock_rewind():
    buf = ExtraFrameBuffer(depth=4)
    buf.push(100.0, 'old')
    buf.push(100.0, 'dup')          # 같은 프레임은 무시
    assert buf.pick(100.0, 0.1)[0] == 'old'
    buf.push(1.0, 'new')            # Isaac 재시작 — 옛 프레임을 버린다
    assert len(buf) == 1 and buf.latest_sec() == 1.0


# ----- 압축 카메라 (펑션베이, 2026-12-17) -------------------------------------------------------

def test_compressed_topics_are_told_apart_by_the_image_transport_suffix():
    """펑션베이 레코더가 받은 토픽은 CompressedImage, Isaac · mock 은 Image 로 구독해야 한다."""
    assert is_compressed_topic('/camera_image_aligned/compressed')
    assert is_compressed_topic('/camera_image_2_aligned/compressed')
    assert not is_compressed_topic('/isaac/camera/image_raw')
    assert not is_compressed_topic('/isaac/wrist_camera/image_raw')
    assert not is_compressed_topic('/camera/compressed_raw')


def test_non_jpeg_compressed_formats_are_rejected():
    """레코더 mjpeg 경로는 JPEG 만 받으므로 다른 형식으로 학습한 데이터가 없다."""
    with pytest.raises(ObservationError, match='png'):
        rgb_from_compressed('png', b'\x89PNG')


def _jpeg_bytes(rgb: np.ndarray) -> bytes:
    av = pytest.importorskip('av')
    height, width = rgb.shape[:2]
    codec = av.CodecContext.create('mjpeg', 'w')
    codec.width, codec.height = width, height
    codec.pix_fmt = 'yuvj420p'
    codec.time_base = __import__('fractions').Fraction(1, 10)
    frame = av.VideoFrame.from_ndarray(rgb, format='rgb24').reformat(format='yuvj420p')
    return b''.join(bytes(p) for p in [*codec.encode(frame), *codec.encode(None)])


def test_jpeg_is_decoded_like_the_training_loader(tmp_path):
    """학습 로더(rdfp-train)는 레코더가 그대로 담은 JPEG 을 PyAV 로 열어 ``rgb24`` 로 푼다 — 같은 화소여야 한다."""
    av = pytest.importorskip('av')
    yy, xx = np.mgrid[0:48, 0:64]
    rgb = np.stack([xx * 4, yy * 5, (xx + yy) * 2], axis=-1).astype(np.uint8)
    data = _jpeg_bytes(rgb)

    out = rgb_from_compressed('jpeg', data)

    path = tmp_path / 'frame.jpg'
    path.write_bytes(data)
    with av.open(str(path)) as container:
        expected = next(container.decode(video=0)).to_ndarray(format='rgb24')
    assert out.shape == (48, 64, 3) and out.dtype == np.uint8
    np.testing.assert_array_equal(out, expected)
    assert out.flags.writeable
    # JPEG 손실 안에서 원본과 가깝다 — 색 채널이 뒤바뀌지 않았다는 확인
    assert np.abs(out.astype(int) - rgb.astype(int)).mean() < 4


def test_a_broken_jpeg_skips_the_frame_instead_of_crashing():
    pytest.importorskip('av')
    with pytest.raises(ObservationError):
        rgb_from_compressed('jpeg', b'\xff\xd8 not a jpeg')
