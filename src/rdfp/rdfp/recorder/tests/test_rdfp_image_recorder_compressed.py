#!/usr/bin/env python3

"""`RdfpImageRecorderNode` 의 **압축 이미지 처리**.

이 노드는 `sensor_msgs/Image` 와 `sensor_msgs/CompressedImage` 를 모두 받고, 무엇을
ffmpeg 에 넘길지는 `input_format` 이 따로 정한다. 여기서 지키는 것은 셋이다.

  ① 압축이 와도 `rawvideo` 면 **내부에서 디코드**해 raw 와 같은 경로로 흐른다
  ② `mjpeg` 면 디코드하지 않고 JPEG 바이트가 그대로 흐른다
  ③ 어긋난 조합(`mjpeg` + `Image`, JPEG 아닌 압축, 크기 불일치)은 **버리고 경고한다**
     — 예외를 올리면 콜백에서 터져 노드가 통째로 내려가고, 증상은 "그 노드만 조용히
     무응답" 이 된다

**두 타입을 같은 이름으로 함께 구독할 수는 없다** — RMW 가 두 번째를 거부하며 그때
rclpy 가 보여 주는 말은 *"invalid allocator"* 라 원인을 안 가리킨다. 그래서 노드는
발행자의 타입을 보고 **하나만** 건다. ④ 가 그것을 지킨다.
"""

from __future__ import annotations

from typing import Iterator

from unittest.mock import patch

import numpy as np
import pytest

pytest.importorskip('rclpy', reason='requires ROS 2 runtime')
cv2 = pytest.importorskip('cv2', reason='decode path needs OpenCV')

import rclpy                                                            # noqa: E402
from rclpy.parameter import Parameter                                   # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy                     # noqa: E402
from sensor_msgs.msg import CompressedImage, Image                      # noqa: E402

from rdfp.recorder import rdfp_image_recorder_node as node_module       # noqa: E402
from rdfp.recorder.rdfp_image_recorder_node import RdfpImageRecorderNode  # noqa: E402

WIDTH, HEIGHT = 16, 12


@pytest.fixture(scope='module', autouse=True)
def _rclpy_session() -> Iterator[None]:
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _make_node(tmp_path, **overrides) -> RdfpImageRecorderNode:
    params = [Parameter('output_dir', value=str(tmp_path)),
              Parameter('resolution', value=f'{WIDTH}x{HEIGHT}'),
              Parameter('fps', value=10)]
    params += [Parameter(k, value=v) for k, v in overrides.items()]
    return RdfpImageRecorderNode(parameter_overrides=params)


@pytest.fixture
def node(tmp_path) -> Iterator[RdfpImageRecorderNode]:
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path)
        try:
            yield n
        finally:
            n.destroy_node()


@pytest.fixture
def mjpeg_node(tmp_path) -> Iterator[RdfpImageRecorderNode]:
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, input_format='mjpeg')
        try:
            yield n
        finally:
            n.destroy_node()


def _jpeg(width: int = WIDTH, height: int = HEIGHT) -> bytes:
    """디코드하면 `width x height` 가 되는 JPEG."""
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    frame[:, :, 2] = 200                       # BGR 의 R 채널 — 색 변환 검증에 쓴다
    ok, buf = cv2.imencode('.jpg', frame)
    assert ok
    return buf.tobytes()


def _compressed(data: bytes, fmt: str = 'jpeg') -> CompressedImage:
    msg = CompressedImage()
    msg.format = fmt
    msg.data = data
    msg.header.stamp.sec = 100
    return msg


def _raw() -> Image:
    msg = Image()
    msg.width, msg.height = WIDTH, HEIGHT
    msg.encoding = 'bgr8'
    msg.step = WIDTH * 3
    msg.data = bytes(WIDTH * HEIGHT * 3)
    msg.header.stamp.sec = 100
    return msg


def _queued(node: RdfpImageRecorderNode) -> list:
    return [frame for _, frame in node._pending_queue]


# ----- ① rawvideo 로 오는 압축은 디코드된다 ----------------------------------


def test_compressed_is_decoded_into_ndarray(node) -> None:
    node._on_compressed_image(_compressed(_jpeg()))

    frames = _queued(node)
    assert len(frames) == 1
    assert isinstance(frames[0], np.ndarray), 'rawvideo 는 ndarray 를 기대한다'
    assert frames[0].shape == (HEIGHT, WIDTH, 3)


def test_decoded_frame_honours_rgb8(tmp_path) -> None:
    """`cv2.imdecode` 는 BGR 로 푼다 — rgb8 이면 뒤집어야 색이 맞다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, pixel_format='rgb8')
        try:
            n._on_compressed_image(_compressed(_jpeg()))
            frame = _queued(n)[0]
            # 원본은 BGR 의 R 채널(index 2)만 채웠다 — rgb8 이면 index 0 으로 와야 한다.
            assert frame[0, 0, 0] > 150 and frame[0, 0, 2] < 100
        finally:
            n.destroy_node()


def test_decoded_size_mismatch_is_dropped(node) -> None:
    node._on_compressed_image(_compressed(_jpeg(WIDTH * 2, HEIGHT)))

    assert _queued(node) == [], '해상도가 다르면 버린다'


def test_undecodable_payload_is_dropped_not_raised(node) -> None:
    node._on_compressed_image(_compressed(b'not a jpeg at all'))

    assert _queued(node) == []


# ----- ② mjpeg 는 바이트를 그대로 흘린다 -------------------------------------


def test_mjpeg_passes_bytes_through(mjpeg_node) -> None:
    payload = _jpeg()

    mjpeg_node._on_compressed_image(_compressed(payload))

    frames = _queued(mjpeg_node)
    assert frames == [payload], 'mjpeg 는 디코드하지 않는다'


# ----- ③ 어긋난 조합 ----------------------------------------------------------


def test_non_jpeg_compression_is_dropped(node) -> None:
    node._on_compressed_image(_compressed(b'\x89PNG\r\n', fmt='png'))

    assert _queued(node) == []


def test_raw_image_under_mjpeg_is_dropped(mjpeg_node) -> None:
    """raw 를 JPEG 으로 넘길 수 없다 — 막지 않으면 매 프레임 write 가 실패한다."""
    mjpeg_node._on_image(_raw())

    assert _queued(mjpeg_node) == []


# ----- ④ 타입은 발행자를 보고 정한다 ------------------------------------------


def test_mjpeg_knows_its_type_but_auto_waits_for_a_publisher(mjpeg_node) -> None:
    """`mjpeg` 는 타입을 이미 안다 — 그래도 `auto` 면 reliability 를 정하려고 발행자를 기다린다.

    2026-12-07 펑션베이 C-10: 발행자를 보기 전에 구독해 RELIABLE 발행자에 BEST_EFFORT 로 굳었다.
    """
    assert mjpeg_node._resolve_image_type() is CompressedImage
    assert mjpeg_node._image_sub is None
    assert mjpeg_node._type_probe_timer is not None


def test_mjpeg_with_an_explicit_reliability_subscribes_at_once(tmp_path) -> None:
    """명시값은 발행자와 무관하다 — 기다릴 것이 없다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, input_format='mjpeg', image_reliability='reliable')
        try:
            assert n._image_sub is not None
            assert n._image_sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE
            assert n._type_probe_timer is None
        finally:
            n.destroy_node()


def test_mjpeg_auto_follows_a_publisher_that_appears_later(tmp_path) -> None:
    """레코더가 먼저 뜨고 RELIABLE 발행자가 나중에 나타나면 RELIABLE 로 붙는다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, image_topic='late/image_raw', input_format='mjpeg')
        assert n._image_sub is None
        helper = rclpy.create_node('late_publisher_probe')
        pub = helper.create_publisher(CompressedImage, '/late/image_raw',
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        try:
            for _ in range(100):
                if n._image_sub is not None:
                    break
                rclpy.spin_once(n, timeout_sec=0.05)
            assert n._image_sub is not None
            assert n._image_sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE
            assert n._qos_reliability == 'reliable'
            assert n._type_probe_timer is None
        finally:
            helper.destroy_publisher(pub)
            helper.destroy_node()
            n.destroy_node()


def test_type_is_unknown_until_a_publisher_appears(node) -> None:
    """발행자가 없으면 구독하지 않고 타이머로 다시 본다 — 조용히 죽지 않는다."""
    assert node._image_sub is None
    assert node._type_probe_timer is not None


def test_publisher_type_selects_the_subscription(tmp_path) -> None:
    """압축 발행자가 있으면 `rawvideo` 라도 `CompressedImage` 를 구독한다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, image_topic='probe/image_raw')
        helper = rclpy.create_node('compressed_publisher_probe')
        pub = helper.create_publisher(CompressedImage, '/probe/image_raw', 1)
        try:
            for _ in range(50):
                if n._resolve_image_type() is CompressedImage:
                    break
                rclpy.spin_once(n, timeout_sec=0.05)
            n._subscribe_image()
            assert n._image_sub is not None
            assert n._image_sub.msg_type is CompressedImage
        finally:
            helper.destroy_publisher(pub)
            helper.destroy_node()
            n.destroy_node()


# ---------- 이미지 구독 reliability (2026-12-01) ----------
#
# Isaac raw 이미지(0.9 MB)를 BEST_EFFORT 로 받으니 16 %, RELIABLE 로 받으니 100 % 였다.
# 반대로 BEST_EFFORT 발행자에 RELIABLE 로 구독하면 연결 자체가 안 된다 — 그래서 발행자를 따른다.


@pytest.mark.parametrize('setting, publishers, expected', [
    ('auto', ['reliable'], 'reliable'),
    ('auto', ['reliable', 'reliable'], 'reliable'),
    ('auto', ['reliable', 'best_effort'], 'best_effort'),
    ('auto', ['unknown'], 'best_effort'),
    ('auto', [], 'best_effort'),
    ('reliable', ['best_effort'], 'reliable'),
    ('best_effort', ['reliable'], 'best_effort'),
])
def test_choose_reliability(setting, publishers, expected) -> None:
    assert node_module.choose_reliability(setting, publishers) == expected


@pytest.mark.parametrize('setting, publishers, expected', [
    ('auto', [], False),
    ('auto', ['reliable'], True),
    ('auto', ['unknown'], True),
    ('reliable', [], True),
    ('best_effort', [], True),
])
def test_ready_to_subscribe(setting, publishers, expected) -> None:
    """`auto` 만 발행자를 기다린다 — 발행자 없이 정하면 BEST_EFFORT 로 굳는다."""
    assert node_module.ready_to_subscribe(setting, publishers) is expected


def test_image_qos_sets_depth_and_reliability() -> None:
    qos = node_module.image_qos('reliable')
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.depth == node_module.DEFAULT_IMAGE_QUEUE_DEPTH == 50
    assert node_module.image_qos('reliable', 7).depth == 7
    assert node_module.image_qos('best_effort').reliability == ReliabilityPolicy.BEST_EFFORT


def _subscribe_against(tmp_path, publisher_reliability, **params):
    """`publisher_reliability` 로 발행하는 토픽에 레코더를 붙이고 구독 QoS 를 돌려준다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, image_topic='qos/image_raw', **params)
        helper = rclpy.create_node('qos_publisher_probe')
        pub = helper.create_publisher(Image, '/qos/image_raw',
                                      QoSProfile(depth=1, reliability=publisher_reliability))
        try:
            for _ in range(50):
                if n._resolve_image_type() is Image:
                    break
                rclpy.spin_once(n, timeout_sec=0.05)
            n._subscribe_image()
            return n._image_sub.qos_profile.reliability, n._qos_reliability
        finally:
            helper.destroy_publisher(pub)
            helper.destroy_node()
            n.destroy_node()


def test_reliable_publisher_gets_a_reliable_subscription(tmp_path) -> None:
    assert _subscribe_against(tmp_path, ReliabilityPolicy.RELIABLE) == (ReliabilityPolicy.RELIABLE, 'reliable')


def test_best_effort_publisher_keeps_best_effort(tmp_path) -> None:
    """RELIABLE 로 구독하면 BEST_EFFORT 발행자와 연결되지 않는다 — 조용한 0 프레임."""
    assert _subscribe_against(tmp_path, ReliabilityPolicy.BEST_EFFORT) == (
        ReliabilityPolicy.BEST_EFFORT, 'best_effort')


def test_explicit_setting_wins(tmp_path) -> None:
    assert _subscribe_against(tmp_path, ReliabilityPolicy.RELIABLE, image_reliability='best_effort') == (
        ReliabilityPolicy.BEST_EFFORT, 'best_effort')


def test_unknown_setting_is_rejected(tmp_path) -> None:
    with patch.object(node_module, 'FFMpegMp4Recorder'), pytest.raises(ValueError, match='image_reliability'):
        _make_node(tmp_path, image_reliability='sometimes')


def test_queue_depth_parameter_reaches_the_subscription(tmp_path) -> None:
    """RELIABLE 이어도 콜백이 큐 깊이만큼 밀리면 프레임이 덮인다 — 깊이가 실제 구독에 실려야 한다."""
    with patch.object(node_module, 'FFMpegMp4Recorder') as cls:
        cls.return_value.state = 'STOPPED'
        n = _make_node(tmp_path, image_topic='depth/image_raw', image_queue_depth=33)
        helper = rclpy.create_node('depth_publisher_probe')
        pub = helper.create_publisher(Image, '/depth/image_raw', 1)
        try:
            for _ in range(50):
                if n._resolve_image_type() is Image:
                    break
                rclpy.spin_once(n, timeout_sec=0.05)
            n._subscribe_image()
            assert n._image_sub.qos_profile.depth == 33
        finally:
            helper.destroy_publisher(pub)
            helper.destroy_node()
            n.destroy_node()


def test_zero_queue_depth_is_rejected(tmp_path) -> None:
    with patch.object(node_module, 'FFMpegMp4Recorder'), pytest.raises(ValueError, match='image_queue_depth'):
        _make_node(tmp_path, image_queue_depth=0)
