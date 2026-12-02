"""뷰어 이미지 구독 QoS — 발행자의 reliability 를 따른다 (2026-12-02).

Isaac raw 이미지(0.9 MB)를 BEST_EFFORT 로 받으면 절반 넘게 사라져 화면이 1~2 초씩 멈췄다.
반대로 BEST_EFFORT 발행자에 RELIABLE 로 구독하면 연결이 안 된다 — 그래서 발행자를 따른다.
"""
from __future__ import annotations

from typing import Iterator

from unittest.mock import patch

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('cv_bridge')

from rclpy.parameter import Parameter                                   # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy                     # noqa: E402
from sensor_msgs.msg import Image                                       # noqa: E402

from robot_control.camera import qos                                    # noqa: E402
from robot_control.camera.image_viewer_node import ImageViewerNode      # noqa: E402


@pytest.fixture(scope='module', autouse=True)
def _rclpy_session() -> Iterator[None]:
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture(autouse=True)
def _no_window() -> Iterator[None]:
    """OpenCV 창을 만들지 않는다 — 화면 없는 환경에서 죽는다."""
    with patch.object(ImageViewerNode, '_create_window'):
        yield


def _viewer(**params) -> ImageViewerNode:
    return ImageViewerNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


def _wait_subscribed(node: ImageViewerNode) -> None:
    for _ in range(60):
        if node._image_sub is not None:
            return
        rclpy.spin_once(node, timeout_sec=0.05)


@pytest.mark.parametrize('publisher, expected', [
    (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.RELIABLE),
    (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.BEST_EFFORT),
])
def test_viewer_follows_the_publisher(publisher, expected) -> None:
    helper = rclpy.create_node('viewer_qos_publisher')
    pub = helper.create_publisher(Image, '/image', QoSProfile(depth=1, reliability=publisher))
    node = _viewer()
    try:
        _wait_subscribed(node)
        assert node._image_sub is not None
        assert node._image_sub.qos_profile.reliability == expected
        assert node._image_sub.qos_profile.depth == 1          # 화면은 최신 한 장이면 된다
    finally:
        node.destroy_node()
        helper.destroy_publisher(pub)
        helper.destroy_node()


def test_auto_waits_for_a_publisher() -> None:
    """발행자 없이 정하면 BEST_EFFORT 로 굳는다 — 나타날 때까지 구독을 미룬다."""
    node = _viewer()
    try:
        assert node._image_sub is None
        assert node._qos_probe_timer is not None
    finally:
        node.destroy_node()


def test_explicit_setting_subscribes_at_once() -> None:
    node = _viewer(image_reliability='reliable', image_queue_depth=3)
    try:
        assert node._image_sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert node._image_sub.qos_profile.depth == 3
    finally:
        node.destroy_node()


def test_unknown_setting_is_rejected() -> None:
    with pytest.raises(ValueError, match='image_reliability'):
        _viewer(image_reliability='sometimes')


@pytest.mark.parametrize('setting, publishers, expected', [
    ('auto', ['reliable'], 'reliable'),
    ('auto', ['reliable', 'best_effort'], 'best_effort'),
    ('auto', [], 'best_effort'),
    ('best_effort', ['reliable'], 'best_effort'),
])
def test_choose_reliability(setting, publishers, expected) -> None:
    assert qos.choose_reliability(setting, publishers) == expected
