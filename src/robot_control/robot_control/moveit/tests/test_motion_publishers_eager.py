"""R1 · R2 발행자는 생성자에서 만든다 — 첫 연산이 녹화에서 빠지지 않게 (2026-12-18).

발행자를 첫 발행 때 만들면, QoS 가 VOLATILE 이라 그 첫 메시지는 rosbag 구독이 아직 연결되기
전이라 사라진다. 펑션베이 수집 두 회차의 첫 에피소드가 첫 접근 이동의 궤적 · 이벤트를 둘 다
잃어, export 레이블이 그 약 10 초 동안 시작 자세에 머물렀다(실제 팔은 0.9 rad 움직였다).
"""
from __future__ import annotations

import ast
import inspect

import pytest

pytest.importorskip('rclpy')

from robot_control.moveit import move_group_jgpc_client, move_group_jtc_client  # noqa: E402
from robot_control.moveit import trajectory_streamer  # noqa: E402
from robot_control.moveit.motion_event_publisher import MOTION_EVENT_TOPIC  # noqa: E402
from robot_control.moveit.motion_trajectory_publisher import MOTION_TRAJECTORY_TOPIC  # noqa: E402


@pytest.fixture
def node():
    import rclpy
    context = rclpy.Context()
    rclpy.init(context=context)
    n = rclpy.create_node('test_motion_publishers_eager', context=context)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown(context=context)


def _published_topics(node) -> set:
    names = node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
    return {name.lstrip('/') for name, _types in names}


def test_streamer_creates_motion_publishers_up_front(node) -> None:
    trajectory_streamer.TrajectoryStreamer(node, joint_names=['j1'])
    topics = _published_topics(node)
    assert MOTION_TRAJECTORY_TOPIC.lstrip('/') in topics
    assert MOTION_EVENT_TOPIC.lstrip('/') in topics


def test_streamer_without_recording_creates_no_motion_publishers(node) -> None:
    """재생(`record_motion=False`)은 녹화 중인 bag 에 R1 · R2 를 내면 안 된다 — 발행자도 없다."""
    trajectory_streamer.TrajectoryStreamer(node, joint_names=['j1'], record_motion=False)
    topics = _published_topics(node)
    assert MOTION_TRAJECTORY_TOPIC.lstrip('/') not in topics
    assert MOTION_EVENT_TOPIC.lstrip('/') not in topics


def _init_calls(cls) -> set:
    """``__init__`` 이 부르는 이름들(함수 · 메서드)."""
    tree = ast.parse(inspect.getsource(cls.__init__).lstrip().replace('\n    ', '\n'))
    names = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Call):
            f = n.func
            names.add(f.attr if isinstance(f, ast.Attribute) else getattr(f, 'id', ''))
    return names


def test_jtc_client_creates_motion_publishers_in_init() -> None:
    calls = _init_calls(move_group_jtc_client.MoveGroupJtcClient)
    assert {'MotionTrajectoryPublisher', 'MotionEventPublisher'} <= calls


def test_jgpc_client_creates_streamer_and_event_publisher_in_init() -> None:
    calls = _init_calls(move_group_jgpc_client.MoveGroupJgpcClient)
    assert {'MotionEventPublisher', '_get_streamer'} <= calls
