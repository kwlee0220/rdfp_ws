"""``JointCommandSink`` — 관절 위치 하나를 백엔드 arm 명령 채널로.

백엔드마다 채널 · 형식이 다르고 어긋나면 에러가 아니라 "팔이 안 움직인다" 로만 나타나므로,
세 형식(JTC 궤적 · 펑션베이 JointState · JGPC 배열)을 각각 본다.
"""

from __future__ import annotations

from typing import Any

import pytest

pytest.importorskip('rclpy', reason='requires ROS 2 runtime')

from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

from robot_control.moveit.joint_command_sink import (  # noqa: E402
    DEFAULT_ARM_JOINTS, JointCommandSink, MissingJointsError, select_arm_positions)


ARM = list(DEFAULT_ARM_JOINTS)


class _Pub:
    def __init__(self, msg_type: Any, topic: str) -> None:
        self.msg_type, self.topic, self.sent = msg_type, topic, []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg)


class _Clock:
    def now(self) -> Any:
        class _Now:
            def to_msg(self) -> Time:
                return Time(sec=5, nanosec=6)
        return _Now()


class _Node:
    def __init__(self) -> None:
        self.pubs: list[_Pub] = []
        self.destroyed: list[_Pub] = []

    def create_publisher(self, msg_type: Any, topic: str, qos: Any) -> _Pub:
        pub = _Pub(msg_type, topic)
        self.pubs.append(pub)
        return pub

    def destroy_publisher(self, pub: _Pub) -> None:
        self.destroyed.append(pub)

    def get_clock(self) -> _Clock:
        return _Clock()


class _Offset:
    """``GravityCompensator.compensate`` 대용 — 모든 관절에 +0.01."""

    def compensate(self, q):
        return [v + 0.01 for v in q]


def _recorded():
    """``/joint_states`` 처럼 순서가 다르고 손가락이 섞인 입력."""
    names = ['panda_finger_joint1'] + list(reversed(ARM))
    positions = [0.04] + [float(7 - i) * 0.1 for i in range(7)]   # joint7=0.7 … joint1=0.1
    return names, positions


def test_select_arm_positions_reorders_and_drops_fingers():
    names, positions = _recorded()
    assert select_arm_positions(names, positions, ARM) == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])


def test_select_arm_positions_rejects_missing_joints():
    """일부만 보내면 나머지 관절이 엉뚱한 값을 받는다 — 거부한다."""
    with pytest.raises(MissingJointsError, match='panda_joint7'):
        select_arm_positions(ARM[:6], [0.0] * 6, ARM)
    with pytest.raises(ValueError):
        select_arm_positions(ARM, [0.0] * 6, ARM)


def test_isaac_sends_a_one_point_trajectory_to_the_controller():
    node = _Node()
    sink = JointCommandSink(node, 'panda_isaac')
    assert sink.mode == 'jtc' and sink.topic == '/panda_arm_controller/joint_trajectory'
    assert not sink.gravity_compensated
    names, positions = _recorded()
    sink.send(names, positions)
    pub = node.pubs[0]
    assert pub.msg_type is JointTrajectory
    msg = pub.sent[0]
    assert list(msg.joint_names) == ARM
    assert len(msg.points) == 1
    assert list(msg.points[0].positions) == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
    assert msg.points[0].time_from_start.sec == 0 and msg.points[0].time_from_start.nanosec == 0


def test_functionbay_sends_joint_state_with_zero_velocity_and_compensation():
    """빈 ``velocity`` 는 시뮬레이터가 통째로 버린다. 측정값에는 보상 오프셋을 얹는다."""
    node = _Node()
    sink = JointCommandSink(node, 'panda_functionbay', gravity_compensator=_Offset())
    assert sink.mode == 'jgpc' and sink.topic == '/input/panda_joint'
    assert sink.gravity_compensated
    names, positions = _recorded()
    sink.send(names, positions)
    pub = node.pubs[0]
    assert pub.msg_type is JointState
    msg = pub.sent[0]
    assert list(msg.name) == ARM
    assert list(msg.position) == pytest.approx([0.11, 0.21, 0.31, 0.41, 0.51, 0.61, 0.71])
    assert list(msg.velocity) == [0.0] * 7
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (5, 6)


def test_mock_jgpc_sends_a_bare_array_in_command_order():
    """``Float64MultiArray`` 에는 이름이 없다 — 배열 순서가 계약이다."""
    node = _Node()
    sink = JointCommandSink(node, 'panda_mock_jgpc', load_gravity=False)
    names, positions = _recorded()
    sink.send_joint_state(JointState(name=names, position=positions))
    pub = node.pubs[0]
    assert pub.msg_type is Float64MultiArray
    assert list(pub.sent[0].data) == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])


def test_close_destroys_the_publisher_once():
    node = _Node()
    sink = JointCommandSink(node, 'panda_isaac')
    sink.close()
    sink.close()
    assert node.destroyed == node.pubs
