"""스트리밍 백엔드(펑션베이)의 어댑터 출력 — 보간 · velocity 0 · 끝에서 멈춤 · 비활성 정지.

`Node.__init__` 을 피하고 메서드만 빌려 쓴다 — 시뮬레이터 없이 출력 형식과 시점만 본다.
"""
from __future__ import annotations

import pytest

pytest.importorskip('rclpy')

from sensor_msgs.msg import JointState  # noqa: E402

from robot_control.target_adapter.core import CommandMemory  # noqa: E402
from robot_control.target_adapter.node import JointTargetAdapter  # noqa: E402

NAMES = [f'panda_joint{i}' for i in range(1, 8)]


class _Pub:
    def __init__(self) -> None:
        self.sent = []

    def publish(self, msg) -> None:
        self.sent.append(msg)


class _Clock:
    class _Now:
        def to_msg(self):
            from builtin_interfaces.msg import Time
            return Time()

    def now(self):
        return self._Now()


class _Stub:
    """스트리밍에 필요한 상태만 갖춘 대역. ``t`` 가 지금 시각이다."""

    def __init__(self, gravity=None) -> None:
        self.t = 0.0
        self.active = True
        self.streaming = True
        self.command_format = 'joint_state'
        self.stream_tail = 0.2
        self.joint_names = list(NAMES)
        self.memory = CommandMemory()
        self.arm_pub = _Pub()
        self._gravity = gravity

    def _now(self) -> float:
        return self.t

    def get_clock(self):
        return _Clock()

    _on_stream = JointTargetAdapter._on_stream
    _build_command = JointTargetAdapter._build_command
    _hold = JointTargetAdapter._hold


def _plan(stub: _Stub) -> None:
    """0 s 에 0 rad 에서 출발해 1 s 에 0.1 rad 에 닿는 궤적을 기억시킨다."""
    stub.memory.record(0.0, [0.0] * 7, [0.5, 1.0], [[0.05] * 7, [0.1] * 7])


def test_streams_the_interpolated_pose_with_zero_velocity() -> None:
    stub = _Stub()
    _plan(stub)
    stub.t = 0.25
    stub._on_stream()
    msg = stub.arm_pub.sent[-1]
    assert isinstance(msg, JointState)
    assert list(msg.name) == NAMES
    assert list(msg.position) == pytest.approx([0.025] * 7)
    assert list(msg.velocity) == [0.0] * 7, 'velocity 를 비우면 펑션베이가 명령을 버린다'


def test_stops_publishing_past_the_end_of_the_trajectory() -> None:
    """펑션베이 팔은 마지막 지령을 붙든다 — 끝난 뒤에도 내면 트윈 이동과 싸운다."""
    stub = _Stub()
    _plan(stub)
    stub.t = 1.1
    stub._on_stream()
    assert list(stub.arm_pub.sent[-1].position) == pytest.approx([0.1] * 7)
    count = len(stub.arm_pub.sent)
    stub.t = 1.3
    stub._on_stream()
    assert len(stub.arm_pub.sent) == count


def test_nothing_is_sent_while_inactive_or_before_targets() -> None:
    stub = _Stub()
    stub._on_stream()
    _plan(stub)
    stub.active = False
    stub.t = 0.5
    stub._on_stream()
    assert stub.arm_pub.sent == []


def test_deactivation_holds_the_current_pose_once() -> None:
    stub = _Stub()
    _plan(stub)
    stub.t = 0.5
    stub._hold()
    assert len(stub.arm_pub.sent) == 1
    assert list(stub.arm_pub.sent[0].position) == pytest.approx([0.05] * 7)
    assert stub.memory.empty
    stub.active = True
    stub._on_stream()
    assert len(stub.arm_pub.sent) == 1


def test_gravity_offset_is_applied_to_every_command() -> None:
    class _Gravity:
        def compensate(self, q):
            return [v + 0.001 for v in q]

    stub = _Stub(gravity=_Gravity())
    _plan(stub)
    stub.t = 1.0
    stub._on_stream()
    assert list(stub.arm_pub.sent[-1].position) == pytest.approx([0.101] * 7)
