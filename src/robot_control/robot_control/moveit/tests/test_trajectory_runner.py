"""``JointTrajectoryRunner`` — 관절 궤적 한 건을 수집 때와 같은 실행기로.

Isaac 은 다점 궤적을 JTC 에 그대로, 펑션베이는 스트리머로 보간 · 보상해서 낸다. 어긋나면 에러가
아니라 "팔이 계단으로 간다" · "처진 채 선다" 로만 나타나므로 각 경로의 메시지를 본다.
"""

from __future__ import annotations

from typing import Any

import threading
import time

import pytest

pytest.importorskip('rclpy', reason='requires ROS 2 runtime')

from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

from robot_control.moveit.joint_command_sink import DEFAULT_ARM_JOINTS  # noqa: E402
from robot_control.moveit.trajectory_runner import (  # noqa: E402
    JointTrajectoryRunner, build_joint_trajectory, trajectory_duration)


ARM = list(DEFAULT_ARM_JOINTS)


class _Pub:
    def __init__(self, msg_type: Any, topic: str) -> None:
        self.msg_type, self.topic, self.sent = msg_type, topic, []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg)


class _Logger:
    def info(self, *_a, **_k) -> None:
        pass

    warning = error = debug = info


class _Clock:
    def now(self) -> Any:
        class _Now:
            nanoseconds = 7 * 10**9

            def to_msg(self) -> Time:
                return Time(sec=7, nanosec=0)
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

    def get_logger(self) -> _Logger:
        return _Logger()


class _Offset:
    def compensate(self, q):
        return [v + 0.01 for v in q]


def _points(duration: float = 0.2):
    times = [0.0, duration]
    positions = [[0.0] * 7, [0.7] * 7]
    velocities = [[0.0] * 7, [0.0] * 7]
    return times, positions, velocities


def test_build_joint_trajectory_keeps_times_and_velocities():
    msg = build_joint_trajectory(ARM, [0.0, 1.25], [[0.0] * 7, [1.0] * 7], [[0.0] * 7, [0.5] * 7])
    assert list(msg.joint_names) == ARM and len(msg.points) == 2
    assert (msg.points[1].time_from_start.sec, msg.points[1].time_from_start.nanosec) == \
        (1, 250_000_000)
    assert list(msg.points[1].velocities) == [0.5] * 7
    assert trajectory_duration(msg) == pytest.approx(1.25)
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (0, 0)   # 받는 즉시 시작
    with pytest.raises(ValueError):
        build_joint_trajectory(ARM, [], [])
    with pytest.raises(ValueError):
        build_joint_trajectory(ARM, [0.0], [[0.0] * 7, [0.0] * 7])


def test_isaac_sends_the_whole_trajectory_to_the_controller_and_waits():
    """보간은 JTC 의 스플라인이 한다 — 수집 때와 같다. move_group 을 거치지 않는다."""
    node = _Node()
    runner = JointTrajectoryRunner(node, 'panda_isaac')
    assert runner.mode == 'jtc' and runner.topic == '/panda_arm_controller/joint_trajectory'
    assert runner.publish_rate is None and not runner.gravity_compensated
    times, positions, velocities = _points(0.05)
    assert runner.run_points(ARM, times, positions, velocities, threading.Event()) is True
    msg = node.pubs[0].sent[0]
    assert isinstance(msg, JointTrajectory) and len(msg.points) == 2
    assert list(msg.points[1].positions) == pytest.approx([0.7] * 7)


def test_isaac_run_returns_false_when_stopped_and_hold_sends_one_point():
    node = _Node()
    runner = JointTrajectoryRunner(node, 'panda_isaac')
    ev = threading.Event()
    ev.set()
    times, positions, velocities = _points(5.0)
    assert runner.run_points(ARM, times, positions, velocities, ev) is False
    runner.hold(ARM, [0.3] * 7)
    held = node.pubs[0].sent[-1]
    assert len(held.points) == 1 and list(held.points[0].positions) == pytest.approx([0.3] * 7)


@pytest.fixture
def ros_node():
    """전용 context 의 실제 노드 — 스트리머가 `rclpy.node.Node` 인지 확인한다."""
    import rclpy

    context = rclpy.Context()
    rclpy.init(context=context)
    n = rclpy.create_node('test_trajectory_runner', context=context)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown(context=context)


def test_functionbay_streams_at_the_profile_rate_with_compensation_and_no_motion_record(ros_node):
    """50 Hz 로 보간하고 중력 보상을 얹는다. 재생이 R1 · R2 를 내면 다음 녹화가 오염된다."""
    runner = JointTrajectoryRunner(ros_node, 'panda_functionbay', gravity_compensator=_Offset())
    assert runner.mode == 'jgpc' and runner.topic == '/input/panda_joint'
    assert runner.publish_rate == pytest.approx(50.0) and runner.gravity_compensated
    streamer = runner._streamer
    sent: list[Any] = []
    streamer._publisher.publish = sent.append
    times, positions, velocities = _points(0.2)
    assert runner.run_points(ARM, times, positions, velocities, threading.Event()) is True
    assert len(sent) == 11                                            # 0.2 s × 50 Hz + 1
    assert all(isinstance(m, JointState) for m in sent)
    assert list(sent[-1].position) == pytest.approx([0.71] * 7)
    assert list(sent[-1].velocity) == [0.0] * 7
    assert streamer._motion_pub is None                               # R1 을 안 냈다
    assert ros_node.count_publishers('/motion/trajectory') == 0
    assert ros_node.count_publishers('/motion/event') == 0
    runner.hold(ARM, [0.0] * 7)                                       # 스트리밍은 세울 일이 없다
    assert len(sent) == 11
    runner.close()


def test_functionbay_schedules_on_the_node_clock(ros_node):
    """스트리머 일정은 노드의 ROS 시계로 잡는다 — 재생기가 연산 시작을 잡는 시계와 같다."""
    runner = JointTrajectoryRunner(ros_node, 'panda_functionbay', gravity_compensator=_Offset())
    seen: dict[str, Any] = {}

    def _stream(_trajectory, **kwargs):
        seen.update(kwargs)
        return 0
    runner._streamer.stream = _stream
    times, positions, velocities = _points(0.2)
    runner.run_points(ARM, times, positions, velocities, threading.Event())
    now = ros_node.get_clock().now().nanoseconds * 1e-9
    assert seen['clock']() == pytest.approx(now, abs=0.5)
    runner.close()


def test_streamer_catches_up_after_a_pause(ros_node):
    """시계가 1.5 s 앞으로 뛰면(시스템 정지) 늦은 명령을 몰아 보내 일정을 되찾는다.

    단조 시계로 잡으면 정지 시간만큼 나머지가 밀린 채 끝까지 간다(펑션베이 plan-exec 실측).
    """
    runner = JointTrajectoryRunner(ros_node, 'panda_functionbay', gravity_compensator=_Offset())
    streamer = runner._streamer
    sent: list[Any] = []
    jump = {'offset': 0.0}

    def _publish(msg):
        sent.append(msg)
        if len(sent) == 5:
            jump['offset'] = 1.5                                      # 정지 — 벽시계만 앞섰다
    streamer._publisher.publish = _publish
    times, positions, velocities = _points(2.0)
    trajectory = build_joint_trajectory(ARM, times, positions, velocities)
    from moveit_msgs.msg import RobotTrajectory
    started = time.monotonic()
    streamer.stream(RobotTrajectory(joint_trajectory=trajectory), publish_rate=50.0,
                    clock=lambda: time.monotonic() + jump['offset'])
    elapsed = time.monotonic() - started
    assert len(sent) == 101                                           # 빠뜨린 명령은 없다
    assert 0.3 < elapsed < 1.0                                        # 2.0 s 가 아니라 약 0.5 s
    runner.close()


def test_close_releases_the_publishers():
    node = _Node()
    runner = JointTrajectoryRunner(node, 'panda_isaac')
    runner.close()
    runner.close()
    assert node.destroyed == node.pubs


# ----- servo 설정값 순차 전송 (teleop 레이블 통일 P6) --------------------------------

class _WallClock:
    """단조 시계를 ROS 시계처럼 낸다 — 보낸 간격을 잰다."""

    def now(self) -> Any:
        class _Now:
            nanoseconds = time.monotonic_ns()
        return _Now()


class _WallNode(_Node):
    def get_clock(self) -> _WallClock:
        return _WallClock()


class _StampedPub(_Pub):
    def publish(self, msg: Any) -> None:
        self.sent.append((time.monotonic(), msg))


class _StampedNode(_WallNode):
    def create_publisher(self, msg_type: Any, topic: str, qos: Any) -> _Pub:
        pub = _StampedPub(msg_type, topic)
        self.pubs.append(pub)
        return pub


def test_isaac_setpoints_go_one_point_at_a_time_like_the_servo_relay():
    """수집 때 relay 가 넘긴 모양 — 설정값마다 단일점, `time_from_start` = servo 주기."""
    node = _StampedNode()
    runner = JointTrajectoryRunner(node, 'panda_isaac')
    times = [0.0, 0.034, 0.068, 0.102]
    positions = [[0.1 * i] * 7 for i in range(4)]
    t_call = time.monotonic()
    assert runner.run_setpoints(ARM, times, positions, threading.Event(), lead_sec=0.034) is True
    sent = node.pubs[0].sent
    assert len(sent) == 4
    for (t_sent, msg), t, q in zip(sent, times, positions):
        assert len(msg.points) == 1
        assert list(msg.points[0].positions) == pytest.approx(q)
        assert (msg.points[0].time_from_start.sec,
                msg.points[0].time_from_start.nanosec) == (0, 34_000_000)
        assert t_sent - t_call == pytest.approx(t, abs=0.015)
    # 마지막 목표에 닿을 때(마지막 송신 + lead)까지 기다린 뒤 돌아온다
    assert time.monotonic() - sent[-1][0] >= 0.034 - 0.005


def test_isaac_setpoints_wait_for_start_at_and_stop_midway():
    node = _StampedNode()
    runner = JointTrajectoryRunner(node, 'panda_isaac')
    start_at = time.monotonic() + 0.1
    runner.run_setpoints(ARM, [0.0], [[0.0] * 7], threading.Event(), lead_sec=0.0,
                         start_at=start_at)
    assert node.pubs[0].sent[0][0] >= start_at - 0.003

    ev = threading.Event()
    threading.Timer(0.15, ev.set).start()
    times = [0.05 * i for i in range(20)]           # 1 s 분량
    ok = runner.run_setpoints(ARM, times, [[0.0] * 7] * 20, ev, lead_sec=0.034)
    assert ok is False
    assert 2 <= len(node.pubs[0].sent) - 1 <= 5     # 멈춘 뒤로는 보내지 않는다


def _fb_runner(ros_node):
    """펑션베이 실행기 — 스트리머가 실제 노드를 요구하므로 ``ros_node`` 로 만들고, 시계와 설정값
    발행자만 단조 시계 · 보낸 시각을 적는 대용으로 바꾼다. 보상기를 일부러 줘서 설정값에는
    얹지 않는다는 것을 본다."""
    runner = JointTrajectoryRunner(ros_node, 'panda_functionbay', gravity_compensator=_Offset())
    runner._ros_seconds = time.monotonic
    pub = _StampedPub(JointState, '/input/panda_joint')
    runner._setpoint_publisher = pub
    return runner, pub


def test_functionbay_setpoints_go_out_like_the_servo_bridge(ros_node):
    """수집 때 bridge 가 낸 모양 — 설정값마다 JointState 하나, velocity 0, 보간 · 보상 없음."""
    runner, pub = _fb_runner(ros_node)
    times = [0.0, 0.034, 0.068, 0.102]
    positions = [[0.1 * i] * 7 for i in range(4)]
    t_call = time.monotonic()
    assert runner.run_setpoints(ARM, times, positions, threading.Event(), lead_sec=0.0) is True
    assert len(pub.sent) == 4 and runner.last_skipped_setpoints == 0
    for (t_sent, msg), t, q in zip(pub.sent, times, positions):
        assert list(msg.name) == ARM
        assert list(msg.position) == pytest.approx(q)          # 보상(+0.01)이 없다
        assert list(msg.velocity) == [0.0] * 7                 # 비우면 시뮬레이터가 버린다
        assert list(msg.effort) == []
        assert t_sent - t_call == pytest.approx(t, abs=0.015)
    runner._setpoint_publisher = None
    runner.close()


def test_functionbay_setpoint_publisher_is_made_once_and_released(ros_node):
    runner = JointTrajectoryRunner(ros_node, 'panda_functionbay', load_gravity=False)
    before = ros_node.count_publishers('/input/panda_joint')       # 스트리머 것
    runner.run_setpoints(ARM, [0.0], [[0.0] * 7], threading.Event(), lead_sec=0.0)
    runner.run_setpoints(ARM, [0.0], [[0.0] * 7], threading.Event(), lead_sec=0.0)
    assert ros_node.count_publishers('/input/panda_joint') == before + 1
    runner.close()
    assert ros_node.count_publishers('/input/panda_joint') == 0


def test_functionbay_setpoints_are_reordered_to_the_command_channel(ros_node):
    runner, pub = _fb_runner(ros_node)
    rev = list(reversed(ARM))
    runner.run_setpoints(rev, [0.0], [[float(i) for i in range(7)]], threading.Event(),
                         lead_sec=0.0)
    msg = pub.sent[0][1]
    assert list(msg.name) == ARM
    assert list(msg.position) == [6.0, 5.0, 4.0, 3.0, 2.0, 1.0, 0.0]
    with pytest.raises(ValueError, match='do not match'):
        runner.run_setpoints(ARM[:6], [0.0], [[0.0] * 6], threading.Event(), lead_sec=0.0)


def test_functionbay_skips_setpoints_that_are_already_past(ros_node):
    """시스템이 멈췄다 풀리면 지난 설정값은 버리고 지금의 최신 하나만 낸다 — 시뮬레이터는 보간하지
    않아 몰아 보낸 것 중 마지막만 의미가 있다."""
    runner, pub = _fb_runner(ros_node)
    start_at = time.monotonic() - 0.2                  # 0.2 s 늦게 시작했다
    times = [0.034 * i for i in range(10)]             # 0.000 ~ 0.306
    positions = [[0.01 * i] * 7 for i in range(10)]
    assert runner.run_setpoints(ARM, times, positions, threading.Event(), lead_sec=0.0,
                                start_at=start_at) is True
    # 0.170 까지는 지났다 — 0.170(i=5)만 내고 그 앞 다섯은 건너뛴 뒤 나머지는 제때 낸다
    assert runner.last_skipped_setpoints == 5
    assert [round(m.position[0], 2) for _, m in pub.sent] == [0.05, 0.06, 0.07, 0.08, 0.09]


def test_functionbay_setpoints_stop_midway_and_hold_does_nothing(ros_node):
    runner, pub = _fb_runner(ros_node)
    ev = threading.Event()
    threading.Timer(0.15, ev.set).start()
    times = [0.05 * i for i in range(20)]
    assert runner.run_setpoints(ARM, times, [[0.0] * 7] * 20, ev, lead_sec=0.0) is False
    n = len(pub.sent)
    assert 2 <= n <= 5
    runner.hold(ARM, [0.0] * 7)                        # 마지막 명령에 선다 — 보낼 것이 없다
    assert len(pub.sent) == n
