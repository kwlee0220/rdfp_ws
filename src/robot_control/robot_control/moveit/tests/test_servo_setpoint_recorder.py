"""servo_setpoint_recorder 시험 (teleop 레이블 통일 P1a).

가장 위험한 실패 셋을 본다.

1. **relay 가 기록 판정에 막히는 것** — Isaac 에서는 이 노드가 JTC 로 가는 유일한 길이라, 기록하지
   않는 메시지(다중점 · NaN)도 원본 그대로 전달돼야 한다. 막히면 teleop 이 멈춘다.
2. **목표 timestamp 를 틀리는 것** — servo 는 stamp 0 을 내므로 그것을 그대로 쓰면 1970 년이 되어
   적재가 에피소드 창 밖으로 **조용히** 버린다.
3. **기록이 실제 명령과 갈리는 것** — 펑션베이 브리지가 버리는 메시지를 기록하면 시뮬레이터로
   안 간 설정값이 레이블이 된다.
"""

from __future__ import annotations

import math

import pytest

pytest.importorskip('sensor_msgs', reason='requires ROS 2 runtime (sensor_msgs)')
pytest.importorskip('trajectory_msgs', reason='requires ROS 2 runtime (trajectory_msgs)')

from builtin_interfaces.msg import Duration                       # noqa: E402
from std_msgs.msg import Float64MultiArray                        # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

from robot_control.moveit import servo_setpoint_recorder as rec    # noqa: E402
from robot_control.moveit.servo_setpoint_recorder import ServoSetpointRecorder  # noqa: E402

JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
NS = 1_000_000_000


# ----- 순수 계산 -------------------------------------------------------------

def test_target_adds_time_from_start_to_a_nonzero_stamp():
    assert rec.trajectory_target_ns(50 * NS, 51 * NS, 34_000_000) == 50 * NS + 34_000_000


def test_a_zero_stamp_means_now_so_the_receive_time_is_the_base():
    """Humble servo 는 stamp 0("즉시 시작")을 낸다 — 그대로 쓰면 1970 년 timestamp가 된다."""
    assert rec.trajectory_target_ns(0, 51 * NS, 34_000_000) == 51 * NS + 34_000_000


def test_negative_time_from_start_is_not_subtracted():
    assert rec.trajectory_target_ns(0, 51 * NS, -5) == 51 * NS


def test_built_setpoint_leaves_velocity_empty():
    """기록 전용이다 — 속도를 채우면 측정 · 명령 속도로 오해된다."""
    msg = rec.build_setpoint(JOINTS, [0.1] * 7, 12 * NS + 5)
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 5)
    assert list(msg.name) == JOINTS
    assert list(msg.velocity) == [] and list(msg.effort) == []


# ----- 노드 콜백 (Node 초기화 없이) -------------------------------------------

class _Clock:
    def __init__(self, ns: int) -> None:
        self.nanoseconds = ns

    def now(self):
        return self


class _Logger:
    def __init__(self) -> None:
        self.warnings: list[str] = []

    def warning(self, message: str) -> None:
        self.warnings.append(message)


class _Pub:
    def __init__(self) -> None:
        self.published: list = []

    def publish(self, msg) -> None:
        self.published.append(msg)


class _StubNode:
    def __init__(self, input_type: str, joints=None, now_ns: int = 100 * NS) -> None:
        self._input_type = input_type
        self._joint_names = list(joints or [])
        self._clock = _Clock(now_ns)
        self._logger = _Logger()
        self._setpoint_pub = _Pub()
        self._relay_pub = _Pub() if input_type == rec.INPUT_JOINT_TRAJECTORY else None
        self._warn_interval = 5.0
        self._last_warn: dict = {}
        self.skipped: dict = {}
        self.recorded = 0

    def get_clock(self):
        return self._clock

    def get_logger(self):
        return self._logger

    _now_ns = ServoSetpointRecorder._now_ns
    _skip = ServoSetpointRecorder._skip
    _record = ServoSetpointRecorder._record
    _on_trajectory = ServoSetpointRecorder._on_trajectory
    _on_commands = ServoSetpointRecorder._on_commands


def _traj(points, stamp_ns: int = 0, joints=JOINTS) -> JointTrajectory:
    msg = JointTrajectory()
    msg.header.stamp.sec = stamp_ns // NS
    msg.header.stamp.nanosec = stamp_ns % NS
    msg.joint_names = list(joints)
    for positions, tfs_ns in points:
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in positions]
        p.time_from_start = Duration(sec=tfs_ns // NS, nanosec=tfs_ns % NS)
        msg.points.append(p)
    return msg


def _stamp_ns(msg) -> int:
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


def test_servo_trajectory_is_relayed_unchanged_and_recorded():
    node = _StubNode(rec.INPUT_JOINT_TRAJECTORY)
    msg = _traj([([0.1 * i for i in range(7)], 34_000_000)])

    node._on_trajectory(msg)

    assert node._relay_pub.published == [msg]           # 같은 객체 — 손대지 않는다
    [out] = node._setpoint_pub.published
    assert list(out.name) == JOINTS
    assert list(out.position) == pytest.approx([0.1 * i for i in range(7)])
    assert _stamp_ns(out) == 100 * NS + 34_000_000      # stamp 0 → 수신 + time_from_start


def test_a_nonzero_servo_stamp_is_used_as_the_base():
    node = _StubNode(rec.INPUT_JOINT_TRAJECTORY, now_ns=100 * NS)
    node._on_trajectory(_traj([([0.0] * 7, 34_000_000)], stamp_ns=99 * NS))
    assert _stamp_ns(node._setpoint_pub.published[0]) == 99 * NS + 34_000_000


def test_multi_point_trajectories_are_relayed_but_not_recorded():
    """servo 출력은 단일점이다. 다중점은 다른 발행자가 잘못 붙은 것이므로 레이블로 남기지 않는다
    — 그러나 relay 는 막지 않는다(막으면 teleop 이 멈춘다)."""
    node = _StubNode(rec.INPUT_JOINT_TRAJECTORY)
    msg = _traj([([0.0] * 7, 34_000_000), ([0.1] * 7, 68_000_000)])

    node._on_trajectory(msg)

    assert node._relay_pub.published == [msg]
    assert node._setpoint_pub.published == []
    assert node.skipped == {'multi_point': 1}
    assert len(node._logger.warnings) == 1


def test_non_finite_servo_output_is_relayed_but_not_recorded():
    node = _StubNode(rec.INPUT_JOINT_TRAJECTORY)
    node._on_trajectory(_traj([([math.nan] * 7, 34_000_000)]))
    assert len(node._relay_pub.published) == 1
    assert node._setpoint_pub.published == []
    assert node.skipped == {'non_finite': 1}


def test_warnings_are_throttled_but_counted():
    node = _StubNode(rec.INPUT_JOINT_TRAJECTORY)
    for _ in range(3):
        node._on_trajectory(_traj([]))
    assert node.skipped == {'multi_point': 3}
    assert len(node._logger.warnings) == 1


def test_commands_are_recorded_with_configured_names_at_the_receive_time():
    node = _StubNode(rec.INPUT_FLOAT64_MULTI_ARRAY, joints=JOINTS, now_ns=42 * NS + 7)
    node._on_commands(Float64MultiArray(data=[0.5] * 7))

    [out] = node._setpoint_pub.published
    assert list(out.name) == JOINTS
    assert _stamp_ns(out) == 42 * NS + 7
    assert node.recorded == 1


@pytest.mark.parametrize('data,kind', [([0.5] * 6, 'length'), ([0.5] * 6 + [math.inf], 'non_finite')])
def test_commands_the_bridge_drops_are_not_recorded(data, kind):
    """`servo_command_bridge` 가 시뮬레이터로 넘기지 않는 메시지는 기록도 하지 않는다."""
    node = _StubNode(rec.INPUT_FLOAT64_MULTI_ARRAY, joints=JOINTS)
    node._on_commands(Float64MultiArray(data=data))
    assert node._setpoint_pub.published == []
    assert node.skipped == {kind: 1}


def test_bridge_and_recorder_agree_on_what_to_drop():
    """둘이 갈리면 기록과 실제 명령이 어긋난다 — 같은 입력에 같은 판정을 내는지 본다."""
    from robot_control.isaac.servo_command_bridge_node import ServoCommandBridge

    class _Bridge:
        def __init__(self) -> None:
            self._clock = _Clock(100 * NS)
            self._logger = _Logger()
            self._pub = _Pub()
            self._joint_names = list(JOINTS)
            self._warn_interval = 5.0
            self._last_warn = float('-inf')

        def get_clock(self):
            class _C(_Clock):
                def to_msg(self):
                    from builtin_interfaces.msg import Time
                    return Time()
            return _C(self._clock.nanoseconds)

        def get_logger(self):
            return self._logger

        _warn_throttled = ServoCommandBridge._warn_throttled
        _on_command = ServoCommandBridge._on_command

    cases = [[0.1] * 7, [0.1] * 6, [0.1] * 8, [math.nan] + [0.1] * 6, [-math.inf] * 7]
    for data in cases:
        bridge, node = _Bridge(), _StubNode(rec.INPUT_FLOAT64_MULTI_ARRAY, joints=JOINTS)
        bridge._on_command(Float64MultiArray(data=data))
        node._on_commands(Float64MultiArray(data=data))
        assert len(bridge._pub.published) == len(node._setpoint_pub.published), data
