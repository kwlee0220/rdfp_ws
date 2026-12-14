"""servo 가 컨트롤러에 낸 관절 설정값을 ``/servo_setpoints`` (``sensor_msgs/JointState``)로 기록한다.

teleop · leader-follower 는 ``moveit_servo`` 를 거치므로 실행 궤적(R1) · 연산 이벤트(R2)가
남지 않는다. 이 노드가 servo 출력 바로 뒤에서 설정값을 한 건씩 기록하고, export 가 그 스트림을
연산으로 바꿔 트윈 연산과 같은 ``PlanLabel`` 에 넘긴다(teleop 레이블 통일 P1a —
``docs/learning/teleop_레이블_통일_검토_초안.md`` §2.3, export 쪽은
``rdfp/dataset/export/servo_stream.py``).

**`header.stamp` 는 수신 timestamp가 아니라 목표 timestamp(``target_stamp``)다** (초안 §2.3.2
선택지 C). 적재가 이 값으로 에피소드를 배정하고 export 도 같은 값으로 경유점을 놓는다.

두 가지 입력
------------

``input_type`` 파라미터로 고른다. **기본값이 없다** — 백엔드마다 배선이 달라 짐작하면 안 된다.

``joint_trajectory`` (Isaac — **relay 겸임**)::

    servo ──/servo_node/joint_trajectory──> [본 노드] ──원본 그대로──> /panda_arm_controller/joint_trajectory
                                                   └──기록──> /servo_setpoints

    JTC 입력 토픽은 재생 GUI · 추론기도 쓰므로 거기서 엿들으면 비-servo 명령이 섞인다. 그래서
    servo 를 전용 토픽으로 돌리고 이 노드가 JTC 로 넘긴다. **이 노드가 죽으면 teleop 이 멈춘다**
    — 조용한 데이터 오염보다 즉시 드러나는 실패가 낫다(초안 §2.3.1).

    ``target_stamp = header.stamp + points[0].time_from_start``. Humble 의 servo 는 stamp 를
    0("즉시 시작")으로 내므로, 0 이면 **수신 timestamp**를 기준으로 쓴다 — JTC 도 그 순간을
    시작으로 삼는다. 경유점이 둘 이상인 메시지는 servo 출력이 아니므로 **전달만 하고 기록하지
    않는다**(경고로 센다).

``float64_multi_array`` (펑션베이 — **탭 구독**)::

    servo ──/servo_node/commands──┬──> servo_command_bridge ──> /input/panda_joint
                                  └──> [본 노드] ──기록──> /servo_setpoints

    전용 토픽이 이미 있어 구독만 더한다(제어 경로 밖). 원본에 stamp 가 없어
    ``target_stamp`` = **수신 timestamp**다. 이름이 없으므로 ``joint_names`` 가 **필수**이고,
    브리지와 같은 값(프로파일 ``arm_command.joint_names``)을 launch 가 넘긴다. 브리지가 버리는
    메시지(길이 불일치 · NaN/inf)는 여기서도 기록하지 않는다 — 기록이 실제 명령과 갈리지 않게.
    **보상 전 값**이다(중력 보상은 브리지 쪽에 들어간다, 초안 §4.3).

시계
----

``use_sim_time`` 은 **백엔드 프로파일을 따른다** (Isaac ``true`` · 펑션베이 ``false``). 세션과
다른 시계로 찍으면 적재가 에피소드 창 밖으로 판정해 **오류 없이 전량 버린다.**

``velocity`` 는 비워 둔다 — ``/servo_setpoints`` 는 기록 전용이고 명령 채널이 아니다(아무도
명령으로 구독하지 않는다). 측정 · 명령 속도로 오해하지 않게 한다.

토픽은 전부 상대 경로이고 launch 가 remap 한다:
``servo_trajectory`` · ``controller_trajectory`` (joint_trajectory), ``servo_commands``
(float64_multi_array), ``servo_setpoints`` (출력).

파라미터
--------

=================== ===================== ==========================================
이름                 기본                  설명
=================== ===================== ==========================================
input_type          (없음 — **필수**)      ``joint_trajectory`` 또는 ``float64_multi_array``
joint_names         (빈 목록)              float64_multi_array 의 배열 순서. 그 모드에서 필수
warn_interval_sec   5.0                   같은 종류 경고 간격(초)
=================== ===================== ==========================================
"""

from __future__ import annotations

from typing import Optional, Sequence

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

from robot_control.ros2_utils import get_parameter, parse_float

INPUT_JOINT_TRAJECTORY = 'joint_trajectory'
INPUT_FLOAT64_MULTI_ARRAY = 'float64_multi_array'
INPUT_TYPES = (INPUT_JOINT_TRAJECTORY, INPUT_FLOAT64_MULTI_ARRAY)

#: 기록 토픽의 정규 이름. 적재 · export 가 이 이름으로 찾는다(`servo_stream.SERVO_SETPOINT_TOPIC`).
SERVO_SETPOINT_TOPIC = '/servo_setpoints'

# servo 주기 34 ms 기준 약 1.7 초. 기록 · relay 가 잠깐 밀려도 설정값을 덮어쓰지 않게 넉넉히 둔다.
_QUEUE_DEPTH = 50

NS = 1_000_000_000


# ----- 순수 계산 (ROS 객체 없이 시험한다) -------------------------------------

def trajectory_target_ns(stamp_ns: int, receive_ns: int, time_from_start_ns: int) -> int:
    """단일점 ``JointTrajectory`` 의 목표 timestamp(ns).

    stamp 가 0 이면 JTC 는 "받은 즉시 시작"으로 해석한다 — 그래서 기준을 수신 timestamp로 둔다.
    """
    base = stamp_ns if stamp_ns > 0 else receive_ns
    return base + max(0, time_from_start_ns)


def is_finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(v) for v in values)


def ns_to_time(ns: int) -> Time:
    t = Time()
    t.sec = int(ns // NS)
    t.nanosec = int(ns % NS)
    return t


def time_to_ns(t) -> int:
    return int(t.sec) * NS + int(t.nanosec)


def duration_to_ns(d) -> int:
    return int(d.sec) * NS + int(d.nanosec)


def build_setpoint(names: Sequence[str], positions: Sequence[float], target_ns: int) -> JointState:
    """기록 메시지 하나. ``velocity`` · ``effort`` 는 비운다(기록 전용)."""
    out = JointState()
    out.header.stamp = ns_to_time(target_ns)
    out.name = list(names)
    out.position = [float(v) for v in positions]
    return out


# ----- 노드 ----------------------------------------------------------------

class ServoSetpointRecorder(Node):
    """servo 출력 → ``/servo_setpoints``. Isaac 에서는 JTC 로 가는 relay 를 겸한다."""

    def __init__(self) -> None:
        super().__init__('servo_setpoint_recorder')

        self.declare_parameter('input_type', '')
        # 빈 리스트를 기본값으로 선언하면 rclpy 가 BYTE_ARRAY 로 추론해 STRING_ARRAY set 이
        # 조용히 실패한다. 타입만 선언한다.
        self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('warn_interval_sec', 5.0)

        self._input_type = str(self.get_parameter('input_type').value or '')
        if self._input_type not in INPUT_TYPES:
            raise ValueError(f"'input_type' must be one of {list(INPUT_TYPES)}, "
                             f'got {self._input_type!r}')
        empty = Parameter('joint_names', Parameter.Type.STRING_ARRAY, [])
        self._joint_names: list[str] = list(self.get_parameter_or('joint_names', empty).value or [])
        if self._input_type == INPUT_FLOAT64_MULTI_ARRAY and not self._joint_names:
            raise ValueError("'joint_names' is required for float64_multi_array input: "
                             'Float64MultiArray carries no joint names')
        self._warn_interval = get_parameter(self, 'warn_interval_sec', parse_float)
        self._last_warn: dict[str, float] = {}
        # 경고 종류별 누적 건수 — 경고는 간격을 두고 내므로 건수를 함께 싣는다.
        self.skipped: dict[str, int] = {}
        self.recorded = 0

        self._setpoint_pub = self.create_publisher(JointState, 'servo_setpoints', _QUEUE_DEPTH)
        self._relay_pub = None
        if self._input_type == INPUT_JOINT_TRAJECTORY:
            self._relay_pub = self.create_publisher(JointTrajectory, 'controller_trajectory',
                                                    _QUEUE_DEPTH)
            self._sub = self.create_subscription(JointTrajectory, 'servo_trajectory',
                                                 self._on_trajectory, _QUEUE_DEPTH)
            self.get_logger().info('ServoSetpointRecorder started (relay): servo_trajectory -> '
                                   'controller_trajectory, recording servo_setpoints')
        else:
            self._sub = self.create_subscription(Float64MultiArray, 'servo_commands',
                                                 self._on_commands, _QUEUE_DEPTH)
            self.get_logger().info('ServoSetpointRecorder started (tap): servo_commands -> '
                                   f'servo_setpoints (joints={self._joint_names})')

    def _now_ns(self) -> int:
        return int(self.get_clock().now().nanoseconds)

    def _skip(self, kind: str, message: str) -> None:
        """기록하지 않은 메시지를 센다. 경고는 종류마다 간격을 둔다.

        첫 경고는 반드시 남는다(`-inf`) — Isaac 은 Stop 마다 sim time 이 0 으로 돌아간다.
        """
        self.skipped[kind] = self.skipped.get(kind, 0) + 1
        now = self._now_ns() / NS
        if now - self._last_warn.get(kind, float('-inf')) < self._warn_interval:
            return
        self._last_warn[kind] = now
        self.get_logger().warning(f'{message} (not recorded; {self.skipped[kind]} so far)')

    def _record(self, names: Sequence[str], positions: Sequence[float], target_ns: int) -> None:
        self._setpoint_pub.publish(build_setpoint(names, positions, target_ns))
        self.recorded += 1

    def _on_trajectory(self, msg: JointTrajectory) -> None:
        receive_ns = self._now_ns()
        # **전달이 먼저다** — 기록 판정이 무엇이든 servo 의 명령은 원본 그대로 JTC 에 닿아야 한다.
        self._relay_pub.publish(msg)

        if len(msg.points) != 1:
            self._skip('multi_point', f'trajectory with {len(msg.points)} point(s) on the servo '
                       'channel is not a servo setpoint')
            return
        point = msg.points[0]
        names = list(msg.joint_names)
        if not names or len(point.positions) != len(names):
            self._skip('length', f'{len(point.positions)} position(s) for {len(names)} joint name(s)')
            return
        if not is_finite(point.positions):
            self._skip('non_finite', 'non-finite position(s) from servo')
            return
        target_ns = trajectory_target_ns(time_to_ns(msg.header.stamp), receive_ns,
                                         duration_to_ns(point.time_from_start))
        self._record(names, point.positions, target_ns)

    def _on_commands(self, msg: Float64MultiArray) -> None:
        receive_ns = self._now_ns()
        positions = list(msg.data)
        # `servo_command_bridge` 가 버리는 메시지는 여기서도 버린다 — 시뮬레이터로 안 간 것을
        # 레이블로 남기면 기록과 실제 명령이 갈린다.
        if len(positions) != len(self._joint_names):
            self._skip('length', f'{len(positions)} value(s) for '
                       f'{len(self._joint_names)} configured joint name(s)')
            return
        if not is_finite(positions):
            self._skip('non_finite', 'non-finite value(s) from servo')
            return
        self._record(self._joint_names, positions, receive_ns)


def main(args=None) -> int:
    rclpy.init(args=args)
    node: Optional[ServoSetpointRecorder] = None
    try:
        node = ServoSetpointRecorder()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.get_logger().info(f'recorded {node.recorded} setpoint(s), skipped {node.skipped}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
