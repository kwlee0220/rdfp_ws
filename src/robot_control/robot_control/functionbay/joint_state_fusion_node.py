"""펑션베이 관절 보고 → `/joint_states` 변환 노드.

펑션베이 스택에는 ros2_control 이 없어 `joint_state_broadcaster` 도 없다. 즉
`/joint_states` 를 만들어 줄 주체가 없다. 이 노드가 그 자리를 대신해
`/output/panda_joint` 를 ROS 관례에 맞는 `/joint_states` 로 바꾼다.

왜 필요한가
-----------
단순 remap 으로는 안 된다. 시뮬레이터는 **팔 7축만 보고**하는데 Panda URDF 에는
`panda_finger_joint1` 도 non-fixed 이므로, 메시지에 그 관절을 덧붙여야 TF 가
손끝까지 이어진다 (`panda_finger_joint2` 는 URDF 에서 `<mimic>` 이라 rsp 가
파생한다). `robot_state_publisher` 는 URDF 의 non-fixed joint 를 **이름으로**
찾으므로, 빠지면 TF 트리가 끊겨 RViz 표시 · MoveIt 충돌검사 · `ee_pose_node` 가
전부 동작하지 않는다.

그리퍼는 아직 연동하지 않는다 (실물이 Robotiq 2F-85 라 Panda Hand 를 전제한
URDF/SRDF 와 기구학이 다르다). 그때까지는 `extra_joint_positions` 의 고정값으로
TF 만 성립시킨다. **따라서 이 노드가 싣는 손가락 관절값은 실제 개폐와 무관한
더미다** — 그리퍼 상태는 `/gripper_states` 를 본다.

timestamp 도 여기서 정리한다 — **이 노드가 시뮬레이터 stamp 를 우리 시간축으로 옮기는
경계다.** 시뮬레이터 stamp 는 회차마다 벽시계와 기동 후 경과시간 사이를 오가고, 주기적
정지 때문에 벽시계 회차에도 초 단위로 흔들린다. 기본값 ``aligned`` 는 stamp 간격은 그대로
두고 벽시계로 옮기는 오프셋만 더한다(`robot_control.functionbay.stamp_alignment`). 그리고
표본마다 ``sensor_msgs/TimeReference`` (``header.stamp`` = 정렬 timestamp, ``time_ref`` =
시뮬레이터 stamp)를 내 **같은 오프셋을 카메라 중계가 공유**하게 한다 — 토픽마다 따로
추정하면 관절과 카메라의 관계가 어긋난다.

이름(`name`) 처리
-----------------
설계 당시에는 입력이 `name` 을 비워 보내 **배열 순서가 곧 계약**인 상황을
전제했고, `joint_names` 파라미터로 순서에 이름을 부여하는 것이 이 노드의 주업
이었다. **2026-09-01 실측에서 시뮬레이터가 `panda_joint1`~`7` 을 채워 보내는
것이 확인됐다.** `_resolve_names()` 가 `if msg.name:` 을 먼저 보므로 입력의 이름이
우선이고, `joint_names` 는 입력이 이름을 비웠을 때만 쓰이는 fallback 으로
남았다. 어느 쪽이 쓰였는지는 첫 메시지에서 한 번 로깅한다.

파라미터
--------
======================== ============================ ==================================
이름                      기본값                        설명
======================== ============================ ==================================
input_topic              /output/panda_joint          시뮬레이터 관절 보고
output_topic             /joint_states                변환 결과
joint_names              panda_joint1..7              입력이 `name` 을 비웠을 때만 쓰인다
extra_joint_names        [panda_finger_joint1]        입력에 없지만 URDF 가 요구하는 관절
extra_joint_positions    [0.04]                       위 관절에 채울 고정값
stamp_source             aligned                      aligned | auto | incoming | now
time_reference_topic     /functionbay/stamp_reference ``aligned`` 일 때 쌍을 내는 토픽
======================== ============================ ==================================

``stamp_source`` 의 뜻:

- ``aligned`` — 시뮬레이터 stamp + 추정 오프셋 (벽시계 축, 간격 보존). 입력 stamp 가 0 이면
  노드 시계를 쓴다.
- ``auto`` — 입력 stamp 가 0 이면 노드 시계를, 아니면 입력값을 그대로 쓴다 (2026-09-17 이전
  기본값). 경과시간 회차에는 우리 노드와 다른 축이 된다.
- ``incoming`` — 입력값 그대로.
- ``now`` — 수신 timestamp. 관절 보고가 묶여 도착하므로 stamp 가 몰린다 — 진단용으로만 쓴다.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState, TimeReference

from robot_control.functionbay.stamp_alignment import (
    STAMP_REFERENCE_SOURCE, STAMP_REFERENCE_TOPIC, MonotonicStamps, StampAligner, ns_to_stamp,
    stamp_to_ns)
from robot_control.ros2_utils import get_parameter, log_periodic, parse_str

_DEFAULT_INPUT_TOPIC = '/output/panda_joint'
_DEFAULT_OUTPUT_TOPIC = '/joint_states'
_DEFAULT_ARM_JOINT_NAMES = [f'panda_joint{i}' for i in range(1, 8)]
_DEFAULT_EXTRA_JOINT_NAMES = ['panda_finger_joint1']
_DEFAULT_EXTRA_JOINT_POSITIONS = [0.04]
_DEFAULT_QUEUE_SIZE = 10

_STAMP_ALIGNED = 'aligned'
_STAMP_AUTO = 'auto'
_STAMP_INCOMING = 'incoming'
_STAMP_NOW = 'now'
_VALID_STAMP_SOURCES = (_STAMP_ALIGNED, _STAMP_AUTO, _STAMP_INCOMING, _STAMP_NOW)
# 카메라 중계가 오프셋 기록을 모을 수 있도록 넉넉히 둔다 (50 Hz × 1 s).
_REFERENCE_QUEUE_SIZE = 50
# 오프셋이 이보다 작으면 시뮬레이터 stamp 가 이미 벽시계라고 본다 (로그용 판정).
_WALL_CLOCK_THRESHOLD_NS = 1_000_000 * 1_000_000_000

# 반복 경고 사이 최소 간격(초).
_WARN_INTERVAL_SEC = 5.0


class JointStateFusionNode(Node):
    """이름 없는 관절 보고에 이름을 부여해 `/joint_states` 로 재발행한다."""

    def __init__(self) -> None:
        super().__init__('joint_state_fusion')

        self.declare_parameter('input_topic', _DEFAULT_INPUT_TOPIC)
        self.declare_parameter('output_topic', _DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter('stamp_source', _STAMP_ALIGNED)
        self.declare_parameter('time_reference_topic', STAMP_REFERENCE_TOPIC)
        # STRING_ARRAY / DOUBLE_ARRAY 는 타입만 선언한다. 빈 리스트를 기본값으로
        # 주면 rclpy 가 BYTE_ARRAY 로 추론해 이후 설정이 조용히 실패한다.
        self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('extra_joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('extra_joint_positions', Parameter.Type.DOUBLE_ARRAY)

        input_topic = get_parameter(self, 'input_topic', parse_str)
        output_topic = get_parameter(self, 'output_topic', parse_str)
        self._stamp_source = get_parameter(self, 'stamp_source', parse_str)
        if self._stamp_source not in _VALID_STAMP_SOURCES:
            raise ValueError(
                f"'stamp_source' must be one of {list(_VALID_STAMP_SOURCES)}, "
                f'got {self._stamp_source!r}')

        self._joint_names = self._string_array('joint_names', _DEFAULT_ARM_JOINT_NAMES)
        self._extra_names = self._string_array('extra_joint_names', _DEFAULT_EXTRA_JOINT_NAMES)
        self._extra_positions = self._double_array('extra_joint_positions',
                                                   _DEFAULT_EXTRA_JOINT_POSITIONS)
        if len(self._extra_names) != len(self._extra_positions):
            raise ValueError(
                f"'extra_joint_names' ({len(self._extra_names)}) and "
                f"'extra_joint_positions' ({len(self._extra_positions)}) must have "
                f'the same length')

        self._publisher = self.create_publisher(JointState, output_topic, _DEFAULT_QUEUE_SIZE)
        self._subscription = self.create_subscription(
            JointState, input_topic, self._on_joint_state, _DEFAULT_QUEUE_SIZE)

        # `aligned` 일 때만 오프셋을 추적하고 (정렬 timestamp, 시뮬레이터 stamp) 쌍을 낸다.
        self._aligner: Optional[StampAligner] = None
        self._reference_publisher = None
        self._logged_offset = False
        self._monotonic = MonotonicStamps()
        if self._stamp_source == _STAMP_ALIGNED:
            self._aligner = StampAligner()
            reference_topic = get_parameter(self, 'time_reference_topic', parse_str)
            self._reference_publisher = self.create_publisher(
                TimeReference, reference_topic, _REFERENCE_QUEUE_SIZE)
            self.get_logger().info(
                f'  stamp_source=aligned: simulator stamps + tracked offset, pairs -> '
                f'{reference_topic}')
        else:
            self.get_logger().info(f'  stamp_source={self._stamp_source}')

        # 입력이 이름을 채워 주는지는 첫 메시지에서만 로깅한다.
        self._logged_name_source = False
        # log_periodic 은 마지막 기록 timestamp를 호출자가 들고 있는 방식이다.
        self._last_name_warn = 0.0
        self._last_pos_warn = 0.0

        self.get_logger().info(
            f'JointStateFusionNode started: {input_topic} -> {output_topic}')
        # 순서가 계약이므로 반드시 남긴다. 틀리면 에러 없이 엉뚱한 관절이 움직인다.
        self.get_logger().info(f'  expected input order: {self._joint_names}')
        self.get_logger().info(
            f'  appended joints: {list(zip(self._extra_names, self._extra_positions))}')

    def _string_array(self, name: str, default: list[str]) -> list[str]:
        """STRING_ARRAY 파라미터를 읽는다. 미설정이면 기본값."""
        empty = Parameter(name, Parameter.Type.STRING_ARRAY, [])
        value = list(self.get_parameter_or(name, empty).value or [])
        return value or list(default)

    def _double_array(self, name: str, default: list[float]) -> list[float]:
        """DOUBLE_ARRAY 파라미터를 읽는다. 미설정이면 기본값."""
        empty = Parameter(name, Parameter.Type.DOUBLE_ARRAY, [])
        value = list(self.get_parameter_or(name, empty).value or [])
        return [float(v) for v in value] if value else list(default)

    def _resolve_names(self, msg: JointState) -> Optional[list[str]]:
        """입력에 쓸 관절 이름을 정한다. 길이가 맞지 않으면 ``None``."""
        if msg.name:
            # 시뮬레이터가 이름을 채우기 시작하면 그것을 신뢰한다 (순서 계약 탈피).
            if not self._logged_name_source:
                self.get_logger().info('input provides joint names; using them as-is')
                self._logged_name_source = True
            if len(msg.name) != len(msg.position):
                self._last_name_warn = log_periodic(
                    self.get_logger().error,
                    f'name/position length mismatch: {len(msg.name)} vs '
                    f'{len(msg.position)}; dropping',
                    self._last_name_warn, _WARN_INTERVAL_SEC)
                return None
            return list(msg.name)

        if not self._logged_name_source:
            self.get_logger().info(
                'input has no joint names; assigning by array order (see joint_names)')
            self._logged_name_source = True
        if len(msg.position) != len(self._joint_names):
            self._last_pos_warn = log_periodic(
                self.get_logger().error,
                f'expected {len(self._joint_names)} positions, got {len(msg.position)}; '
                f'dropping (check joint_names order)',
                self._last_pos_warn, _WARN_INTERVAL_SEC)
            return None
        return list(self._joint_names)

    def _on_joint_state(self, msg: JointState) -> None:
        """입력 보고에 이름을 붙이고 고정 관절을 덧붙여 재발행한다."""
        names = self._resolve_names(msg)
        if names is None:
            return

        out = JointState()
        out.header.stamp = self._stamp(msg)
        out.header.frame_id = msg.header.frame_id
        out.name = names + list(self._extra_names)
        out.position = list(msg.position) + list(self._extra_positions)
        # 속도/토크는 길이가 맞을 때만 옮긴다. 덧붙인 관절 몫은 0 으로 채운다.
        if len(msg.velocity) == len(names):
            out.velocity = list(msg.velocity) + [0.0] * len(self._extra_names)
        if len(msg.effort) == len(names):
            out.effort = list(msg.effort) + [0.0] * len(self._extra_names)
        self._publisher.publish(out)

    def _stamp(self, msg: JointState):
        """`stamp_source` 정책에 따라 헤더 timestamp를 정한다."""
        if self._stamp_source == _STAMP_NOW:
            return self.get_clock().now().to_msg()
        incoming = msg.header.stamp
        if self._stamp_source == _STAMP_INCOMING:
            return incoming
        # auto · aligned 공통: 입력 stamp 가 0 이면 노드 시계를 쓴다 (정렬할 원본이 없다).
        if incoming.sec == 0 and incoming.nanosec == 0:
            return self.get_clock().now().to_msg()
        if self._aligner is None:
            return incoming
        return self._align(incoming)

    def _align(self, incoming):
        """오프셋을 갱신하고 정렬 timestamp를 돌려준다. 쌍을 카메라 중계용으로 함께 낸다."""
        sim_ns = stamp_to_ns(incoming)
        offset_ns = self._aligner.observe(self.get_clock().now().nanoseconds, sim_ns)
        # 짝에는 누른 값을 싣는다 — 카메라가 같은 시점을 기준으로 삼아야 순서가 맞는다.
        aligned_ns = self._monotonic(sim_ns + offset_ns)
        offset_ns = aligned_ns - sim_ns
        aligned = ns_to_stamp(aligned_ns, Time)

        reference = TimeReference()
        reference.header.stamp = aligned
        reference.time_ref = incoming
        reference.source = STAMP_REFERENCE_SOURCE
        self._reference_publisher.publish(reference)

        if not self._logged_offset:
            basis = ('wall-clock' if abs(offset_ns) < _WALL_CLOCK_THRESHOLD_NS
                     else 'elapsed-since-start')
            self.get_logger().info(
                f'stamp offset established: {offset_ns / 1e9:+.3f} s '
                f'(simulator stamps look {basis})')
            self._logged_offset = True
        return aligned


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = JointStateFusionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:      # noqa: BLE001 - 기동 실패를 명확히 보고한다
        print(f'Fatal error: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
