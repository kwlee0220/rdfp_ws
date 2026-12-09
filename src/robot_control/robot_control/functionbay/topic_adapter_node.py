"""`fb_topic_adapter` — 펑션베이 합본 관절 토픽을 옛 분리 토픽으로 잇는다.

    /out_/joint_states (JointState, 13)  ─┬─▶ /output/panda_joint   (JointState, 팔 7)
                                          └─▶ /output/gripper_joint (JointState, 그리퍼 6)
    /input/panda_joint   (JointState)        ─┐
    /input/gripper_joint (Float64MultiArray) ─┴─▶ /in_/joint_command (JointState, 이름 대응)

변환 규칙과 그리퍼 이름 바로잡기는 `robot_control.functionbay.topic_adapter` 에 있다.
**header 는 그대로 옮긴다** — stamp 정렬(`fb_joint_state_fusion`)과 진단 스크립트가 시뮬레이터의
원 stamp 를 봐야 한다. 명령에는 `velocity` · `effort` 를 0 으로 채운다 — 옛 빌드는 빈 `velocity`
를 역직렬화하다 명령 전체를 조용히 버렸다(CLAUDE.md).

파라미터 (기본값은 `config/backends/panda_functionbay.yaml` 의 `simulator.native` 가 launch 로 넘긴다):

    native_state_topic    /out_/joint_states
    native_command_topic  /in_/joint_command
    arm_joints            팔 관절 7개 (실제 이름, 이 순서로 낸다)
    gripper_joints        그리퍼 관절 6개 (실제 이름, 그리퍼 규약의 인덱스 순서)
    label_map             ['시뮬레이터이름=실제이름', ...]
    arm_report_topic      /output/panda_joint
    gripper_report_topic  /output/gripper_joint
    arm_command_topic     /input/panda_joint
    gripper_command_topic /input/gripper_joint
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robot_control.functionbay.topic_adapter import (
    array_command, command_names, parse_label_map, split_state)

_ARM = ['panda_joint1', 'panda_joint2', 'panda_joint3', 'panda_joint4', 'panda_joint5',
        'panda_joint6', 'panda_joint7']
_GRIPPER = ['finger_joint', 'left_inner_knuckle_joint', 'left_inner_finger_joint',
            'right_outer_knuckle_joint', 'right_inner_knuckle_joint', 'right_inner_finger_joint']


class TopicAdapter(Node):
    """합본 ↔ 분리 변환 노드."""

    def __init__(self) -> None:
        super().__init__('fb_topic_adapter')
        array = Parameter.Type.STRING_ARRAY
        for name, default in (('native_state_topic', '/out_/joint_states'),
                              ('native_command_topic', '/in_/joint_command'),
                              ('arm_report_topic', '/output/panda_joint'),
                              ('gripper_report_topic', '/output/gripper_joint'),
                              ('arm_command_topic', '/input/panda_joint'),
                              ('gripper_command_topic', '/input/gripper_joint')):
            self.declare_parameter(name, default)
        # STRING_ARRAY 는 타입만 선언한다 — `[]` 기본값은 BYTE_ARRAY 로 추론된다(CLAUDE.md).
        for name in ('arm_joints', 'gripper_joints', 'label_map'):
            self.declare_parameter(name, array)
        get = self.get_parameter

        # 타입만 선언한 파라미터는 값이 없으면 `get_parameter` 가 예외를 낸다 — `_or` 로 읽는다.
        def array_or(name: str, default: list) -> list:
            value = self.get_parameter_or(name, Parameter(name, value=default)).value
            return list(value) if value else list(default)

        self._arm = array_or('arm_joints', _ARM)
        self._gripper = array_or('gripper_joints', _GRIPPER)
        self._label_map = parse_label_map(array_or('label_map', []))
        self._groups = {'arm': self._arm, 'gripper': self._gripper}

        # 시뮬레이터 토픽은 RELIABLE / VOLATILE 이다(체크리스트 A-14).
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self._arm_pub = self.create_publisher(JointState, get('arm_report_topic').value, qos)
        self._gripper_pub = self.create_publisher(JointState, get('gripper_report_topic').value, qos)
        self._command_pub = self.create_publisher(JointState, get('native_command_topic').value, qos)
        self.create_subscription(JointState, get('native_state_topic').value, self._on_state, qos)
        self.create_subscription(JointState, get('arm_command_topic').value, self._on_arm, qos)
        self.create_subscription(Float64MultiArray, get('gripper_command_topic').value,
                                 self._on_gripper, qos)
        self._incomplete_warned = False
        self._bad_gripper_warned = False
        self.get_logger().info(
            f"bridging {get('native_state_topic').value} -> {get('arm_report_topic').value} + "
            f"{get('gripper_report_topic').value}, {get('arm_command_topic').value} + "
            f"{get('gripper_command_topic').value} -> {get('native_command_topic').value}; "
            f'label fix {self._label_map or "none"}')

    def _on_state(self, msg: JointState) -> None:
        parts = split_state(msg.name, msg.position, msg.velocity, msg.effort, self._groups,
                            self._label_map)
        for group, pub in (('arm', self._arm_pub), ('gripper', self._gripper_pub)):
            if group not in parts:
                if not self._incomplete_warned:
                    self._incomplete_warned = True
                    self.get_logger().warning(
                        f'state message lacks some {group} joints (got {list(msg.name)}) — '
                        f'not republishing that group')
                continue
            names, pos, vel, eff = parts[group]
            out = JointState()
            out.header = msg.header
            out.name, out.position, out.velocity, out.effort = names, pos, vel, eff
            pub.publish(out)

    def _send(self, header, actual_names, positions) -> None:
        out = JointState()
        out.header = header
        if out.header.stamp.sec == 0 and out.header.stamp.nanosec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.name = command_names(actual_names, self._label_map)
        out.position = [float(p) for p in positions]
        out.velocity = [0.0] * len(out.name)
        out.effort = [0.0] * len(out.name)
        self._command_pub.publish(out)

    def _on_arm(self, msg: JointState) -> None:
        # 이름이 없으면 옛 시뮬레이터처럼 **배열 순서**로 받는다(팔 관절 수와 같을 때만) —
        # 261002 까지 이름 유무가 같은 결과를 냈고(체크리스트 B-1 · B-2), 새 시뮬레이터는
        # 이름으로만 대응하므로 여기서 채운다. 길이가 다르면 짐작하지 않고 버린다.
        names = list(msg.name)
        if not names and len(msg.position) == len(self._arm):
            names = list(self._arm)
        if len(names) != len(msg.position):
            self.get_logger().warning(
                f'arm command has {len(msg.name)} names for {len(msg.position)} positions — dropped',
                throttle_duration_sec=5.0)
            return
        self._send(msg.header, names, list(msg.position))

    def _on_gripper(self, msg: Float64MultiArray) -> None:
        command = array_command(msg.data, self._gripper)
        if command is None:
            if not self._bad_gripper_warned:
                self._bad_gripper_warned = True
                self.get_logger().error(
                    f'gripper command has {len(msg.data)} values (or a non-finite one), '
                    f'expected {len(self._gripper)} — dropped')
            return
        self._send(JointState().header, *command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TopicAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
