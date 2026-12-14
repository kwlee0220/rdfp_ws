"""관절 위치 하나를 백엔드의 arm 명령 채널로 내보낸다.

녹화된 ``/joint_states`` 같은 **관절 위치 열**을 그대로 시뮬레이터 팔에 흘려 넣을 때 쓴다
(DB 에피소드 재생). 어느 채널 · 형식으로 보낼지는 백엔드 이름 하나가 정한다 —
:func:`robot_control.backend_profiles.resolve_backend_channel` 이 그 정본이다.

============  =========================================  ==================================
모드          채널                                       메시지
============  =========================================  ==================================
``jtc``       ``/panda_arm_controller/joint_trajectory``  ``JointTrajectory`` (point 1개)
``jgpc``      프로파일 ``arm_command.topic``             ``JointState`` 또는 ``Float64MultiArray``
============  =========================================  ==================================

세 가지를 여기서 맞춘다.

1. **팔 관절만 고르고 명령 순서로 다시 줄 세운다.** ``/joint_states`` 에는 손가락 관절이
   섞여 있고(mock · Isaac) 순서도 발행자 마음이다 — JTC 는 모르는 관절이 있으면 궤적을
   거부하고, ``Float64MultiArray`` 는 이름이 없어 **배열 순서가 곧 계약**이다.
2. **펑션베이 ``JointState`` 는 ``velocity`` 를 0 으로 채운다** — 비우면 시뮬레이터가
   명령을 통째로 버리고 오류가 ROS 로 돌아오지 않는다(:class:`TrajectoryStreamer` 와 같다).
3. **중력 보상이 켜진 백엔드는 같은 오프셋을 얹는다.** 녹화된 관절값은 *측정값*이고,
   수집 때 팔은 그 자세에 서려고 ``−τ_g/Kp`` 만큼 더 간 지령을 받았다. 측정값을 그대로
   보내면 처짐만큼 낮게 선다.
"""

from __future__ import annotations

from typing import Optional, Sequence

from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_control.backend_profiles import canonical_backend, resolve_backend_channel


#: JTC 컨트롤러의 궤적 토픽. 프로파일의 ``arm_command.topic`` 은 JGPC 채널이라 JTC 에는 없다.
DEFAULT_JTC_TOPIC = '/panda_arm_controller/joint_trajectory'

#: 프로파일에 ``arm_command.joint_names`` 가 없을 때(mock · Isaac) 쓰는 팔 관절 순서.
#: mock_jgpc 의 ``Float64MultiArray`` 순서도 이것이다(`panda_jgpc_ros2_controllers.yaml`).
DEFAULT_ARM_JOINTS = tuple(f'panda_joint{i}' for i in range(1, 8))


class MissingJointsError(ValueError):
    """입력에 팔 관절이 다 없을 때. 일부만 보내면 나머지 관절이 엉뚱한 값을 받는다."""


def select_arm_positions(names: Sequence[str], positions: Sequence[float],
                         arm_joints: Sequence[str]) -> list[float]:
    """``names``/``positions`` 에서 ``arm_joints`` 순서로 값을 뽑는다.

    Raises:
        MissingJointsError: ``arm_joints`` 중 하나라도 ``names`` 에 없을 때.
        ValueError: ``names`` 와 ``positions`` 의 길이가 다를 때.
    """
    if len(names) != len(positions):
        raise ValueError(f'name has {len(names)} entries but position has {len(positions)}')
    index = {str(n): i for i, n in enumerate(names)}
    missing = [j for j in arm_joints if j not in index]
    if missing:
        raise MissingJointsError(f'missing arm joint(s) {missing} in {list(names)}')
    return [float(positions[index[j]]) for j in arm_joints]


class JointCommandSink:
    """관절 위치를 백엔드의 arm 명령 채널로 한 번씩 내보낸다.

    스레드 안전하다 — ``send()`` 는 발행만 하고 상태를 바꾸지 않는다.
    """

    def __init__(self, node: Node, backend: str, *, jtc_topic: str = DEFAULT_JTC_TOPIC,
                 time_from_start: float = 0.0, gravity_compensator=None,
                 load_gravity: bool = True, qos_depth: int = 10) -> None:
        """
        Args:
            node: 발행자를 만들 노드.
            backend: 백엔드 이름(``panda_isaac`` · ``panda_functionbay`` …).
            jtc_topic: JTC 모드에서 쓸 궤적 토픽.
            time_from_start: JTC point 의 ``time_from_start``(초). 0 이면 컨트롤러가 즉시
                반영한다 — ``target_joint_cmds_executor`` 와 같은 기본값이다.
            gravity_compensator: 직접 줄 보상기. ``None`` 이고 ``load_gravity`` 면 프로파일에서
                읽는다(키가 없으면 보상하지 않는다).
            load_gravity: 프로파일의 중력 보상을 읽을지. 시험에서 URDF 없이 만들 때 끈다.
            qos_depth: 발행자 큐 깊이.
        """
        self._backend = canonical_backend(backend)
        channel = resolve_backend_channel(self._backend)
        self._mode: str = channel['arm_command_mode']
        self._format: str = channel['arm_command_format']
        self._arm_joints: tuple = tuple(channel['arm_command_joint_names'] or DEFAULT_ARM_JOINTS)
        self._node = node
        self._time_from_start = float(time_from_start)

        if self._mode == 'jtc':
            self._topic = jtc_topic
            self._gravity = None   # JTC 스택은 컨트롤러가 중력을 잡는다
            self._publisher = node.create_publisher(JointTrajectory, jtc_topic, qos_depth)
        else:
            self._topic = channel['arm_command_topic']
            if gravity_compensator is None and load_gravity:
                from robot_control.gravity import load_gravity_compensator
                gravity_compensator = load_gravity_compensator(self._backend)
            self._gravity = gravity_compensator
            msg_type = JointState if self._format == 'joint_state' else Float64MultiArray
            self._publisher = node.create_publisher(msg_type, self._topic, qos_depth)

    # ----- 속성 -----------------------------------------------------------

    @property
    def backend(self) -> str:
        return self._backend

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def topic(self) -> str:
        return self._topic

    @property
    def arm_joints(self) -> tuple:
        return self._arm_joints

    @property
    def gravity_compensated(self) -> bool:
        return self._gravity is not None

    # ----- 발행 -----------------------------------------------------------

    def arm_positions(self, names: Sequence[str], positions: Sequence[float]) -> list[float]:
        """입력에서 팔 관절 값을 명령 순서로 뽑는다 (보상 전). :func:`select_arm_positions`."""
        return select_arm_positions(names, positions, self._arm_joints)

    def build(self, names: Sequence[str], positions: Sequence[float]):
        """보낼 메시지를 만든다 (발행하지 않는다)."""
        q = self.arm_positions(names, positions)
        if self._mode == 'jtc':
            point = JointTrajectoryPoint()
            point.positions = q
            sec = int(self._time_from_start)
            point.time_from_start = Duration(
                sec=sec, nanosec=int(round((self._time_from_start - sec) * 1e9)))
            msg = JointTrajectory()
            # stamp 를 비워 둔다 — 0 이면 컨트롤러가 받은 timestamp를 시작으로 잡는다.
            msg.joint_names = list(self._arm_joints)
            msg.points = [point]
            return msg
        if self._gravity is not None:
            q = self._gravity.compensate(q)
        if self._format == 'joint_state':
            msg = JointState()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.name = list(self._arm_joints)
            msg.position = list(q)
            msg.velocity = [0.0] * len(q)
            return msg
        return Float64MultiArray(data=list(q))

    def send(self, names: Sequence[str], positions: Sequence[float]) -> None:
        """관절 위치 하나를 발행한다.

        Raises:
            MissingJointsError: 팔 관절이 다 없을 때.
        """
        self._publisher.publish(self.build(names, positions))

    def send_joint_state(self, msg: JointState) -> None:
        """``JointState`` 의 ``name``/``position`` 을 그대로 :meth:`send` 한다."""
        self.send(list(msg.name), list(msg.position))

    def close(self) -> None:
        """발행자를 없앤다 (idempotent)."""
        pub: Optional[object] = getattr(self, '_publisher', None)
        if pub is not None:
            try:
                self._node.destroy_publisher(pub)
            finally:
                self._publisher = None


__all__ = ['DEFAULT_ARM_JOINTS', 'DEFAULT_JTC_TOPIC', 'JointCommandSink', 'MissingJointsError',
           'select_arm_positions']
