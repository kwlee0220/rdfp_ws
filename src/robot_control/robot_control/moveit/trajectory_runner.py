"""관절 궤적 한 건을 **수집 때와 같은 실행기**로 실행한다.

녹화된 실행 궤적(L2)을 다시 돌릴 때 쓴다(DB 에피소드 재생의 ``plan-exec``). 실행기를
수집 때와 같게 두면 경유점 사이 보간(L3)까지 같아진다.

============  ====================================================================
모드          실행
============  ====================================================================
``jtc``       다점 ``JointTrajectory`` 를 ``/panda_arm_controller/joint_trajectory`` 로 — JTC 가
              위치 · 속도로 스플라인 보간한다. **move_group 을 거치지 않는다** —
              ``ExecuteTrajectory`` 의 시작 상태 허용오차(약 0.01 rad)에 직전 연산의 추종
              오차만으로도 걸린다. servo 설정값은 :meth:`~JointTrajectoryRunner.run_setpoints`
              가 수집 때처럼 **단일점을 하나씩** 낸다(다점 궤적 하나로 넘기지 않는다).
``jgpc``      :class:`TrajectoryStreamer` — 프로파일의 ``arm_command.publish_rate`` 로 선형 보간하고
              중력 보상을 얹는다(펑션베이). **R1 · R2 는 내지 않는다**(``record_motion=False``).
              발행 일정은 **노드의 ROS 시계**로 잡는다 — 수집 때의 단조 시계로 두면 시스템이
              잠시 멈춘 뒤 그 연산 끝까지 정지 시간만큼 밀린다. ROS 시계는 재생기가 연산
              시작 timestamp를 잡는 시계와 같아서, 정지 뒤 늦은 명령을 몰아 보내 일정을 되찾는다.
              servo 설정값은 스트리머를 거치지 않는다 — :meth:`~JointTrajectoryRunner.run_setpoints`
              가 수집 때 ``servo_command_bridge`` 가 낸 모양(설정값마다 명령 하나, **보간 · 중력
              보상 없음**)으로 낸다.
============  ====================================================================
"""

from __future__ import annotations

from typing import Optional, Sequence

import threading

from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotTrajectory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_control.backend_profiles import (BACKEND_PROFILES, canonical_backend,
                                            resolve_backend_channel)
from robot_control.moveit.joint_command_sink import DEFAULT_ARM_JOINTS, DEFAULT_JTC_TOPIC
from robot_control.moveit.trajectory_streamer import COMMAND_FORMAT_JOINT_STATE, TrajectoryStreamer


#: 설정값 순차 전송의 시계 폴링 간격(초). servo 주기(34 ms)보다 충분히 작게 둔다.
_SETPOINT_POLL_SEC = 0.002


def build_joint_trajectory(joint_names: Sequence[str], times: Sequence[float],
                           positions: Sequence[Sequence[float]],
                           velocities: Optional[Sequence[Sequence[float]]] = None
                           ) -> JointTrajectory:
    """경유점 목록으로 ``JointTrajectory`` 를 만든다. ``header.stamp`` 는 0 (받는 즉시 시작).

    Raises:
        ValueError: 길이가 맞지 않거나 점이 없을 때.
    """
    if not times:
        raise ValueError('trajectory has no points')
    if len(times) != len(positions):
        raise ValueError(f'{len(times)} times but {len(positions)} positions')
    if velocities is not None and len(velocities) != len(times):
        raise ValueError(f'{len(times)} times but {len(velocities)} velocity rows')
    msg = JointTrajectory()
    msg.joint_names = list(joint_names)
    for i, t in enumerate(times):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions[i]]
        if velocities is not None and velocities[i]:
            point.velocities = [float(v) for v in velocities[i]]
        sec = int(t)
        point.time_from_start = Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))
        msg.points.append(point)
    return msg


def trajectory_duration(msg: JointTrajectory) -> float:
    """마지막 점의 ``time_from_start`` (초)."""
    if not msg.points:
        return 0.0
    d = msg.points[-1].time_from_start
    return d.sec + d.nanosec * 1e-9


class JointTrajectoryRunner:
    """관절 궤적을 백엔드의 수집 실행기로 돌린다. :meth:`run` 은 블로킹이다."""

    def __init__(self, node: Node, backend: str, *, jtc_topic: str = DEFAULT_JTC_TOPIC,
                 publish_rate: Optional[float] = None, gravity_compensator=None,
                 load_gravity: bool = True, qos_depth: int = 10) -> None:
        """
        Args:
            node: 발행자를 만들 노드.
            backend: 백엔드 이름.
            jtc_topic: JTC 모드의 궤적 토픽.
            publish_rate: JGPC 스트리밍 주기(Hz). ``None`` 이면 프로파일의
                ``arm_command.publish_rate`` 를 쓴다 — **둘 다 없으면 경유점 시점에만 내므로
                10 Hz 계단이 된다**(펑션베이 접촉 작업이 그래서 실패했다).
            gravity_compensator: JGPC 에 얹을 보상기. ``None`` 이고 ``load_gravity`` 면
                프로파일에서 읽는다.
            load_gravity: 프로파일의 중력 보상을 읽을지 (시험에서 끈다).
            qos_depth: 발행자 큐 깊이.
        """
        self._backend = canonical_backend(backend)
        channel = resolve_backend_channel(self._backend)
        self._mode: str = channel['arm_command_mode']
        self._node = node
        self._streamer: Optional[TrajectoryStreamer] = None
        self._publisher = None
        # JGPC 의 servo 설정값 발행자 — 처음 쓸 때 만든다(트윈 연산만 재생하면 필요 없다).
        self._setpoint_publisher = None
        self._command_format: Optional[str] = None
        self._channel_joints: tuple = ()
        #: 마지막 :meth:`run_setpoints` 가 건너뛴(이미 지난) 설정값 수 — JGPC 만 건너뛴다.
        self.last_skipped_setpoints = 0
        if self._mode == 'jtc':
            self._topic = jtc_topic
            self._publish_rate = None
            self._publisher = node.create_publisher(JointTrajectory, jtc_topic, qos_depth)
        else:
            self._topic = channel['arm_command_topic']
            self._command_format = channel['arm_command_format']
            self._channel_joints = tuple(channel['arm_command_joint_names'] or DEFAULT_ARM_JOINTS)
            rate = publish_rate
            if rate is None:
                rate = BACKEND_PROFILES[self._backend].get('arm_command_publish_rate')
            self._publish_rate = None if rate is None else float(rate)
            if gravity_compensator is None and load_gravity:
                from robot_control.gravity import load_gravity_compensator
                gravity_compensator = load_gravity_compensator(self._backend)
            self._streamer = TrajectoryStreamer(
                node, command_topic=self._topic,
                joint_names=list(channel['arm_command_joint_names'] or DEFAULT_ARM_JOINTS),
                command_format=channel['arm_command_format'], qos_depth=qos_depth,
                gravity_compensator=gravity_compensator, record_motion=False)

    # ----- 속성 -----------------------------------------------------------

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def topic(self) -> str:
        return self._topic

    @property
    def publish_rate(self) -> Optional[float]:
        return self._publish_rate

    @property
    def gravity_compensated(self) -> bool:
        return self._streamer is not None and self._streamer._gravity is not None

    # ----- 실행 -----------------------------------------------------------

    def run(self, trajectory: JointTrajectory, stop_event: threading.Event) -> bool:
        """궤적 한 건을 실행하고 끝날 때까지 기다린다. 끝까지 갔으면 True, 멈췄으면 False.

        JTC 는 궤적을 넘긴 뒤 그 길이만큼 기다린다 — 멈춰도 컨트롤러는 궤적을 계속
        따르므로, 호출자가 :meth:`hold` 로 세운다.
        """
        if self._mode == 'jtc':
            self._publisher.publish(trajectory)
            return not stop_event.wait(trajectory_duration(trajectory))
        self._streamer.stream(RobotTrajectory(joint_trajectory=trajectory),
                              publish_rate=self._publish_rate, stop_event=stop_event,
                              clock=self._ros_seconds)
        return not stop_event.is_set()

    def _ros_seconds(self) -> float:
        """노드의 ROS 시계(초) — 재생기와 같은 시계다(``use_sim_time`` 이면 sim time)."""
        return self._node.get_clock().now().nanoseconds * 1e-9

    def run_points(self, joint_names: Sequence[str], times: Sequence[float],
                   positions: Sequence[Sequence[float]],
                   velocities: Optional[Sequence[Sequence[float]]],
                   stop_event: threading.Event) -> bool:
        """경유점으로 :meth:`run` 한다 — 호출자가 메시지 타입을 몰라도 되게."""
        return self.run(build_joint_trajectory(joint_names, times, positions, velocities),
                        stop_event)

    def run_setpoints(self, joint_names: Sequence[str], times: Sequence[float],
                      positions: Sequence[Sequence[float]], stop_event: threading.Event, *,
                      lead_sec: float, start_at: Optional[float] = None) -> bool:
        """servo 설정값을 **수집 때 실행기가 받은 모양 그대로** 하나씩 보낸다 (블로킹).

        설정값 i 를 ``start_at + times[i]`` 에 낸다. ``times`` 는 첫 설정값의 **목표** timestamp
        기준이므로 ``start_at`` 은 첫 목표보다 ``lead_sec`` 이르게 잡는다. 시계는 노드의 ROS
        시계다(재생기와 같다).

        * **JTC (Isaac)** — 수집 때 servo 는 ``publish_period`` 마다 단일점(``time_from_start`` =
          그 주기)을 냈고 relay 가 그대로 JTC 에 넘겼다. 구간 전체를 다점 궤적 하나로 넘기면
          JTC 스플라인이 끼어 보간이 달라지므로, ``time_from_start = lead_sec`` 인 단일점으로
          낸다.
        * **JGPC (펑션베이)** — 수집 때 ``servo_command_bridge`` 가 servo 출력을 **그대로**
          관절 명령 토픽으로 옮겼다(보간도 중력 보상도 없다). 그래서 같은 모양의 명령 하나를
          낸다 — 스트리머를 거치면 50 Hz 보간과 보상이 끼어 명령이 달라진다. ``lead_sec`` 은
          0 이 맞다(기록 노드가 bridge 와 같은 메시지를 받은 timestamp가 목표 timestamp다).
          시스템이 잠시 멈춰 **이미 지난 설정값은 건너뛰고 지금 시점의 최신 하나만** 낸다 —
          시뮬레이터는 받은 명령을 보간하지 않아 몰아 보낸 것 중 마지막만 의미가 있다.
          건너뛴 수는 :attr:`last_skipped_setpoints` 에 남는다.

        Args:
            joint_names: ``positions`` 의 관절 순서. JGPC 는 프로파일
                ``arm_command.joint_names`` 순서로 바꿔 낸다(``Float64MultiArray`` 는 순서가
                계약이다).
            times: 첫 설정값 기준 경과 초.
            lead_sec: 보낸 뒤 목표에 닿기까지의 시간 — JTC 는 수집 때 servo 의 ``publish_period``.
            start_at: 첫 점을 보낼 ROS 시간(초). ``None`` 이면 지금.

        Returns:
            끝까지 보냈으면 True, 멈췄으면 False (세우는 것은 호출자가 :meth:`hold` 로).

        Raises:
            ValueError: 길이가 맞지 않거나, JGPC 에서 관절 이름이 명령 채널과 다를 때.
        """
        if len(times) != len(positions):
            raise ValueError(f'{len(times)} times but {len(positions)} positions')
        base = self._ros_seconds() if start_at is None else float(start_at)
        self.last_skipped_setpoints = 0
        if self._mode != 'jtc':
            return self._run_setpoints_direct(joint_names, times, positions, stop_event,
                                              lead_sec=lead_sec, base=base)
        for t, q in zip(times, positions):
            if self._wait_ros(base + float(t), stop_event):
                return False
            self._publisher.publish(build_joint_trajectory(joint_names, [lead_sec], [q]))
        # 마지막 목표에 닿을 때까지 — 반환이 "그 점까지 갔다"를 뜻하게.
        return not self._wait_ros(base + float(times[-1]) + lead_sec, stop_event) \
            if times else True

    def _run_setpoints_direct(self, joint_names: Sequence[str], times: Sequence[float],
                              positions: Sequence[Sequence[float]], stop_event: threading.Event,
                              *, lead_sec: float, base: float) -> bool:
        """JGPC 의 :meth:`run_setpoints` — bridge 와 같은 명령을 설정값마다 하나씩."""
        order = self._reorder(joint_names)
        if self._setpoint_publisher is None:
            msg_type = JointState if self._command_format == COMMAND_FORMAT_JOINT_STATE \
                else Float64MultiArray
            self._setpoint_publisher = self._node.create_publisher(msg_type, self._topic, 10)
        n = len(times)
        for i in range(n):
            if self._wait_ros(base + float(times[i]), stop_event):
                return False
            # 다음 설정값도 이미 지났으면 이것은 낡았다 — 건너뛴다(마지막 하나는 늘 낸다).
            if i + 1 < n and base + float(times[i + 1]) <= self._ros_seconds():
                self.last_skipped_setpoints += 1
                continue
            self._setpoint_publisher.publish(
                self._setpoint_message([float(positions[i][k]) for k in order]))
        if self.last_skipped_setpoints:
            self._node.get_logger().info(
                f'skipped {self.last_skipped_setpoints}/{n} setpoint(s) that were already past')
        return not self._wait_ros(base + float(times[-1]) + lead_sec, stop_event) \
            if n else True

    def _reorder(self, joint_names: Sequence[str]) -> list:
        """``joint_names`` 의 값을 명령 채널 순서로 고르는 인덱스."""
        names = list(joint_names)
        if sorted(names) != sorted(self._channel_joints):
            raise ValueError(f'setpoint joints {names} do not match the command channel '
                             f'{list(self._channel_joints)}')
        return [names.index(j) for j in self._channel_joints]

    def _setpoint_message(self, positions: list):
        """bridge 출력과 같은 명령 — 이름 · 위치 · ``velocity`` 0 (비우면 펑션베이가 버린다)."""
        if self._command_format == COMMAND_FORMAT_JOINT_STATE:
            msg = JointState()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.name = list(self._channel_joints)
            msg.position = positions
            msg.velocity = [0.0] * len(positions)
            return msg
        return Float64MultiArray(data=positions)

    def _wait_ros(self, target: float, stop_event: threading.Event) -> bool:
        """ROS 시계가 ``target`` 초에 닿을 때까지 기다린다. 멈추면 True."""
        while True:
            remaining = target - self._ros_seconds()
            if remaining <= 0:
                return stop_event.is_set()
            if stop_event.wait(min(remaining, _SETPOINT_POLL_SEC)):
                return True

    def hold(self, joint_names: Sequence[str], positions: Sequence[float]) -> None:
        """JTC 를 지금 자세에 세운다(점 하나, ``time_from_start`` 0). JGPC 는 할 일이 없다 —
        스트리밍이 멈추면 마지막 지령에 선다."""
        if self._mode != 'jtc':
            return
        self._publisher.publish(build_joint_trajectory(joint_names, [0.0], [positions]))

    def close(self) -> None:
        """발행자를 정리한다 (idempotent)."""
        if self._streamer is not None:
            self._streamer.close()
            self._streamer = None
        if self._setpoint_publisher is not None:
            try:
                self._node.destroy_publisher(self._setpoint_publisher)
            finally:
                self._setpoint_publisher = None
        if self._publisher is not None:
            try:
                self._node.destroy_publisher(self._publisher)
            finally:
                self._publisher = None


__all__ = ['JointTrajectoryRunner', 'build_joint_trajectory', 'trajectory_duration']
