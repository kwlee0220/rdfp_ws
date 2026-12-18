"""``joint_target_adapter_node`` — 목표 timestamp 가 붙은 관절 목표 열을 JTC 로 넘긴다 (추론기 P2).

설계: docs/learning/추론기_배치_스택_구성.md §4.

입력 ``targets_topic`` (``trajectory_msgs/JointTrajectory``) 의 시간 규약은 추론 노드(P1)의
``~/arm_targets`` 와 같다 — 점 k 의 목표 timestamp = ``header.stamp + time_from_start``.
그것을 지금 기준 다점 궤적(``time_from_start = τ − now``, ``header.stamp`` 0 = 받는 즉시)으로
바꿔 JTC 에 보낸다. 새 메시지가 진행 중인 궤적을 대체하므로, 프레임이 빠지거나 추론이 늦어도
JTC 는 받아 둔 궤적을 이어 간다(발행 트리거 — 다점 궤적).

안전 가드(:mod:`.core`): 지난 점 제외 · 관절 한계 클램핑 · 속도 상한에서 자르기.

게이트: ``active_topic`` (``std_msgs/Bool``, TRANSIENT_LOCAL) 이 ``true`` 일 때만 넘긴다.
``false`` 가 되면 **지금의 명령 자세에 세운다**(점 하나, ``time_from_start`` 0) — 세우지 않으면
JTC 가 받아 둔 궤적(최대 약 1 s)을 끝까지 따라간다. 그리퍼 명령(``gripper_in_topic``)도 활성일
때만 ``gripper_out_topic`` 으로 넘긴다.

**스트리밍 백엔드(펑션베이, 2026-12-17)** — 컨트롤러가 없어 어댑터가 JTC 몫까지 한다. 목표 열을
같은 가드로 거른 뒤 **기억만 하고**, 프로파일 ``arm_command.publish_rate``(50 Hz) 타이머가 그 시점의
선형 보간 자세를 ``arm_command.topic``(``/input/panda_joint``) 으로 낸다. ``JointState`` 의
``velocity`` 는 0 으로 채운다 — 비우면 시뮬레이터가 명령을 통째로 버린다. 우리 쪽 중력 보상이 켜진
씬이면 스트리머와 같은 오프셋을 얹는다. 궤적 끝을 ``stream_tail_sec`` 넘기면 발행을 멈춘다 — 펑션베이
팔은 마지막 지령을 붙든다. 비활성이 되면 지금 자세를 한 번 내고 멈춘다.

시계는 백엔드 프로파일의 ``use_sim_time`` 을 따른다 — 목표 timestamp 와 ``now`` 가 같은 시계여야
``τ − now`` 가 성립한다.
"""
from __future__ import annotations

from typing import Optional

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rdfp_msgs.msg import GripperCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_control.backend_profiles import resolve_backend_channel
from robot_control.backends import get_backend
from robot_control.gravity import load_gravity_compensator
from robot_control.ros2_utils import log_periodic
from robot_control.target_adapter.core import (AdapterError, CommandMemory, adapt_targets,
                                               central_velocities, load_joint_limits,
                                               select_positions)

_DEFAULT_JTC_TOPIC = '/panda_arm_controller/joint_trajectory'
_DEFAULT_LIMITS = 'panda_real_joint_limits.yaml'
_DEFAULT_STREAM_RATE = 50.0
_VELOCITY_MODES = ('none', 'central')
_WARN_INTERVAL_SEC = 2.0


def _stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _duration(sec: float) -> Duration:
    """초를 ``Duration`` 으로 바꾼다. 정수 나노초로 먼저 반올림한다.

    소수부만 반올림하면 1.9999999999 s 가 (1 s, 1e9 ns) → ``% 1e9`` 로 (1 s, 0) 이 되어 1 초를
    잃는다 — 격자 시간의 부동소수 오차로 실제로 났고, 다점 궤적의 시간이 뒤로 가서 메시지째 거부됐다.
    """
    total = int(round(max(0.0, sec) * 1e9))
    return Duration(sec=total // 1_000_000_000, nanosec=total % 1_000_000_000)


class JointTargetAdapter(Node):
    """관절 목표 열 → JTC 다점 궤적. 활성이 아니면 아무것도 넘기지 않는다."""

    def __init__(self) -> None:
        super().__init__('joint_target_adapter')
        p = self.declare_parameter
        p('backend', '')
        p('targets_topic', 'act_inference/arm_targets')
        p('active_topic', 'act_inference/active')
        p('gripper_in_topic', 'act_inference/gripper_cmd')
        p('gripper_out_topic', 'gripper_cmds')
        p('output_topic', '')               # 비우면 JTC 는 기본 토픽, 스트리밍은 프로파일 채널
        p('stream_tail_sec', 0.2)           # 스트리밍: 궤적 끝을 이만큼 넘기면 발행을 멈춘다
        p('joint_states_topic', 'joint_states')
        p('joint_names', [f'panda_joint{i}' for i in range(1, 8)])
        p('limits_file', '')                # 비우면 robot_control share 의 실제 스펙
        p('joint_limit_margin', 0.02)       # rad — 위치 한계에서 안쪽 여유
        p('velocity_scale', 0.5)            # 허용 속도 = 이 값 × max_velocity
        p('min_lead_sec', 0.02)             # 이보다 가까운 점은 지난 점으로 본다
        p('velocity_mode', 'none')          # none: 위치만(선형) · central: 중앙 차분 속도
        p('forward_gripper', True)
        p('stale_warn_sec', 1.0)            # 활성인데 입력이 이만큼 없으면 경고
        p('log_every', 50)

        g = self.get_parameter
        self.backend = str(g('backend').value)
        if not self.backend:
            raise ValueError('parameter backend is required (e.g. panda_isaac)')
        channel = resolve_backend_channel(self.backend)
        mode = channel['arm_command_mode']
        if mode not in ('jtc', 'jgpc'):
            raise ValueError(f'backend {self.backend!r} uses unknown arm command mode {mode!r}')
        self.streaming = mode == 'jgpc'
        self._follow_profile_clock()

        self.joint_names = [str(n) for n in g('joint_names').value]
        limits_file = str(g('limits_file').value) or os.path.join(
            get_package_share_directory('robot_control'), 'config', _DEFAULT_LIMITS)
        self.limits = load_joint_limits(limits_file, self.joint_names)
        self.margin = float(g('joint_limit_margin').value)
        self.velocity_scale = float(g('velocity_scale').value)
        self.min_lead = float(g('min_lead_sec').value)
        self.velocity_mode = str(g('velocity_mode').value)
        if self.velocity_mode not in _VELOCITY_MODES:
            raise ValueError(f'velocity_mode must be one of {_VELOCITY_MODES}, '
                             f'got {self.velocity_mode!r}')
        self.forward_gripper = bool(g('forward_gripper').value)
        self.stale_warn = float(g('stale_warn_sec').value)
        self.log_every = int(g('log_every').value)

        self.active = False
        self.memory = CommandMemory()
        self.measured: Optional[list] = None
        self.last_input: Optional[float] = None
        self._warn_ts = 0.0
        self._stats = self._new_stats()

        self.output_topic = str(g('output_topic').value) or (
            str(channel['arm_command_topic']) if self.streaming else _DEFAULT_JTC_TOPIC)
        self._gravity = None
        if self.streaming:
            self.command_format = str(channel['arm_command_format'])
            self.stream_tail = float(g('stream_tail_sec').value)
            rate = get_backend(self.backend).arm_command_publish_rate or _DEFAULT_STREAM_RATE
            self.stream_rate = float(rate)
            self._gravity = load_gravity_compensator(self.backend)
            msg_type = JointState if self.command_format == 'joint_state' else Float64MultiArray
            self.arm_pub = self.create_publisher(msg_type, self.output_topic, 10)
            self.create_timer(1.0 / self.stream_rate, self._on_stream)
        else:
            self.arm_pub = self.create_publisher(JointTrajectory, self.output_topic, 10)
        self.grip_pub = self.create_publisher(GripperCommand, str(g('gripper_out_topic').value), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, str(g('active_topic').value), self._on_active, latched)
        self.create_subscription(JointTrajectory, str(g('targets_topic').value),
                                 self._on_targets, 10)
        self.create_subscription(GripperCommand, str(g('gripper_in_topic').value),
                                 self._on_gripper, 10)
        self.create_subscription(JointState, str(g('joint_states_topic').value),
                                 self._on_joint_state, 50)
        self.create_timer(0.5, self._watchdog)

        lim = ', '.join(f'{n}[{x.lower:+.3f},{x.upper:+.3f}]' for n, x in
                        zip(self.joint_names, self.limits))
        self.get_logger().info(
            f'joint_target_adapter: {g("targets_topic").value} -> {self.output_topic} '
            f'(backend={self.backend}, velocity_scale={self.velocity_scale}, '
            f'margin={self.margin} rad, min_lead={self.min_lead} s, '
            f'velocity_mode={self.velocity_mode}, limits={limits_file}: {lim})')
        if self.streaming:
            self.get_logger().info(
                f'streaming mode ({self.backend}): {self.command_format} at {self.stream_rate:g} '
                f'Hz, tail {self.stream_tail} s, gravity offset '
                f'{"on" if self._gravity is not None else "off (none for this scene)"}')

    # ----- 시계 ---------------------------------------------------------------

    def _follow_profile_clock(self) -> None:
        """백엔드 프로파일이 sim 시계면 ``use_sim_time`` 을 켠다(명시해 켠 경우는 그대로)."""
        if not get_backend(self.backend).use_sim_time:
            return
        if self.get_parameter('use_sim_time').value:
            return
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.get_logger().info(f'use_sim_time enabled from the {self.backend} profile')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ----- 입력 ---------------------------------------------------------------

    def _on_joint_state(self, msg: JointState) -> None:
        try:
            self.measured = select_positions(msg.name, msg.position, self.joint_names)
        except AdapterError:
            pass  # 손가락만 실은 메시지 등 — 팔 관절이 다 있는 메시지만 쓴다

    def _on_active(self, msg: Bool) -> None:
        if bool(msg.data) == self.active:
            return
        self.active = bool(msg.data)
        if self.active:
            # 비활성 동안 다른 주체(MoveIt return_home 등)가 팔을 옮겼을 수 있다 — 기억을 버리고
            # 첫 메시지의 출발점은 측정 자세로 잡는다.
            self.memory.clear()
            self.last_input = None
            self._stats = self._new_stats()
            self._log_other_publishers()
            self.get_logger().info('activated: forwarding targets to the controller')
        else:
            self._hold()
            self._log_stats(final=True)
            self.get_logger().info('deactivated: holding the arm at the commanded pose')

    def _on_gripper(self, msg: GripperCommand) -> None:
        if self.active and self.forward_gripper:
            self.grip_pub.publish(msg)
            self.get_logger().info(f'gripper -> {msg.goal}')

    def _on_targets(self, msg: JointTrajectory) -> None:
        if not self.active:
            self._stats['ignored_inactive'] += 1
            return
        clock_now = self.get_clock().now()
        now = clock_now.nanoseconds * 1e-9
        self.last_input = now
        if not self.memory.empty and now < self.memory.start:
            self.get_logger().warning('clock moved backwards — forgetting the last trajectory')
            self.memory.clear()
        try:
            base = _stamp_sec(msg.header.stamp)
            times = [base + _stamp_sec(pt.time_from_start) for pt in msg.points]
            positions = [select_positions(msg.joint_names, pt.positions, self.joint_names)
                         for pt in msg.points]
            reference = self._reference(now)
            if reference is None:
                self._warn('no joint_states yet and nothing commanded — dropping targets')
                self._stats['rejected'] += 1
                return
            result = adapt_targets(times, positions, now=now, reference=reference,
                                   limits=self.limits, joint_names=self.joint_names,
                                   margin=self.margin, velocity_scale=self.velocity_scale,
                                   min_lead=self.min_lead)
        except AdapterError as exc:
            self._warn(f'targets rejected: {exc}')
            self._stats['rejected'] += 1
            return

        st = self._stats
        st['messages'] += 1
        st['dropped_past'] += result.dropped_past
        st['clamped'] += result.clamped
        st['truncated'] += result.truncated
        if result.reason is not None:
            self._warn(f'trajectory cut at {len(result.times)}/{len(times)} point(s): '
                       f'{result.reason}')
        if result.empty:
            st['rejected'] += 1
            return  # JTC 는 받아 둔 궤적을 이어 간다
        if not self.streaming:
            self.arm_pub.publish(self._build(result, reference, clock_now.to_msg()))
        # 스트리밍은 기억만 한다 — 타이머가 보간해 낸다(`_on_stream`).
        self.memory.record(now, reference, result.absolute_times, result.positions)
        st['points'].append(len(result.times))
        st['lead_ms'].append(result.times[0] * 1e3)
        if self.log_every > 0 and st['messages'] % self.log_every == 0:
            self._log_stats()

    def _reference(self, now: float) -> Optional[list]:
        """지금의 명령 자세 — 보낸 궤적이 있으면 그 보간, 없으면 측정 자세."""
        if not self.memory.empty:
            return self.memory.position_at(now)
        return list(self.measured) if self.measured is not None else None

    def _build(self, result, reference, stamp) -> JointTrajectory:
        """``time_from_start`` 를 잰 ``now`` 를 ``header.stamp`` 에 싣는다.

        0 으로 두면 JTC 가 **받은 주기(update)** 를 시작점으로 잡아 궤적 전체가 전달 · 주기 지연
        δ(수 ms ~ 10 ms) 만큼 뒤로 밀린다. 그러면 대체되는 순간 명령 위치가 ``v·δ`` 만큼 뒤로 물러나
        100 ms 마다 속도가 꺼진다(mock 실측: 0.47 rad/s 에서 가속도 스파이크 50 rad/s²). 절대
        timestamp 로 묶으면 새 궤적이 직전 궤적과 같은 시간축에 놓인다.
        """
        out = JointTrajectory()
        out.header.stamp = stamp
        out.joint_names = list(self.joint_names)
        velocities = central_velocities(result.times, result.positions, reference) \
            if self.velocity_mode == 'central' else None
        for k, (t, q) in enumerate(zip(result.times, result.positions)):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            if velocities is not None:
                pt.velocities = [float(v) for v in velocities[k]]
            pt.time_from_start = _duration(t)
            out.points.append(pt)
        return out

    # ----- 스트리밍 (펑션베이) ----------------------------------------------------

    def _on_stream(self) -> None:
        """지금 시각의 명령 자세를 낸다. 궤적 끝을 ``stream_tail`` 넘기면 멈춘다(팔이 붙든다)."""
        if not self.active or self.memory.empty:
            return
        now = self._now()
        if now > self.memory.end + self.stream_tail:
            return
        self.arm_pub.publish(self._build_command(self.memory.position_at(now)))

    def _build_command(self, positions):
        """스트리밍 명령 한 개. ``velocity`` 를 0 으로 채운다 — 비우면 펑션베이가 버린다."""
        q = [float(v) for v in positions]
        if self._gravity is not None:
            q = list(self._gravity.compensate(q))
        if self.command_format == 'joint_state':
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joint_names)
            msg.position = q
            msg.velocity = [0.0] * len(q)
            return msg
        return Float64MultiArray(data=q)

    # ----- 정지 · 감시 ---------------------------------------------------------

    def _hold(self) -> None:
        """지금의 명령 자세에 세운다. 보낸 것이 없으면 아무것도 하지 않는다(팔을 안 건드렸다)."""
        if self.memory.empty:
            return
        q = self.memory.position_at(self._now())
        if self.streaming:
            self.arm_pub.publish(self._build_command(q))
            self.memory.clear()
            return
        out = JointTrajectory()
        out.joint_names = list(self.joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = _duration(0.0)
        out.points.append(pt)
        self.arm_pub.publish(out)
        self.memory.clear()

    def _watchdog(self) -> None:
        if not self.active or self.last_input is None or self.stale_warn <= 0:
            return
        idle = self._now() - self.last_input
        if idle > self.stale_warn:
            self._warn(f'active but no targets for {idle:.2f} s — the arm stops at the '
                       'end of the last trajectory')

    def _log_other_publishers(self) -> None:
        """출력 토픽의 다른 발행자를 알린다 — servo relay · 트윈이 같은 JTC 토픽을 쓴다(§7)."""
        try:
            infos = self.get_publishers_info_by_topic(self.output_topic)
        except Exception:  # noqa: BLE001 — 진단용이라 실패해도 진행한다
            return
        me = self.get_fully_qualified_name()
        others = sorted({f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in infos} - {me})
        if others:
            self.get_logger().warning(
                f'other publisher(s) on {self.output_topic}: {", ".join(others)} — keep teleop '
                'and twin arm operations off while inference runs')

    # ----- 로그 ---------------------------------------------------------------

    @staticmethod
    def _new_stats() -> dict:
        return {'messages': 0, 'rejected': 0, 'dropped_past': 0, 'clamped': 0, 'truncated': 0,
                'ignored_inactive': 0, 'points': [], 'lead_ms': []}

    def _log_stats(self, final: bool = False) -> None:
        st = self._stats
        if not st['messages'] and not st['rejected']:
            return
        pts, lead = st['points'], st['lead_ms']
        span = (f'points {min(pts)}~{max(pts)}, first-point lead {min(lead):.0f}~{max(lead):.0f} '
                f'ms') if pts else 'no points sent'
        self.get_logger().info(
            f'{"session" if final else "running"} stats: {st["messages"]} msg(s), {span}, '
            f'rejected {st["rejected"]}, past points {st["dropped_past"]}, clamped values '
            f'{st["clamped"]}, cut points {st["truncated"]}')

    def _warn(self, message: str) -> None:
        self._warn_ts = log_periodic(self.get_logger().warning, message, self._warn_ts,
                                     _WARN_INTERVAL_SEC)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = JointTargetAdapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
