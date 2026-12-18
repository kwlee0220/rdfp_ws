"""ACT 추론 노드 (P1) — 카메라 프레임마다 정책을 돌려 앞으로의 관절 목표 열을 낸다.

설계: docs/learning/추론기_배치_스택_구성.md, 앙상블: docs/learning/Temporal_Ensembling_설명.md.

흐름(활성 상태에서 프레임 하나)::

    프레임 stamp t_i ─▶ qpos(t_i) 보간 ─▶ 정책 chunk (정규화)
        ─▶ planner 에 넣음 (슬롯 = stamp 격자) ─▶ 슬롯 n0+Δ … 의 목표 열
        ─▶ 지난 점(τ ≤ now) 제외 ─▶ 역정규화 ─▶ ~/arm_targets · ~/gripper_cmd

**출력은 팔을 움직이지 않는다.** ``~/arm_targets`` 는 비공개 토픽이고, 그것을 JTC 로 넘기는 것은
어댑터(P2)의 일이다 — 관절 한계 클램핑 · 스텝당 변화량 제한 같은 안전 가드도 P2 에 있다.
``~/gripper_cmd`` 도 비공개다 — 그리퍼를 실제로 움직이려면 ``/gripper_cmds`` 로 remap 한다.

``~/arm_targets`` (``trajectory_msgs/JointTrajectory``) 의 시간 규약:
``header.stamp`` = 프레임 stamp ``t_i``, 점 k 의 목표 timestamp = ``header.stamp +
time_from_start``. 이미 지난 점은 싣지 않는다. 다점 궤적이라 다음 메시지가 올 때까지 쓸
목표가 들어 있다(발행 트리거 — 스택 구성 문서 §4.1).

**추가 카메라(손목 등, 2026-12-15).** 체크포인트의 ``extra_cameras`` 가 있으면 그 토픽도 구독해
기준 프레임마다 **같은 시각이거나 바로 앞** 프레임을 짝으로 넣는다(export 와 같은 규칙,
``max_extra_lag_sec``). 같은 tick 의 짝이 아직 안 왔으면 ``extra_wait_sec`` 까지 기다린다 —
도착 순서가 정해져 있지 않아, 안 기다리면 학습(시차 0)과 달리 한 프레임 앞 영상을 먹인다.
짝이 없으면 그 프레임은 건너뛴다. P3 는 추가 카메라의 실측 주기도 학습 주기와 대조한다.

**압축 카메라(펑션베이, 2026-12-17).** 이름이 ``…/compressed`` 인 카메라 토픽(주 · 추가 모두)은
``sensor_msgs/CompressedImage`` 로 구독하고 JPEG 을 PyAV 로 ``rgb24`` 로 푼다 — 학습 로더와 같은
디코더다(``observation.rgb_from_compressed``).

서비스 ``~/enable`` (``std_srvs/SetBool``): ``true`` 면 P3 대조를 통과했을 때만 켜고, 켤 때마다
정책 · planner · 그리퍼 래치를 비운다(회차 시작). ``false`` 면 끈다. 켜진 지
``max_duration_sec`` 가 지나면 스스로 끈다. 상태는 ``~/active`` (TRANSIENT_LOCAL) 로 낸다.
"""
from __future__ import annotations

from typing import Optional

import statistics
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rdfp_msgs.msg import GripperCommand, GripperState
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_control.backends import get_backend
from robot_control.camera.qos import (
    image_qos, publisher_reliabilities, choose_reliability, ready_to_subscribe, validate_setting)

from .checkpoint import MetadataError, build_deploy_spec, check_deploy, load_checkpoint_info
from .observation import (
    ExtraFrameBuffer, FrameRateMeter, GripperWidthBuffer, JointStateBuffer, ObservationError,
    is_compressed_topic, require_jpeg_decoder, rgb_from_compressed, rgb_from_image)
from .planner import GripperLatch, NonMonotonicFrameError, OffGridError, make_planner


def _stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _rgb(msg) -> np.ndarray:
    """카메라 메시지(``Image`` · ``CompressedImage``)를 RGB HWC uint8 로."""
    if isinstance(msg, CompressedImage):
        return rgb_from_compressed(msg.format, msg.data)
    return rgb_from_image(msg.encoding, msg.height, msg.width, msg.step, msg.data)


def _duration(sec: float) -> Duration:
    """초를 ``Duration`` 으로 바꾼다. 정수 나노초로 먼저 반올림한다.

    소수부만 반올림하면 1.9999999999 s 가 (1 s, 1e9 ns) → ``% 1e9`` 로 (1 s, 0) 이 되어 1 초를
    잃는다 — 격자 시간의 부동소수 오차로 실제로 났고, 다점 궤적의 시간이 뒤로 가서 메시지째 거부됐다.
    """
    total = int(round(max(0.0, sec) * 1e9))
    return Duration(sec=total // 1_000_000_000, nanosec=total % 1_000_000_000)


class ActInferenceNode(Node):

    def __init__(self) -> None:
        super().__init__('act_inference')
        self._declare_parameters()
        p = self.get_parameter
        self.backend = p('backend').value or ''
        if self.backend:
            self._follow_profile_clock()

        self.info = load_checkpoint_info(p('checkpoint_dir').value)
        spec = self.info.spec
        self.delta_sec = float(p('delta_sec').value)
        self.step_sec = float(p('step_sec').value)
        self.horizon_steps = int(p('horizon_steps').value)
        self.max_duration_sec = float(p('max_duration_sec').value)
        self.camera_hz_tol = float(p('camera_hz_tol').value)
        self.log_every = int(p('log_every').value)
        self.camera_topic = p('camera_topic').value or spec.camera_topic
        self.reliability_setting = validate_setting(p('image_reliability').value)
        self.extra_topics = self._resolve_extra_topics(p('extra_camera_topics').value)
        self.max_extra_lag_sec = float(p('max_extra_lag_sec').value)
        self.extra_wait_sec = float(p('extra_wait_sec').value)
        if any(is_compressed_topic(t) for t in [self.camera_topic, *self.extra_topics]):
            require_jpeg_decoder()

        # torch · lerobot 은 여기서 처음 import 된다 (policy_runner 참조).
        from .policy_runner import ActPolicyRunner
        t0 = time.perf_counter()
        self.runner = ActPolicyRunner(self.info, device=p('device').value)
        self.runner.warmup(int(p('warmup_iterations').value))
        self.get_logger().info(
            f'checkpoint loaded: {self.info.path} (step {self.info.step}, chunk {self.runner.chunk_size}, '
            f'image {self.runner.image_shape} + {len(self.runner.extra_keys)} extra, '
            f'state {self.runner.state_dim}, action {self.runner.action_dim}) '
            f'in {time.perf_counter() - t0:.1f}s')
        n_arm = len(spec.arm_joints)
        n_grip = len(spec.gripper_symbols)
        if self.runner.action_dim != n_arm + n_grip:
            raise ValueError(f'action dim {self.runner.action_dim} != arm {n_arm} + gripper {n_grip}')
        if self.runner.state_dim != n_arm + 1:
            raise ValueError(f'state dim {self.runner.state_dim} != arm {n_arm} + gripper width 1')

        self.frame_grid = self._resolve_frame_grid(p('frame_grid').value)
        self.planner = make_planner(
            p('mode').value, chunk_len=self.runner.chunk_size, step=self.step_sec, delta=self.delta_sec,
            ensemble_coeff=float(p('ensemble_coeff').value), chunk_exec_steps=int(p('chunk_exec_steps').value),
            resample=self.frame_grid == 'resample')
        self.mode = p('mode').value
        self.latch = GripperLatch(spec.gripper_symbols)
        self.joints = JointStateBuffer(spec.arm_joints)
        self.widths = GripperWidthBuffer()
        self.meter = FrameRateMeter(int(p('camera_hz_window').value))
        self.extra_buffers = [ExtraFrameBuffer() for _ in self.extra_topics]
        self.extra_meters = [FrameRateMeter(int(p('camera_hz_window').value)) for _ in self.extra_topics]
        # 짝을 기다리는 기준 프레임 하나: (msg, 벽시계 마감). 다음 기준 프레임이 오기 전에 끝난다.
        self._pending: Optional[tuple] = None

        self.active = False
        self.active_since: Optional[float] = None
        self._p3_logged = False
        self._reset_stats()

        self.arm_pub = self.create_publisher(JointTrajectory, '~/arm_targets', 10)
        self.grip_pub = self.create_publisher(GripperCommand, '~/gripper_cmd', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.active_pub = self.create_publisher(Bool, '~/active', latched)
        self._publish_active()

        self.create_subscription(JointState, p('joint_states_topic').value, self._on_joint_state, 50)
        self.create_subscription(GripperState, p('gripper_states_topic').value, self._on_gripper_state, 10)
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_timer(0.5, self._on_watchdog)
        self._image_subs: dict = {}
        self._probe_timer = self.create_timer(0.5, self._try_subscribe_image)
        self._try_subscribe_image()
        if self.extra_topics:
            self.create_timer(0.01, self._on_pending_deadline)
        extra = f' + extra {self.extra_topics}' if self.extra_topics else ''
        self.get_logger().info(
            f'ready (mode {self.mode}, frame grid {self.frame_grid}, horizon {self.horizon_steps} steps, '
            f'camera {self.camera_topic}{extra}, '
            f'outputs ~/arm_targets ~/gripper_cmd) — call ~/enable to start')

    # ----- 파라미터 · 시계 ------------------------------------------------------

    def _resolve_frame_grid(self, value: str) -> str:
        """``frame_grid`` 를 ``strict`` · ``resample`` 로 정한다. ``auto`` 는 백엔드 시계를 본다."""
        value = str(value or 'auto')
        if value not in ('auto', 'strict', 'resample'):
            raise ValueError(f"frame_grid must be 'auto', 'strict' or 'resample', got {value!r}")
        if value != 'auto':
            return value
        if self.backend and not get_backend(self.backend).use_sim_time:
            return 'resample'
        return 'strict'

    def _declare_parameters(self) -> None:
        self.declare_parameter('checkpoint_dir', '')
        self.declare_parameter('device', 'cuda')
        self.declare_parameter('mode', 'ensemble')               # ensemble (b) | chunk (c)
        self.declare_parameter('ensemble_coeff', 0.01)
        self.declare_parameter('chunk_exec_steps', 10)
        self.declare_parameter('horizon_steps', 10)
        self.declare_parameter('delta_sec', 0.1)
        self.declare_parameter('step_sec', 0.1)
        self.declare_parameter('camera_topic', '')               # 비우면 학습 규약의 토픽
        self.declare_parameter('extra_camera_topics', '')        # 쉼표 목록. 비우면 체크포인트의 토픽
        self.declare_parameter('max_extra_lag_sec', 0.15)        # export 기본과 같다
        self.declare_parameter('extra_wait_sec', 0.05)           # 같은 tick 의 짝을 기다리는 한도(벽시계)
        self.declare_parameter('image_reliability', 'reliable')  # reliable | best_effort | auto
        self.declare_parameter('joint_states_topic', 'joint_states')
        self.declare_parameter('gripper_states_topic', 'gripper_states')
        self.declare_parameter('backend', '')
        # 프레임 timestamp 격자 — auto: 백엔드가 sim 시계면 strict(Isaac — 격자 밖이면 멈춘다), 벽시계면
        # resample(펑션베이 — chunk 를 격자 칸에 보간해 넣는다). planner 머리말 참고.
        self.declare_parameter('frame_grid', 'auto')
        self.declare_parameter('camera_hz_window', 30)
        self.declare_parameter('camera_hz_tol', 0.2)
        self.declare_parameter('max_duration_sec', 60.0)         # 0 이면 끄지 않는다
        self.declare_parameter('warmup_iterations', 3)
        self.declare_parameter('log_every', 50)
        if not self.get_parameter('checkpoint_dir').value:
            raise ValueError('parameter checkpoint_dir is required')

    def _follow_profile_clock(self) -> None:
        """백엔드 프로파일이 sim 시계면 ``use_sim_time`` 을 켠다.

        프레임 stamp 와 ``now`` 가 같은 시계여야 목표 timestamp 계산(``τ − now``)이 성립한다.
        명시해 켠 경우는 그대로 둔다(``teleop_keyboard`` 와 같은 규칙).
        """
        if not get_backend(self.backend).use_sim_time:
            return
        if self.get_parameter('use_sim_time').value:
            return
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.get_logger().info(f'use_sim_time enabled from the {self.backend} profile')

    def _resolve_extra_topics(self, value: str) -> list:
        """추가 카메라 토픽 — 체크포인트 순서. 덮어쓸 때는 수가 같아야 한다."""
        trained = [topic for _, topic in self.info.extra_cameras]
        if not value:
            return trained
        topics = [t.strip() for t in value.split(',') if t.strip()]
        if len(topics) != len(trained):
            raise ValueError(f'extra_camera_topics {topics} must list {len(trained)} topic(s) '
                             f'(checkpoint: {trained})')
        return topics

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ----- 구독 -----------------------------------------------------------------

    def _try_subscribe_image(self) -> None:
        """영상 구독 — ``auto`` 는 발행자가 보일 때까지 미룬다(레코더 · 뷰어와 같은 규칙).

        Isaac 카메라(raw 0.9 MB)는 RELIABLE 로 받아야 한다 — BEST_EFFORT 면 같은 호스트의 공유
        메모리 경로에서 절반 가까이 잃는다(isaac_카메라_프레임_손실_조사.md). 큐 깊이는 1(최신
        한 장)이다 — 추론이 늦으면 밀린 프레임 대신 최신 것을 쓴다.
        """
        wanted = [(self.camera_topic, self._on_image, 1)]
        for j, topic in enumerate(self.extra_topics):
            # 추가 카메라는 짝을 고를 몇 장을 버퍼에 두므로 큐도 몇 장 받는다.
            wanted.append((topic, lambda msg, j=j: self._on_extra_image(j, msg), 4))
        for topic, callback, depth in wanted:
            if topic in self._image_subs:
                continue
            publishers = publisher_reliabilities(self, topic)
            if not ready_to_subscribe(self.reliability_setting, publishers):
                continue
            reliability = choose_reliability(self.reliability_setting, publishers)
            msg_type = CompressedImage if is_compressed_topic(topic) else Image
            self._image_subs[topic] = self.create_subscription(msg_type, topic, callback,
                                                               image_qos(reliability, depth))
            self.get_logger().info(f'subscribed {topic} ({msg_type.__name__}, {reliability}, depth {depth})')
        if len(self._image_subs) == len(wanted):
            self._probe_timer.cancel()

    def _on_joint_state(self, msg: JointState) -> None:
        self.joints.push(_stamp_sec(msg.header.stamp), msg.name, msg.position)

    def _on_gripper_state(self, msg: GripperState) -> None:
        self.widths.push(_stamp_sec(msg.header.stamp), msg.width)

    # ----- 활성화 · P3 -----------------------------------------------------------

    def _p3_check(self) -> tuple:
        """(통과 여부, 메시지). 실측 주기는 최근 ``camera_hz_window`` 프레임에서 낸다.

        추가 카메라도 같은 허용 오차로 학습 주기(``camera_hz``)와 견준다 — export 가 기준
        카메라와 같은 주기로 짝지었으므로, 주기가 다르면 짝의 시차 분포가 학습과 달라진다.
        """
        if not self.meter.ready:
            return False, (f'camera rate not measured yet ({self.camera_topic}: need '
                           f'{self.meter.window} frames)')
        deploy = build_deploy_spec(self.info.spec, delta_sec=self.delta_sec, step_sec=self.step_sec,
                                   camera_topic=self.camera_topic, camera_hz=self.meter.hz(),
                                   backend=self.backend, extra_camera_topics=tuple(self.extra_topics))
        try:
            warnings = check_deploy(self.info.spec, deploy, camera_hz_tol=self.camera_hz_tol)
        except MetadataError as exc:
            return False, str(exc)
        train_hz = self.info.spec.camera_hz
        extra_notes = []
        for topic, meter in zip(self.extra_topics, self.extra_meters):
            if not meter.ready:
                return False, f'extra camera rate not measured yet ({topic}: need {meter.window} frames)'
            hz = meter.hz()
            if train_hz and (hz is None or abs(hz - train_hz) > self.camera_hz_tol * train_hz):
                return False, f'extra camera {topic} runs at {hz} Hz, train camera_hz {train_hz:.2f}'
            extra_notes.append(f'{topic} {hz:.2f} Hz')
        note = f'P3 passed (camera {deploy.camera_hz:.2f} Hz vs train {train_hz:.2f} Hz'
        if extra_notes:
            note += '; extra ' + ', '.join(extra_notes)
        return True, '; '.join([note + ')'] + warnings)

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if not request.data:
            self._deactivate('disabled by request')
            response.success, response.message = True, 'disabled'
            return response
        ok, message = self._p3_check()
        if not ok:
            self.get_logger().warning(f'enable refused: {message}')
            response.success, response.message = False, message
            return response
        if not len(self.joints):
            response.success, response.message = False, 'no joint_states received yet'
            return response
        # 쉬던 GPU 의 첫 호출은 지연 예산(100 ms)을 넘는다(실측 110~140 ms) — 켜기 전에 치른다.
        # warmup 이 끝에서 정책을 reset 한다.
        self.runner.warmup(1)
        self.planner.reset()
        self.latch.reset()
        self._pending = None
        self.active = True
        self.active_since = self._now()
        self._reset_stats()
        self._publish_active()
        self.get_logger().info(f'enabled — {message}')
        response.success, response.message = True, message
        return response

    def _deactivate(self, reason: str) -> None:
        if not self.active:
            return
        self.active = False
        self.active_since = None
        self._pending = None
        self._publish_active()
        self._log_stats(final=True)
        self.get_logger().info(f'inactive: {reason}')

    def _publish_active(self) -> None:
        self.active_pub.publish(Bool(data=self.active))

    def _on_watchdog(self) -> None:
        if not self._p3_logged and self.meter.ready and all(m.ready for m in self.extra_meters):
            self._p3_logged = True
            ok, message = self._p3_check()
            if ok:
                self.get_logger().info(message)
            else:
                self.get_logger().error(f'enable will be refused: {message}')
        if (self.active and self.max_duration_sec > 0 and self.active_since is not None
                and self._now() - self.active_since >= self.max_duration_sec):
            self._deactivate(f'max_duration_sec ({self.max_duration_sec:.0f}s) reached')

    # ----- 프레임 → 목표 ---------------------------------------------------------

    def _on_image(self, msg) -> None:
        t_frame = _stamp_sec(msg.header.stamp)
        self.meter.push(t_frame)
        if not self.active:
            return
        try:
            if not self.planner.wants(t_frame):
                self._stats['unused_frames'] += 1
                return
        except OffGridError as exc:
            self.get_logger().error(f'{exc} — stopping')
            self._deactivate('frame stamp off grid')
            return
        if self._pending is not None:
            # 앞 프레임이 아직 짝을 기다리고 있었다 — 있는 것으로 처리한다(순서를 지킨다).
            self._flush_pending()
            if not self.active:
                return
        if all(b.reached(t_frame) for b in self.extra_buffers):
            self._process_frame(msg)
        else:
            self._pending = (msg, time.monotonic() + self.extra_wait_sec)

    def _on_extra_image(self, j: int, msg) -> None:
        t = _stamp_sec(msg.header.stamp)
        self.extra_meters[j].push(t)
        self.extra_buffers[j].push(t, msg)
        if self._pending is not None:
            t_frame = _stamp_sec(self._pending[0].header.stamp)
            if all(b.reached(t_frame) for b in self.extra_buffers):
                self._flush_pending()

    def _on_pending_deadline(self) -> None:
        if self._pending is not None and time.monotonic() >= self._pending[1]:
            self._stats['wait_timeouts'] += 1
            self._flush_pending()

    def _flush_pending(self) -> None:
        msg, deadline = self._pending
        self._pending = None
        self._stats['waited_ms'].append(max(0.0, self.extra_wait_sec - (deadline - time.monotonic())) * 1000.0)
        self._process_frame(msg)

    def _process_frame(self, msg) -> None:
        t_frame = _stamp_sec(msg.header.stamp)
        try:
            rgb = _rgb(msg)
            qpos = np.asarray(self.joints.at(t_frame) + (self.widths.at(t_frame),), dtype=np.float32)
            extra = []
            for buffer in self.extra_buffers:
                emsg, lag = buffer.pick(t_frame, self.max_extra_lag_sec)
                extra.append(_rgb(emsg))
                self._stats['extra_lag_ms'].append(lag * 1000.0)
        except ObservationError as exc:
            self.get_logger().warning(f'frame skipped: {exc}', throttle_duration_sec=2.0)
            self._stats['skipped_frames'] += 1
            return

        t0 = time.perf_counter()
        try:
            chunk = self.runner.predict(rgb, qpos, extra)
        except ValueError as exc:
            self.get_logger().error(f'inference failed: {exc} — stopping')
            self._deactivate('inference failed')
            return
        infer_ms = (time.perf_counter() - t0) * 1000.0

        try:
            n0 = self.planner.add(t_frame, chunk)
        except NonMonotonicFrameError as exc:
            # 같은 프레임이 두 번 왔거나 순서가 바뀐 것이면 버린다. sim 시계가 되감겼으면
            # 모든 슬롯이 틀리므로 멈춘다(Isaac 재시작).
            if self.planner.grid.t_ref is not None and t_frame < self.planner.grid.t_ref:
                self.get_logger().error(f'{exc}: clock went back — stopping')
                self._deactivate('clock went back')
            else:
                self.get_logger().warning(f'frame dropped: {exc}')
            return
        except OffGridError as exc:
            self.get_logger().error(f'{exc} — stopping')
            self._deactivate('frame stamp off grid')
            return

        first = self.planner.first_target_slot(n0)
        targets = self.planner.targets(first, self.horizon_steps)
        self.planner.drop_before(first)
        now = self._now()
        future = [(n, v) for n, v in targets if self.planner.grid.time(n) > now]
        self._stats['skipped_points'] += len(targets) - len(future)
        if not future:
            self.get_logger().warning(f'no future target (frame lag {(now - t_frame) * 1000:.0f} ms)',
                                      throttle_duration_sec=2.0)
            self._record(now - t_frame, infer_ms, 0)
            return

        values = self.runner.unnormalize(np.stack([v for _, v in future]))
        self._publish_arm(msg.header.stamp, t_frame, [n for n, _ in future], values)
        n_arm = len(self.info.spec.arm_joints)
        symbol = self.latch.update(values[0, n_arm:])
        if symbol is not None:
            cmd = GripperCommand(goal=symbol)
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.grip_pub.publish(cmd)
            self.get_logger().info(f'gripper -> {symbol}')
        self._record(self._now() - t_frame, infer_ms, len(future))

    def _publish_arm(self, stamp, t_frame: float, slots: list, values: np.ndarray) -> None:
        n_arm = len(self.info.spec.arm_joints)
        traj = JointTrajectory()
        traj.header.stamp = stamp
        traj.joint_names = list(self.info.spec.arm_joints)
        for n, row in zip(slots, values):
            point = JointTrajectoryPoint()
            point.positions = [float(x) for x in row[:n_arm]]
            point.time_from_start = _duration(self.planner.grid.time(n) - t_frame)
            traj.points.append(point)
        self.arm_pub.publish(traj)

    # ----- 지연 통계 ---------------------------------------------------------------

    def _reset_stats(self) -> None:
        self._stats = {'lag_ms': [], 'infer_ms': [], 'points': [], 'skipped_points': 0, 'frames': 0,
                       'unused_frames': 0, 'skipped_frames': 0, 'extra_lag_ms': [], 'waited_ms': [],
                       'wait_timeouts': 0}

    def _record(self, lag_sec: float, infer_ms: float, points: int) -> None:
        s = self._stats
        s['frames'] += 1
        s['lag_ms'].append(lag_sec * 1000.0)
        s['infer_ms'].append(infer_ms)
        s['points'].append(points)
        if self.log_every > 0 and s['frames'] % self.log_every == 0:
            self._log_stats(final=False)

    def _log_stats(self, final: bool) -> None:
        """지연 요약. lag = 프레임 stamp → 발행(노드 시계), infer = 정책 호출(벽시계)."""
        s = self._stats
        if not s['frames']:
            return
        lag, infer = s['lag_ms'], s['infer_ms']
        self.get_logger().info(
            f"{'session' if final else 'running'} stats: frames {s['frames']} "
            f"(unused {s['unused_frames']}), lag ms median {statistics.median(lag):.1f} max {max(lag):.1f}, "
            f"infer ms median {statistics.median(infer):.1f} max {max(infer):.1f}, "
            f"points median {statistics.median(s['points']):.0f}, skipped past points {s['skipped_points']}"
            + self._extra_stats_text())

    def _extra_stats_text(self) -> str:
        """추가 카메라 짝 요약 — 시차가 0 이 아니면 학습(대개 시차 0)과 다른 영상을 먹인 것이다."""
        if not self.extra_topics:
            return ''
        s = self._stats
        lag, waited = s['extra_lag_ms'], s['waited_ms']
        text = f", skipped frames {s['skipped_frames']}"
        if lag:
            nonzero = sum(1 for x in lag if x > 0.5)
            text += f", extra lag ms max {max(lag):.0f} (nonzero {nonzero}/{len(lag)})"
        if waited:
            text += f", waited {len(waited)}x max {max(waited):.0f} ms (timeouts {s['wait_timeouts']})"
        return text


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node: Optional[ActInferenceNode] = None
    try:
        node = ActInferenceNode()
    except Exception as exc:
        print(f'[FATAL] ActInferenceNode init failed: {exc}', file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
