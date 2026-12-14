"""에피소드의 관절-계획으로 팔을 다시 움직인다 — 두 방식.

=====================  =================================================================
:class:`PlanReplayer`      ``plan(τ)`` 를 일정 주기(50 Hz)로 평가해 점 단위로 보낸다. 학습 레이블과
                           **같은 함수**(:class:`~rdfp.dataset.export.motion_label.PlanLabel`)라
                           정책이 배운 행동 그 자체이고, 배치 어댑터 방식에 가깝다.
:class:`PlanExecReplayer`  연산마다 **실행된 부분의 실행 궤적(L2)** 을 수집 때와 같은 실행기
                           (펑션베이 스트리머 · Isaac JTC)에 통째로 넘긴다. 경유점 사이 보간(L3)까지
                           수집 때와 같아진다.
=====================  =================================================================

둘이 함께 따르는 규칙은 레이블과 같다.

* 첫 연산 이전은 **에피소드 시작 관측**(``/joint_states`` 첫 값)이다.
* 중단(`aborted`)된 연산은 ``truncated_at`` 에서 자른다 — 녹화 때 팔이 가지 않은 경로를 가지 않는다.
* `failed` 연산은 궤적이 없어 시간축에 자리가 없다. 겹치면 나중 연산이 이긴다.
* **servo 텔레오퍼레이션 구간은 설정값 스트림(`/servo_setpoints`)이 있을 때만 재현된다** —
  export 와 같은 :func:`~rdfp.dataset.export.servo_stream.load_servo_operations` 로 연산을 만들어
  같은 `PlanLabel` 에 합친다(teleop 레이블 통일 P6). 스트림이 없는 구간은 직전 자세에 머문다.
  실행 궤적도 설정값도 없는 에피소드는 만들 때 거부한다. ``plan-exec`` 는 servo 연산을 **수집 때
  실행기가 받은 모양 그대로** 낸다 — Isaac 은 relay 가 JTC 에 넘긴 단일점(``time_from_start`` =
  servo 주기, 그만큼 먼저 보낸다), 펑션베이는 bridge 가 낸 관절 명령(보간 · 중력 보상 없음, 목표
  timestamp에 보낸다). 그래서 펑션베이 `t1` 도 중력 보상 P2 를 기다리지 않는다 — 수집 때와 **같은
  씬 · 보상 상태**에서 재생해야 같은 자리에 선다(에피소드 metadata 에 씬이 없어 확인은 사람 몫이다).
* **트윈 연산과 servo 가 겹친 에피소드는 거부한다** — export 가 `mixed_command_sources` 로 빼는
  에피소드다. 어느 명령이 반영됐는지 계획이 보장하지 못한다.
* **연산 시작에서 계획이 튀는 에피소드는 거부한다** — 그 사이 연산의 궤적이 빠진 것이다.

인터페이스는 :class:`TopicMessageReplayer` · :class:`Mp4ImageReplayer` 와 같다
(``start(start_time, first_history_time)`` · ``stop`` · ``join`` · ``close`` · ``error``) —
GUI 가 같은 anchor 로 함께 돌린다. 시점 ``τ`` 의 일은 ``start_time + (τ − first_history_time)``
에 일어난다.
"""

from __future__ import annotations

from typing import Any, Callable, Optional, Protocol, Sequence

import logging
import threading

from builtin_interfaces.msg import Time

from rdfp.dataset.export.motion_label import (SOURCE_SERVO, SOURCE_TWIN, LabelStats, Operation,
                                              PlanLabel, executed_waypoints, load_operations)
from rdfp.dataset.export.observation import load_joint_series
from rdfp.dataset.export.servo_stream import (SERVO_SETPOINT_TOPIC, load_servo_operations,
                                              servo_joint_names)


_logger = logging.getLogger(__name__)

NS = 1_000_000_000

#: 관측 토픽 — 첫 연산 이전 자세와 재생 구간을 정한다.
OBSERVATION_TOPIC = '/joint_states'

#: 기본 평가 주기(Hz). 펑션베이 스트리밍(`arm_command.publish_rate`)과 같다 — 10 Hz 경유점을
#: 그대로 내면 계단이 되어 접촉 작업이 실패한다.
DEFAULT_RATE_HZ = 50.0

#: 수집 때 servo 가 낸 단일점의 ``time_from_start``(초) — moveit_servo ``publish_period``.
#: `/servo_setpoints` 는 목표 timestamp만 남기므로 ``plan-exec`` 는 JTC 에서 이만큼 먼저 보낸다
#: (Isaac 실측: 105건 전부 34.0 ms). 펑션베이(JGPC)는 0 이다 — 기록 노드가 bridge 와 같은
#: 메시지를 받은 timestamp가 목표 timestamp라 앞당길 것이 없다(2026-12-12 실측 목표 − 수신 중앙
#: −0.03 ms).
SERVO_LEAD_SEC = 0.034


def default_servo_lead_sec(runner_mode: Optional[str]) -> float:
    """실행기 모드에 맞는 servo 설정값 앞당김(초) — JTC 는 :data:`SERVO_LEAD_SEC`, 그 밖은 0."""
    return SERVO_LEAD_SEC if runner_mode == 'jtc' else 0.0


#: 연산이 시작하는 순간 계획이 이만큼(rad, 관절 하나 기준) 넘게 튀면 거부한다. 연산은 직전
#: 자세에서 시작하므로 정상이면 0 에 가깝다(12-07 펑션베이 19 에피소드 실측 최대 1.1 mrad).
#: 튄다는 것은 **그 사이 연산의 궤적이 빠졌다**는 뜻이고, 그대로 내면 팔이 그 거리를
#: 한 주기에 가라는 명령을 받는다.
DEFAULT_MAX_JUMP_RAD = 0.05

# ROS clock polling 간격(초) — stop 즉응 + clock drift 흡수.
_CLOCK_POLL_SEC = 0.1


def _time_to_ns(t: Any) -> int:
    if hasattr(t, 'nanoseconds'):
        return int(t.nanoseconds)
    return int(t.sec) * NS + int(t.nanosec)


def plan_arm_joints(conn: Any, episode_id: int) -> tuple:
    """레이블의 정본 관절 순서 — 실행 궤적(R1)이 우선이고, 없으면 servo 설정값 스트림이다.

    export 의 ``plan_joint_names`` 와 같은 순서로 찾는다.

    Raises:
        ValueError: 그 에피소드에 실행 궤적도 설정값 스트림도 없을 때.
    """
    with conn.cursor() as cur:
        cur.execute('SELECT joint_names FROM motion_trajectories '
                    'WHERE episode_id = %s ORDER BY stamp_sec, stamp_nanosec LIMIT 1',
                    (episode_id,))
        row = cur.fetchone()
    if row and row[0]:
        return tuple(row[0])
    names = servo_joint_names(conn, episode_id)
    if names:
        return names
    raise ValueError(
        f'episode {episode_id} has neither motion_trajectories nor {SERVO_SETPOINT_TOPIC} '
        f'rows — no MoveIt operation or recorded servo setpoint drove it; replay it with '
        f'measured joints instead')


def plan_jumps(plan: PlanLabel, starts: Sequence[float]) -> list[tuple[float, float]]:
    """각 연산 시작 timestamp에서 계획이 튀는 크기 ``(t0, 최대 관절 차)`` 목록."""
    jumps = []
    for t0 in starts:
        before = plan.at(t0 - 1e-6)
        after = plan.at(t0)
        jumps.append((t0, max((abs(a - b) for a, b in zip(before, after)), default=0.0)))
    return jumps


def describe_stats(stats: LabelStats, sources: Optional[dict] = None) -> str:
    """로그 · 상태 줄용 요약. ``sources`` 를 주면 출처별 연산 수를 붙인다."""
    text = (f'{stats.operations} operation(s), {stats.skipped_failed} failed (no trajectory), '
            f'{stats.overlapping} overlapping, {stats.assumed_full_duration} assumed full '
            f'duration (no event)')
    if sources:
        text += (f'; usable: {sources.get(SOURCE_TWIN, 0)} twin, '
                 f'{sources.get(SOURCE_SERVO, 0)} servo')
    return text


class _PlanReplayerBase:
    """계획을 읽고 검사하고, one-shot 수명주기를 갖는다. 하위 클래스가 ``_run`` 을 채운다."""

    _name = 'plan'

    def __init__(self, node: Any, conn: Any, episode_id: int, *,
                 max_jump_rad: Optional[float] = DEFAULT_MAX_JUMP_RAD,
                 logger: Optional[logging.Logger] = None) -> None:
        """
        Raises:
            ValueError: 실행 궤적도 설정값 스트림도 없거나, 관측 · 궤적 관절이 맞지 않거나,
                트윈 연산과 servo 가 겹치거나, 계획이 ``max_jump_rad`` 넘게 튈 때(궤적이 빠진 연산).
        """
        self._node = node
        self._logger = logger or _logger
        self._episode_id = episode_id

        self._joint_names = plan_arm_joints(conn, episode_id)
        try:
            observed = load_joint_series(conn, episode_id, OBSERVATION_TOPIC,
                                         joint_names=self._joint_names)
        except RuntimeError as exc:   # ObservationError — 관측이 없거나 관절이 빠졌다
            raise ValueError(str(exc)) from exc
        operations, loaded = load_operations(conn, episode_id)
        # servo 설정값 스트림 — export(`writer._build_label`)와 같은 로더 · 같은 합치기다.
        # 다르게 만들면 재생 레이블과 학습 레이블이 조용히 어긋난다.
        try:
            servo_ops, stream = load_servo_operations(conn, episode_id,
                                                      joint_names=self._joint_names)
        except RuntimeError as exc:   # ObservationError — 이름이 없거나 관절이 빠졌다
            raise ValueError(str(exc)) from exc
        operations = list(operations) + list(servo_ops)
        self._plan = PlanLabel(operations, joint_names=self._joint_names,
                               initial_positions=observed.positions[0])
        if self._plan.stats.cross_source_overlap:
            raise ValueError(
                f'episode {episode_id}: {self._plan.stats.cross_source_overlap} operation(s) '
                f'overlap one from another command source (twin vs servo) — export excludes it '
                f'(mixed_command_sources); replay it with measured joints instead')
        #: 출처별로 시간축에 올라간 연산 수 — 예: ``{'twin': 3, 'servo': 1}``.
        self.source_counts = self._plan.usable_by_source()
        # 실행할 연산 — 궤적이 있는 것만, 시작 순서로.
        self._operations: list[Operation] = sorted(
            (o for o in operations if o.waypoints and o.result != 'failed'), key=lambda o: o.t0)

        # 궤적이 빠진 연산 — 계획이 그 자리에서 튄다. **조용히 내보내지 않는다.**
        self.jumps = plan_jumps(self._plan, [o.t0 for o in self._operations])
        if max_jump_rad is not None:
            bad = [(t0, j) for t0, j in self.jumps if j > max_jump_rad]
            if bad:
                t0, j = max(bad, key=lambda b: b[1])
                rel = t0 - observed.stamps_ns[0] / NS
                raise ValueError(
                    f'episode {episode_id}: the plan jumps {j:.3f} rad at {rel:.2f} s into the '
                    f'episode ({len(bad)} jump(s) over {max_jump_rad} rad) — an operation '
                    f'trajectory is missing there; replay it with measured joints instead')

        # 재생 구간 — 관측 처음부터 관측 끝과 마지막 연산 끝 중 늦은 쪽까지.
        self._first_ns = int(observed.stamps_ns[0])
        last_op_end = max((o.end for o in operations), default=0.0)
        self._last_ns = max(int(observed.stamps_ns[-1]), int(round(last_op_end * NS)))

        # 레이블과 같은 경고 카운트 — 한쪽만 보면 조용히 절반을 잃는다(export 와 같다).
        self.stats = LabelStats(
            operations=self._plan.stats.operations,
            skipped_failed=self._plan.stats.skipped_failed,
            assumed_full_duration=loaded.assumed_full_duration,
            overlapping=self._plan.stats.overlapping,
            notes=list(loaded.notes) + list(self._plan.stats.notes) + list(stream.notes))
        if servo_ops:
            self.stats.notes.append(
                f'servo stream: {stream.setpoints} setpoint(s) -> {stream.operations} '
                f'operation(s), gap threshold {stream.gap_sec:.3f} s')

        self._stop_event: Optional[threading.Event] = None
        self._worker: Optional[threading.Thread] = None
        self._published = 0
        self._error: Optional[BaseException] = None
        self._closed = False

    # ---------- properties --------------------------------------------------

    @property
    def joint_names(self) -> tuple:
        return self._joint_names

    @property
    def published_count(self) -> int:
        return self._published

    @property
    def is_running(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    @property
    def error(self) -> Optional[BaseException]:
        return self._error

    def start_positions(self) -> tuple:
        """재생 첫 명령의 자세 — 시작 자세로 옮길 목표다."""
        return self._plan.at(self._first_ns / NS)

    def at(self, tau: float) -> tuple:
        """시점 ``tau`` (초) 의 계획 자세."""
        return self._plan.at(tau)

    def get_first_stamp(self) -> Time:
        t = Time()
        t.sec = int(self._first_ns // NS)
        t.nanosec = int(self._first_ns % NS)
        return t

    # ---------- lifecycle ---------------------------------------------------

    def start(self, start_time: Any, first_history_time: Any) -> None:
        name = type(self).__name__
        if self._closed:
            raise RuntimeError(f'{name} is closed')
        if self._worker is not None:
            raise RuntimeError(f'{name} already started')
        self._stop_event = threading.Event()
        self._worker = threading.Thread(
            target=self._guarded_run,
            args=(_time_to_ns(start_time), _time_to_ns(first_history_time), self._stop_event),
            name=f'{self._name}-replayer', daemon=True)
        self._worker.start()

    def stop(self) -> None:
        if self._stop_event is not None:
            self._stop_event.set()

    def join(self, timeout: Optional[float] = None) -> None:
        """워커를 기다린다. 워커가 남긴 예외를 다시 던진다."""
        if self._worker is not None:
            self._worker.join(timeout)
        if self._error is not None:
            raise self._error

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.stop()
        if self._worker is not None:
            self._worker.join(2.0)

    # ---------- worker ------------------------------------------------------

    def _guarded_run(self, start_ns: int, anchor_ns: int, stop_event: threading.Event) -> None:
        try:
            self._run(start_ns, anchor_ns, stop_event)
        except Exception as exc:   # noqa: BLE001
            self._logger.exception('%s worker crashed', type(self).__name__)
            self._record_error(exc)
            stop_event.set()

    def _run(self, start_ns: int, anchor_ns: int, stop_event: threading.Event) -> None:
        raise NotImplementedError

    def _record_error(self, exc: BaseException) -> None:
        if self._error is None:
            self._error = exc

    def _now_ns(self) -> int:
        return int(self._node.get_clock().now().nanoseconds)

    def _wait_until(self, target_ns: int, stop_event: threading.Event) -> bool:
        """ROS clock 이 ``target_ns`` 에 닿을 때까지 기다린다. 중단되면 True."""
        while True:
            remaining = target_ns - self._now_ns()
            if remaining <= 0:
                return stop_event.is_set()
            if stop_event.wait(min(remaining / NS, _CLOCK_POLL_SEC)):
                return True


class PlanReplayer(_PlanReplayerBase):
    """관절-계획을 ``rate_hz`` 로 평가해 ``sink(names, positions)`` 로 넘긴다 (one-shot)."""

    _name = 'plan'

    def __init__(self, node: Any, conn: Any, episode_id: int,
                 sink: Callable[[Sequence[str], Sequence[float]], None], *,
                 rate_hz: float = DEFAULT_RATE_HZ,
                 max_jump_rad: Optional[float] = DEFAULT_MAX_JUMP_RAD,
                 logger: Optional[logging.Logger] = None) -> None:
        """
        Args:
            node: ROS clock 조회에 쓴다(``get_clock().now()``).
            conn: 열려 있는 PostgreSQL 커넥션. 생성자 동안에만 쓴다.
            episode_id: ``sessions.id``.
            sink: 관절 이름과 값을 받는 함수 — 보통 ``JointCommandSink.send``.
            rate_hz: 평가 주기.
            max_jump_rad: 연산 시작에서 허용할 계획의 불연속(rad). ``None`` 이면 보지 않는다.
            logger: 진단 로거.

        Raises:
            ValueError: ``rate_hz`` 가 양수가 아니거나 :class:`_PlanReplayerBase` 의 거부 조건.
        """
        if not rate_hz or rate_hz <= 0:
            raise ValueError(f'rate_hz must be positive, got {rate_hz}')
        super().__init__(node, conn, episode_id, max_jump_rad=max_jump_rad, logger=logger)
        self._sink = sink
        self._period_ns = int(round(NS / float(rate_hz)))
        self._expected = (self._last_ns - self._first_ns) // self._period_ns + 1

    @property
    def expected_count(self) -> int:
        return int(self._expected)

    def _run(self, start_ns: int, anchor_ns: int, stop_event: threading.Event) -> None:
        for k in range(self._expected):
            tau_ns = self._first_ns + k * self._period_ns
            if tau_ns < anchor_ns:
                continue
            if self._wait_until(start_ns + (tau_ns - anchor_ns), stop_event):
                break
            self._sink(self._joint_names, self._plan.at(tau_ns / NS))
            self._published += 1
        self._logger.info('plan replay finished: %d/%d command(s)', self._published,
                          self._expected)


class TrajectoryRunner(Protocol):
    """:class:`PlanExecReplayer` 가 쓰는 실행기 (``robot_control.moveit.trajectory_runner``)."""

    mode: str

    def run_setpoints(self, joint_names: Sequence[str], times: Sequence[float],
                      positions: Sequence[Sequence[float]], stop_event: threading.Event, *,
                      lead_sec: float, start_at: Optional[float] = None) -> bool: ...

    def run_points(self, joint_names: Sequence[str], times: Sequence[float],
                   positions: Sequence[Sequence[float]],
                   velocities: Optional[Sequence[Sequence[float]]],
                   stop_event: threading.Event) -> bool: ...

    def hold(self, joint_names: Sequence[str], positions: Sequence[float]) -> None: ...


class PlanExecReplayer(_PlanReplayerBase):
    """연산마다 실행된 실행 궤적(L2)을 수집 때의 실행기로 넘긴다 (one-shot).

    연산 i 는 ``start_time + (t0_i − anchor)`` 에 시작한다. 실행은 연산마다 스레드 하나이고,
    **앞 연산이 아직 돌고 있으면 멈추고 다음을 시작한다**(겹치면 나중 연산이 이긴다 — 수집 때
    나중 명령이 앞의 것을 덮은 것과 같다). 중단되면 그 순간의 계획 자세로 세운다
    (``runner.hold`` — JTC 는 받은 궤적을 끝까지 따르기 때문이다).
    """

    _name = 'plan-exec'

    def __init__(self, node: Any, conn: Any, episode_id: int, runner: TrajectoryRunner, *,
                 max_jump_rad: Optional[float] = DEFAULT_MAX_JUMP_RAD,
                 servo_lead_sec: Optional[float] = None,
                 logger: Optional[logging.Logger] = None) -> None:
        """
        Args:
            node: ROS clock 조회에 쓴다.
            conn: 열려 있는 PostgreSQL 커넥션. 생성자 동안에만 쓴다.
            episode_id: ``sessions.id``.
            runner: 궤적 실행기 — ``JointTrajectoryRunner``.
            max_jump_rad: 연산 시작에서 허용할 계획의 불연속(rad).
            servo_lead_sec: servo 설정값을 목표보다 먼저 보낼 시간(초). ``None`` 이면 실행기
                모드로 정한다(:func:`default_servo_lead_sec`).
            logger: 진단 로거.

        Raises:
            ValueError: :class:`_PlanReplayerBase` 의 거부 조건.
        """
        super().__init__(node, conn, episode_id, max_jump_rad=max_jump_rad, logger=logger)
        self._runner = runner
        if servo_lead_sec is None:
            servo_lead_sec = default_servo_lead_sec(getattr(runner, 'mode', None))
        self._servo_lead_ns = int(round(float(servo_lead_sec) * NS))
        # 실행된 부분만 — 중단된 연산은 truncated_at 에서 자른다.
        self._segments = [(op, executed_waypoints(op)) for op in self._operations]

    @property
    def expected_count(self) -> int:
        """실행할 연산 수."""
        return len(self._segments)

    def _send_ns(self, op: Operation) -> int:
        """연산을 실행기에 넘길 녹화 시간축 timestamp(ns) — servo 는 첫 목표보다 lead 만큼 이르다."""
        t0_ns = int(round(op.t0 * NS))
        return t0_ns - self._servo_lead_ns if op.source == SOURCE_SERVO else t0_ns

    def _launch(self, op: Operation, waypoints: tuple, send_at_ns: int) -> tuple:
        """연산 하나를 실행 스레드로 띄운다. ``(thread, stop_event)``.

        ``send_at_ns`` 는 첫 점을 보낼 ROS 시간 — servo 연산은 설정값마다 이것을 기준으로 낸다.
        """
        ev = threading.Event()
        times = [w.t for w in waypoints]
        positions = [w.positions for w in waypoints]
        velocities = [w.velocities for w in waypoints] if all(w.velocities for w in waypoints) \
            else None

        def _go() -> None:
            try:
                if op.source == SOURCE_SERVO:
                    self._runner.run_setpoints(op.joint_names, times, positions, ev,
                                               lead_sec=self._servo_lead_ns / NS,
                                               start_at=send_at_ns / NS)
                else:
                    self._runner.run_points(op.joint_names, times, positions, velocities, ev)
            except Exception as exc:   # noqa: BLE001
                self._logger.exception('operation %s failed to run', op.operation_id)
                self._record_error(exc)
                if self._stop_event is not None:
                    self._stop_event.set()

        thread = threading.Thread(target=_go, name=f'plan-exec-{op.operation_id[:8]}',
                                  daemon=True)
        thread.start()
        return thread, ev

    def _run(self, start_ns: int, anchor_ns: int, stop_event: threading.Event) -> None:
        current: Optional[tuple] = None
        skipped = 0
        try:
            for op, waypoints in self._segments:
                send_ns = self._send_ns(op)
                if send_ns < anchor_ns:
                    skipped += 1
                    continue
                send_at_ns = start_ns + (send_ns - anchor_ns)
                if self._wait_until(send_at_ns, stop_event):
                    break
                if current is not None and current[0].is_alive():
                    current[1].set()          # 겹침 — 나중 연산이 이긴다
                    current[0].join()
                current = self._launch(op, waypoints, send_at_ns)
                self._published += 1
            # 마지막 연산이 끝나기를 기다린다 (멈추면 끊는다).
            while current is not None and current[0].is_alive():
                if stop_event.wait(_CLOCK_POLL_SEC):
                    break
        finally:
            if current is not None and current[0].is_alive():
                current[1].set()
                current[0].join(2.0)
            if stop_event.is_set() and self._published:
                # 지금 시점의 계획 자세에 세운다 — JTC 는 받은 궤적을 끝까지 따른다.
                tau = (anchor_ns + (self._now_ns() - start_ns)) / NS
                self._runner.hold(self._joint_names, self._plan.at(tau))
        self._logger.info('plan-exec replay finished: %d/%d operation(s), %d before the anchor',
                          self._published, len(self._segments), skipped)


__all__ = ['DEFAULT_MAX_JUMP_RAD', 'DEFAULT_RATE_HZ', 'OBSERVATION_TOPIC', 'PlanExecReplayer',
           'PlanReplayer', 'SERVO_LEAD_SEC', 'TrajectoryRunner', 'default_servo_lead_sec',
           'describe_stats', 'plan_arm_joints', 'plan_jumps']
