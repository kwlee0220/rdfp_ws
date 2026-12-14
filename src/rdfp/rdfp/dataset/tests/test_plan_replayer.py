"""``PlanReplayer`` — 관절-계획을 일정 주기로 평가해 팔 명령으로 넘긴다.

DB 는 모듈의 세 로더를 stub 하고, 시계는 가짜 노드로 둔다. 레이블 함수 자체(`PlanLabel`)는
export 시험이 따로 본다 — 여기서는 **재생 구간 · 주기 · 시간 변환 · 거부 조건**을 본다.
"""

from __future__ import annotations

from typing import Any

import time

import pytest

pytest.importorskip('builtin_interfaces', reason='requires ROS 2 runtime')

from builtin_interfaces.msg import Time  # noqa: E402

from rdfp.dataset.db import plan_replayer as m  # noqa: E402
from rdfp.dataset.export.motion_label import LabelStats, Operation, Waypoint  # noqa: E402
from rdfp.dataset.export.observation import JointSeries  # noqa: E402
from rdfp.dataset.export.servo_stream import StreamStats, stream_to_operations  # noqa: E402


NS = 1_000_000_000
J = ('a', 'b')


class _Clock:
    def __init__(self, now_ns: int) -> None:
        self.now_ns = now_ns

    def now(self) -> Any:
        class _T:
            nanoseconds = self.now_ns
        return _T()


class _Node:
    def __init__(self, now_ns: int = 2**62) -> None:
        self.clock = _Clock(now_ns)

    def get_clock(self) -> _Clock:
        return self.clock


def _patch(monkeypatch, *, joints=J, operations=None, observed=None, assumed=0, servo=None):
    """관측은 t=10..11 s, 연산 하나는 t=10.5 에서 1 s 동안 (0,0)→(1,2)."""
    if observed is None:
        observed = JointSeries(joint_names=joints, stamps_ns=(10 * NS, 11 * NS),
                               positions=((0.0, 0.0), (0.0, 0.0)))
    if operations is None:
        operations = [Operation(t0=10.5, joint_names=joints,
                                waypoints=(Waypoint(0.0, (0.0, 0.0)), Waypoint(1.0, (1.0, 2.0))),
                                end=11.5, operation_id='op1')]
    monkeypatch.setattr(m, 'plan_arm_joints', lambda conn, ep: tuple(joints))
    monkeypatch.setattr(m, 'load_joint_series', lambda conn, ep, topic, joint_names=None: observed)
    stats = LabelStats(assumed_full_duration=assumed)
    monkeypatch.setattr(m, 'load_operations', lambda conn, ep: (list(operations), stats))
    # servo 설정값 스트림 — 주지 않으면 없다(트윈 전용 에피소드).
    servo_result = stream_to_operations(servo) if servo is not None else ([], StreamStats())
    monkeypatch.setattr(m, 'load_servo_operations',
                        lambda conn, ep, joint_names, topic=None: servo_result)


def _t(ns: int) -> Time:
    return Time(sec=int(ns // NS), nanosec=int(ns % NS))


def test_window_runs_from_first_observation_to_the_last_operation_end(monkeypatch):
    """관측이 먼저 끝나도 연산 끝까지 간다 — 10 Hz 면 10.0 … 11.5 의 16 점."""
    _patch(monkeypatch)
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None, rate_hz=10.0)
    assert r.expected_count == 16
    assert r.get_first_stamp() == _t(10 * NS)
    assert r.start_positions() == (0.0, 0.0)


def test_commands_follow_the_plan_in_time(monkeypatch):
    """첫 연산 이전은 시작 관측, 연산 중은 보간, 끝난 뒤는 끝점이다."""
    _patch(monkeypatch)
    sent: list[tuple] = []
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: sent.append((tuple(n), tuple(p))),
                       rate_hz=10.0)
    r.start(_t(0), _t(10 * NS))     # 시계가 이미 한참 지나 있어 기다리지 않는다
    r.join(timeout=2.0)
    assert r.published_count == 16 and len(sent) == 16
    assert all(names == J for names, _ in sent)
    assert sent[0][1] == (0.0, 0.0)                     # τ=10.0 — 연산 전
    assert sent[10][1] == pytest.approx((0.5, 1.0))     # τ=11.0 — 연산 중간
    assert sent[-1][1] == pytest.approx((1.0, 2.0))     # τ=11.5 — 끝점
    r.close()


def test_samples_before_the_anchor_are_skipped(monkeypatch):
    """anchor 보다 이른 시점은 내지 않는다 — 다른 replayer 와 같은 규칙이다."""
    _patch(monkeypatch)
    sent: list = []
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: sent.append(p), rate_hz=10.0)
    r.start(_t(0), _t(int(11.0 * NS)))
    r.join(timeout=2.0)
    assert len(sent) == 6    # 11.0 … 11.5


def test_an_episode_without_trajectories_is_refused(monkeypatch):
    """텔레오퍼레이션만 한 에피소드 — 팔 없이 영상만 도는 재생을 조용히 시작하지 않는다."""
    _patch(monkeypatch)

    def no_plan(conn, ep):
        raise ValueError(f'episode {ep} has no motion_trajectories')

    monkeypatch.setattr(m, 'plan_arm_joints', no_plan)
    with pytest.raises(ValueError, match='motion_trajectories'):
        m.PlanReplayer(_Node(), None, 3, lambda n, p: None)


def test_stats_carry_both_label_counts(monkeypatch):
    """이벤트 없는 궤적(가정)과 실패 연산(궤적 없음)을 둘 다 센다 — export 와 같다."""
    failed = Operation(t0=10.2, joint_names=J, waypoints=(), end=10.2, result='failed')
    ok = Operation(t0=10.5, joint_names=J, waypoints=(Waypoint(0.0, (0.0, 0.0)),), end=10.5)
    _patch(monkeypatch, operations=[failed, ok], assumed=1)
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None)
    assert r.stats.skipped_failed == 1 and r.stats.assumed_full_duration == 1
    assert 'failed' in m.describe_stats(r.stats)


def test_a_failing_sink_surfaces_from_join(monkeypatch):
    _patch(monkeypatch)

    def bad(_n, _p):
        raise ValueError('missing arm joint(s)')

    r = m.PlanReplayer(_Node(), None, 1, bad, rate_hz=10.0)
    r.start(_t(0), _t(10 * NS))
    with pytest.raises(ValueError, match='missing arm joint'):
        r.join(timeout=2.0)
    r.close()


def test_start_is_one_shot_and_rate_must_be_positive(monkeypatch):
    _patch(monkeypatch)
    with pytest.raises(ValueError):
        m.PlanReplayer(_Node(), None, 1, lambda n, p: None, rate_hz=0)
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None, rate_hz=10.0)
    r.start(_t(0), _t(10 * NS))
    r.join(timeout=2.0)
    with pytest.raises(RuntimeError, match='already started'):
        r.start(_t(0), _t(10 * NS))
    r.close()


def test_stop_before_start_time_sends_nothing(monkeypatch):
    """시작 시점 전에 멈추면 한 건도 안 낸다."""
    _patch(monkeypatch)
    sent: list = []
    node = _Node(now_ns=0)    # 시계가 시작 시점 한참 전이다
    r = m.PlanReplayer(node, None, 1, lambda n, p: sent.append(p), rate_hz=10.0)
    r.start(_t(100 * NS), _t(10 * NS))
    r.stop()
    r.join(timeout=2.0)
    assert sent == [] and not r.is_running
    r.close()


def test_a_missing_operation_trajectory_is_refused(monkeypatch):
    """연산이 직전 자세가 아닌 곳에서 시작하면 그 사이 궤적이 빠진 것이다 — 거부한다.

    12-07 펑션베이 에피소드 1 이 실제로 그랬다: 첫 연산(ready → 접근)의 궤적이 없어 계획이
    13.7 s 동안 `ready` 에 머물다 1.49 rad 를 한 번에 뛰었다.
    """
    jumped = Operation(t0=10.5, joint_names=J,
                       waypoints=(Waypoint(0.0, (1.0, 0.0)), Waypoint(1.0, (1.0, 1.0))),
                       end=11.5)
    _patch(monkeypatch, operations=[jumped])
    with pytest.raises(ValueError, match=r'jumps 1\.000 rad at 0\.50 s'):
        m.PlanReplayer(_Node(), None, 1, lambda n, p: None)
    # 끄면 만들 수 있고, 크기는 남는다.
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None, max_jump_rad=None)
    assert r.jumps == [(10.5, pytest.approx(1.0))]


def test_a_continuous_plan_is_accepted(monkeypatch):
    _patch(monkeypatch)
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None)
    assert r.jumps == [(10.5, pytest.approx(0.0))]


# ---------------------------------------------------------------------------
# PlanExecReplayer — 연산마다 실행 궤적을 실행기에 통째로 넘긴다.
# ---------------------------------------------------------------------------

class _Runner:
    """``JointTrajectoryRunner`` 대용 — 받은 궤적을 적고, ``block`` 초 동안(또는 멈출 때까지) 돈다."""

    def __init__(self, block: float = 0.0, mode: str = 'jtc') -> None:
        self.block = block
        self.mode = mode
        self.runs: list[dict] = []
        self.setpoint_runs: list[dict] = []
        self.holds: list[tuple] = []

    def run_setpoints(self, joint_names, times, positions, stop_event, *, lead_sec,
                      start_at=None) -> bool:
        self.setpoint_runs.append({'names': tuple(joint_names), 'times': list(times),
                                   'positions': [tuple(p) for p in positions],
                                   'lead_sec': lead_sec, 'start_at': start_at})
        return True

    def run_points(self, joint_names, times, positions, velocities, stop_event) -> bool:
        call = {'names': tuple(joint_names), 'times': list(times),
                'positions': [tuple(p) for p in positions], 'velocities': velocities,
                'stopped': False}
        self.runs.append(call)
        call['stopped'] = stop_event.wait(self.block) if self.block else False
        return not call['stopped']

    def hold(self, joint_names, positions) -> None:
        self.holds.append((tuple(joint_names), tuple(positions)))


def _op(t0, end, *, start=(0.0, 0.0), goal=(1.0, 2.0), op_id='op', result='succeeded',
        velocities=False):
    vel = (0.0, 0.0) if velocities else ()
    return Operation(t0=t0, joint_names=J, end=end, result=result, operation_id=op_id,
                     waypoints=(Waypoint(0.0, start, vel), Waypoint(1.0, goal, vel)))


def test_plan_exec_hands_each_operation_trajectory_to_the_runner(monkeypatch):
    """경유점 그대로 · 연산 하나에 한 번 — 보간은 실행기(스트리머 · JTC)가 한다."""
    _patch(monkeypatch)
    runner = _Runner()
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    assert r.expected_count == 1
    r.start(_t(0), _t(10 * NS))
    r.join(timeout=2.0)
    assert r.published_count == 1
    assert runner.runs[0]['names'] == J
    assert runner.runs[0]['times'] == [0.0, 1.0]
    assert runner.runs[0]['positions'] == [(0.0, 0.0), (1.0, 2.0)]
    assert runner.runs[0]['velocities'] is None    # 속도가 없는 궤적은 위치만 넘긴다
    assert runner.holds == []                       # 끝까지 갔으면 세우지 않는다
    r.close()


def test_plan_exec_cuts_an_aborted_operation_where_it_stopped(monkeypatch):
    """중단된 연산은 `truncated_at` 에서 자르고 속도 0 인 끝점을 붙인다 — 녹화 때 거기서 섰다."""
    _patch(monkeypatch, operations=[_op(10.5, 11.0, result='aborted', velocities=True)])
    runner = _Runner()
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    r.start(_t(0), _t(10 * NS))
    r.join(timeout=2.0)
    run = runner.runs[0]
    assert run['times'] == [0.0, 0.5]
    assert run['positions'][-1] == pytest.approx((0.5, 1.0))
    assert run['velocities'][-1] == (0.0, 0.0)
    r.close()


def test_plan_exec_stops_an_overlapping_operation_for_the_next(monkeypatch):
    """겹치면 나중 연산이 이긴다 — 앞 실행을 멈추고 다음을 넘긴다."""
    ops = [_op(10.5, 11.5, op_id='op1'),
           _op(10.8, 11.8, start=(0.3, 0.6), goal=(0.0, 0.0), op_id='op2')]
    _patch(monkeypatch, operations=ops)
    runner = _Runner(block=5.0)
    r = m.PlanExecReplayer(_Node(), None, 1, runner, max_jump_rad=None)
    r.start(_t(0), _t(10 * NS))
    for _ in range(100):
        if len(runner.runs) == 2:
            break
        time.sleep(0.01)
    assert len(runner.runs) == 2 and runner.runs[0]['stopped'] is True
    r.stop()
    r.join(timeout=2.0)
    r.close()


def test_plan_exec_holds_the_plan_pose_when_stopped(monkeypatch):
    """멈추면 지금 시점의 계획 자세로 세운다 — JTC 는 받은 궤적을 끝까지 따르기 때문이다."""
    _patch(monkeypatch)
    runner = _Runner(block=5.0)
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    r.start(_t(0), _t(10 * NS))
    for _ in range(100):
        if runner.runs:
            break
        time.sleep(0.01)
    r.stop()
    r.join(timeout=2.0)
    assert runner.runs[0]['stopped'] is True
    assert len(runner.holds) == 1 and runner.holds[0][0] == J
    r.close()


def test_plan_exec_skips_operations_before_the_anchor_and_holds_nothing_unsent(monkeypatch):
    """anchor 보다 먼저 시작한 연산은 넘기지 않는다. 아무것도 안 보냈으면 세우지도 않는다."""
    _patch(monkeypatch)
    runner = _Runner()
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    r.start(_t(0), _t(11 * NS))
    r.join(timeout=2.0)
    assert runner.runs == [] and r.published_count == 0

    node = _Node(now_ns=0)
    r2 = m.PlanExecReplayer(node, None, 1, runner)
    r2.start(_t(100 * NS), _t(10 * NS))
    r2.stop()
    r2.join(timeout=2.0)
    assert runner.runs == [] and runner.holds == []
    r.close()
    r2.close()


def test_plan_exec_refuses_a_missing_operation_trajectory(monkeypatch):
    _patch(monkeypatch, operations=[_op(10.5, 11.5, start=(1.0, 0.0))])
    with pytest.raises(ValueError, match='jumps'):
        m.PlanExecReplayer(_Node(), None, 1, _Runner())


def test_a_failing_runner_surfaces_from_join(monkeypatch):
    _patch(monkeypatch)

    class _Bad(_Runner):
        def run_points(self, *a, **k):
            raise RuntimeError('streamer closed')

    r = m.PlanExecReplayer(_Node(), None, 1, _Bad())
    r.start(_t(0), _t(10 * NS))
    time.sleep(0.2)
    with pytest.raises(RuntimeError, match='streamer closed'):
        r.join(timeout=2.0)
    r.close()


# ----- servo 설정값 스트림 (teleop 레이블 통일 P6) ---------------------------------

def _servo_series(t0: float, n: int, dt: float = 0.034) -> JointSeries:
    """t0 부터 dt 간격으로 (0.1·i, 0.2·i) 를 내는 설정값 스트림."""
    return JointSeries(joint_names=J, stamps_ns=tuple(int(round((t0 + i * dt) * NS))
                                                      for i in range(n)),
                       positions=tuple((0.1 * i, 0.2 * i) for i in range(n)))


def test_a_servo_only_episode_follows_its_setpoints(monkeypatch):
    """R1 이 없어도 `/servo_setpoints` 가 있으면 재생한다 — export 와 같은 레이블이다."""
    _patch(monkeypatch, operations=[], servo=_servo_series(10.2, 10))
    sent: list = []
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: sent.append(tuple(p)), rate_hz=10.0)
    assert r.source_counts == {'servo': 1}
    assert 'servo' in m.describe_stats(r.stats, r.source_counts)
    assert any('servo stream' in n for n in r.stats.notes)
    r.start(_t(0), _t(10 * NS))
    r.join(timeout=2.0)
    assert sent[0] == (0.0, 0.0)                     # τ=10.0 — 첫 설정값 이전은 시작 관측
    # τ=10.3 — 첫 설정값(10.2)에서 0.1 s 뒤, 설정값 i = 0.1/0.034 사이의 선형 보간
    i = 0.1 / 0.034
    assert sent[3] == pytest.approx((0.1 * i, 0.2 * i), abs=1e-6)
    assert sent[-1] == pytest.approx((0.9, 1.8))     # 마지막 설정값 유지
    r.close()


def test_twin_and_servo_overlapping_is_refused(monkeypatch):
    """export 가 `mixed_command_sources` 로 빼는 에피소드는 재생도 거부한다."""
    _patch(monkeypatch, servo=_servo_series(10.6, 10))     # 트윈 연산 10.5~11.5 도중
    with pytest.raises(ValueError, match='mixed_command_sources'):
        m.PlanReplayer(_Node(), None, 1, lambda n, p: None)


def test_twin_then_servo_taking_turns_is_replayed(monkeypatch):
    _patch(monkeypatch, servo=_servo_series(12.0, 5),
           observed=JointSeries(joint_names=J, stamps_ns=(10 * NS, 13 * NS),
                                positions=((0.0, 0.0), (0.0, 0.0))))
    # 트윈 끝점 (1, 2) 에서 servo 첫 설정값 (0, 0) 으로 1 rad 넘게 튄다 — 점프 검사를 끄고 본다.
    r = m.PlanReplayer(_Node(), None, 1, lambda n, p: None, max_jump_rad=None)
    assert r.source_counts == {'twin': 1, 'servo': 1}
    assert r.at(11.8) == pytest.approx((1.0, 2.0))
    assert r.at(12.0) == pytest.approx((0.0, 0.0))


def test_a_servo_start_that_jumps_is_refused_like_a_missing_trajectory(monkeypatch):
    """servo 구간 시작에서 계획이 튀어도 같은 점프 검사가 막는다."""
    _patch(monkeypatch, servo=_servo_series(12.0, 5))
    with pytest.raises(ValueError, match='jumps'):
        m.PlanReplayer(_Node(), None, 1, lambda n, p: None)


def test_plan_exec_sends_functionbay_servo_setpoints_at_their_targets(monkeypatch):
    """펑션베이 — 수집 때 bridge 가 낸 명령이라 앞당김 없이 목표 timestamp에 보낸다."""
    _patch(monkeypatch, operations=[], servo=_servo_series(10.2, 10))
    runner = _Runner(mode='jgpc')
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    r.start(_t(100 * NS), _t(10 * NS))
    r.join(timeout=2.0)
    assert runner.runs == []                           # 스트리머(run_points)로 가지 않는다
    run = runner.setpoint_runs[0]
    assert len(run['times']) == 10 and run['lead_sec'] == 0.0
    assert run['start_at'] == pytest.approx(100.2)
    r.close()


def test_servo_lead_follows_the_runner_mode_unless_given():
    assert m.default_servo_lead_sec('jtc') == pytest.approx(m.SERVO_LEAD_SEC)
    assert m.default_servo_lead_sec('jgpc') == 0.0
    assert m.default_servo_lead_sec(None) == 0.0


def test_plan_exec_sends_servo_setpoints_one_by_one_ahead_of_their_targets(monkeypatch):
    """수집 때 relay 가 넘긴 모양 — 설정값을 다점 궤적 하나로 묶지 않고, 목표보다 lead 만큼 먼저."""
    _patch(monkeypatch, operations=[], servo=_servo_series(10.2, 10))
    runner = _Runner()
    r = m.PlanExecReplayer(_Node(), None, 1, runner)
    assert r.expected_count == 1
    r.start(_t(100 * NS), _t(10 * NS))
    r.join(timeout=2.0)
    assert runner.runs == []                           # run_points 로 가지 않는다
    run = runner.setpoint_runs[0]
    assert run['names'] == J and len(run['times']) == 10
    assert run['times'][0] == 0.0 and run['times'][1] == pytest.approx(0.034)
    assert run['positions'][3] == pytest.approx((0.3, 0.6))
    assert run['lead_sec'] == pytest.approx(m.SERVO_LEAD_SEC)
    # 첫 목표 10.2 s → 재생 시간 100 + 0.2 s, 그보다 lead 만큼 이르게 보낸다
    assert run['start_at'] == pytest.approx(100.2 - m.SERVO_LEAD_SEC)
    r.close()


def test_plan_exec_runs_twin_then_servo_each_its_own_way(monkeypatch):
    """트윈 연산은 실행 궤적 한 건, servo 연산은 설정값 순차 — 한 에피소드 안에서도 갈린다."""
    _patch(monkeypatch, servo=_servo_series(12.0, 5),
           observed=JointSeries(joint_names=J, stamps_ns=(10 * NS, 13 * NS),
                                positions=((0.0, 0.0), (0.0, 0.0))))
    runner = _Runner()
    r = m.PlanExecReplayer(_Node(), None, 1, runner, max_jump_rad=None)
    assert r.expected_count == 2
    r.start(_t(0), _t(10 * NS))
    r.join(timeout=2.0)
    assert len(runner.runs) == 1 and len(runner.setpoint_runs) == 1
    r.close()


class _Cursor:
    def __init__(self, row):
        self.row = row

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def execute(self, sql, params):
        pass

    def fetchone(self):
        return self.row


class _Conn:
    def __init__(self, row):
        self.row = row

    def cursor(self):
        return _Cursor(self.row)


def test_plan_arm_joints_falls_back_to_the_servo_stream(monkeypatch):
    monkeypatch.setattr(m, 'servo_joint_names', lambda conn, ep: ('a', 'b'))
    assert m.plan_arm_joints(_Conn(None), 1) == ('a', 'b')
    assert m.plan_arm_joints(_Conn((['x', 'y'],)), 1) == ('x', 'y')     # R1 이 우선이다
    monkeypatch.setattr(m, 'servo_joint_names', lambda conn, ep: ())
    with pytest.raises(ValueError, match='servo_setpoints'):
        m.plan_arm_joints(_Conn(None), 1)
