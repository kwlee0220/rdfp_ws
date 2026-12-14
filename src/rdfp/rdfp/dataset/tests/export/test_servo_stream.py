"""servo 설정값 스트림 → 연산 시험 (teleop 레이블 통일 P1b).

ROS 도 DB 도 쓰지 않는다 — 스트림 분할과 출처 간 겹침은 순수 계산이다.
"""

from __future__ import annotations

import pytest

from rdfp.dataset.export.motion_label import (SOURCE_SERVO, SOURCE_TWIN, Operation, PlanLabel,
                                              Waypoint)
from rdfp.dataset.export.observation import JointSeries
from rdfp.dataset.export.servo_stream import stream_to_operations

NS = 1_000_000_000
ARM = ('j1', 'j2')


def _series(times, values=None) -> JointSeries:
    values = values or [(float(i), float(-i)) for i in range(len(times))]
    return JointSeries(joint_names=ARM, stamps_ns=tuple(int(round(t * NS)) for t in times),
                       positions=tuple(tuple(v) for v in values))


def _twin(t0: float, end: float, op_id: str = 'op') -> Operation:
    return Operation(t0=t0, joint_names=ARM, end=end, operation_id=op_id,
                     waypoints=(Waypoint(t=0.0, positions=(0.0, 0.0)),
                                Waypoint(t=end - t0, positions=(1.0, 1.0))))


# ----- 분할 ---------------------------------------------------------------

def test_a_continuous_stream_is_one_operation() -> None:
    times = [10.0 + i * 0.034 for i in range(30)]
    ops, stats = stream_to_operations(_series(times))
    assert len(ops) == 1 and stats.operations == 1 and stats.setpoints == 30
    op = ops[0]
    assert op.source == SOURCE_SERVO
    assert op.t0 == pytest.approx(10.0)
    assert op.end == pytest.approx(times[-1])
    assert op.waypoints[0].t == 0.0
    assert op.waypoints[-1].t == pytest.approx(times[-1] - 10.0)
    # 속도를 싣지 않는다 — 선형 보간이다(0 으로 채우면 '멈춰 있으라'가 된다).
    assert all(w.velocities == () for w in op.waypoints)
    assert stats.period_sec == pytest.approx(0.034)
    assert stats.gap_sec == pytest.approx(0.068)


def test_a_gap_over_twice_the_median_period_splits_the_stream() -> None:
    first = [1.0 + i * 0.034 for i in range(10)]
    second = [3.0 + i * 0.034 for i in range(10)]
    ops, stats = stream_to_operations(_series(first + second))
    assert [round(o.t0, 6) for o in ops] == [1.0, 3.0]
    assert ops[0].end == pytest.approx(first[-1])
    assert [o.operation_id for o in ops] == ['servo-0', 'servo-1']
    assert stats.operations == 2


def test_a_gap_just_under_the_threshold_does_not_split() -> None:
    times = [0.0, 0.034, 0.068, 0.068 + 0.067, 0.068 + 0.067 + 0.034]
    ops, _ = stream_to_operations(_series(times))
    assert len(ops) == 1


def test_an_explicit_gap_overrides_the_estimate() -> None:
    times = [0.0, 0.034, 0.068, 0.5, 0.534]
    assert len(stream_to_operations(_series(times))[0]) == 2
    assert len(stream_to_operations(_series(times), gap_sec=1.0)[0]) == 1


def test_an_empty_stream_gives_no_operation() -> None:
    ops, stats = stream_to_operations(_series([]))
    assert ops == [] and stats.setpoints == 0 and stats.operations == 0


def test_a_single_setpoint_is_an_operation_that_holds_its_value() -> None:
    ops, _ = stream_to_operations(_series([5.0], [(0.3, 0.4)]))
    label = PlanLabel(ops, joint_names=ARM, initial_positions=(0.0, 0.0))
    assert label.usable_operations == 1
    assert label.at(4.9) == (0.0, 0.0)
    assert label.at(5.0) == (0.3, 0.4)
    assert label.at(9.0) == (0.3, 0.4)


def test_repeated_stamps_do_not_split_every_point() -> None:
    """간격 중앙값이 0 인 퇴화한 스트림에서 점마다 연산이 되면 안 된다."""
    ops, _ = stream_to_operations(_series([1.0, 1.0, 1.0, 1.0]))
    assert len(ops) == 1


def test_equal_target_stamps_keep_the_last_setpoint() -> None:
    """sim 시계 tick 안에 두 설정값이 오면 목표 timestamp가 같다 — 컨트롤러가 따른 뒤의 것만 남긴다."""
    times = [1.0, 1.0 + 1 / 60, 1.0 + 1 / 60, 1.0 + 2 / 60, 1.0 + 3 / 60]
    values = [(0.0, 0.0), (1.0, 1.0), (2.0, 2.0), (3.0, 3.0), (4.0, 4.0)]
    ops, stats = stream_to_operations(_series(times, values))
    assert stats.setpoints == 5 and stats.superseded == 1
    assert any('superseded' in n for n in stats.notes)
    kept = [w.positions for w in ops[0].waypoints]
    assert kept == [(0.0, 0.0), (2.0, 2.0), (3.0, 3.0), (4.0, 4.0)]
    plan = PlanLabel(ops, joint_names=ARM, initial_positions=(0.0, 0.0))
    # 버린 값(1.0) 쪽으로 보간하지 않는다 — 직전 구간은 0 → 2 의 직선이다.
    assert plan.at(1.0 + 1 / 120) == pytest.approx((1.0, 1.0))
    assert plan.at(1.0 + 1 / 60) == pytest.approx((2.0, 2.0))
    # 같은 stamp 만 있는 스트림은 한 점이다.
    ops, stats = stream_to_operations(_series([1.0, 1.0, 1.0]))
    assert len(ops[0].waypoints) == 1 and stats.superseded == 2


# ----- 레이블 값 ------------------------------------------------------------

def test_the_label_reproduces_each_setpoint_at_its_stamp() -> None:
    """**목표 timestamp 에서 그 설정값을 그대로 돌려준다** (초안 §4.1 2단계)."""
    times = [2.0 + i * 0.034 for i in range(8)]
    values = [(0.1 * i, 0.2 * i) for i in range(8)]
    ops, _ = stream_to_operations(_series(times, values))
    label = PlanLabel(ops, joint_names=ARM, initial_positions=(9.0, 9.0))
    for t, v in zip(times, values):
        assert label.at(t) == pytest.approx(v)
    # 사이에서는 선형 보간, 앞은 시작 자세, 끝 뒤는 마지막 설정값 유지다.
    mid = label.at((times[2] + times[3]) / 2)
    assert mid == pytest.approx(((values[2][0] + values[3][0]) / 2,
                                 (values[2][1] + values[3][1]) / 2))
    assert label.at(1.0) == (9.0, 9.0)
    assert label.at(100.0) == pytest.approx(values[-1])


def test_a_gap_holds_the_previous_segment_end() -> None:
    first = [1.0, 1.034, 1.068]
    second = [2.0, 2.034, 2.068]
    values = [(1.0, 1.0), (1.1, 1.1), (1.2, 1.2), (5.0, 5.0), (5.1, 5.1), (5.2, 5.2)]
    ops, _ = stream_to_operations(_series(first + second, values))
    label = PlanLabel(ops, joint_names=ARM, initial_positions=(0.0, 0.0))
    # 공백을 보간하지 않는다 — 앞 구간의 끝값을 쥐고 있다가 다음 구간에서 이어진다.
    assert label.at(1.5) == pytest.approx((1.2, 1.2))
    assert label.at(1.99) == pytest.approx((1.2, 1.2))
    assert label.at(2.0) == pytest.approx((5.0, 5.0))


def test_reordering_keeps_the_source() -> None:
    series = JointSeries(joint_names=('j2', 'j1'), stamps_ns=(NS, 2 * NS),
                         positions=((2.0, 1.0), (4.0, 3.0)))
    ops, _ = stream_to_operations(series)
    label = PlanLabel(ops, joint_names=ARM, initial_positions=(0.0, 0.0))
    assert label.at(1.0) == (1.0, 2.0)
    assert label.usable_by_source() == {SOURCE_SERVO: 1}


# ----- 출처 간 겹침 ---------------------------------------------------------

def test_twin_overlaps_stay_in_overlapping_not_cross_source() -> None:
    """트윈끼리 겹침은 예전처럼 `overlapping` 이다 — 트윈 전용 export 동작이 안 바뀐다."""
    label = PlanLabel([_twin(0.0, 2.0, 'a'), _twin(1.0, 3.0, 'b')], joint_names=ARM,
                      initial_positions=(0.0, 0.0))
    assert label.stats.overlapping == 1
    assert label.stats.cross_source_overlap == 0


def test_twin_inside_a_servo_segment_is_a_cross_source_overlap() -> None:
    servo, _ = stream_to_operations(_series([0.0 + i * 0.034 for i in range(100)]))
    label = PlanLabel(servo + [_twin(1.0, 1.5, 'a'), _twin(2.0, 2.5, 'b')],
                      joint_names=ARM, initial_positions=(0.0, 0.0))
    # 긴 servo 구간 하나가 트윈 연산 **둘 다**와 겹친다 — 이웃만 보면 두 번째를 놓친다.
    assert label.stats.cross_source_overlap == 2
    assert label.stats.overlapping == 0
    assert label.usable_by_source() == {SOURCE_SERVO: 1, SOURCE_TWIN: 2}


def test_servo_starting_during_a_twin_operation_is_a_cross_source_overlap() -> None:
    servo, _ = stream_to_operations(_series([1.0 + i * 0.034 for i in range(5)]))
    label = PlanLabel([_twin(0.0, 2.0)] + servo, joint_names=ARM,
                      initial_positions=(0.0, 0.0))
    assert label.stats.cross_source_overlap == 1


def test_sources_taking_turns_do_not_overlap() -> None:
    servo_a, _ = stream_to_operations(_series([0.0 + i * 0.034 for i in range(5)]))
    servo_b, _ = stream_to_operations(_series([5.0 + i * 0.034 for i in range(5)]))
    label = PlanLabel(servo_a + [_twin(1.0, 4.0)] + servo_b, joint_names=ARM,
                      initial_positions=(0.0, 0.0))
    assert label.stats.cross_source_overlap == 0
    assert label.usable_operations == 3
