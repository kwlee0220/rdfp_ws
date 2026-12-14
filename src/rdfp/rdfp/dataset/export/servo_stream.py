"""servo 설정값 스트림 → 연산 (teleop 레이블 통일 P1b).

teleop · leader-follower 는 `moveit_servo` 를 거치므로 실행 궤적(R1) · 연산 이벤트(R2)를
남기지 않는다. 대신 설정값 기록 노드가 servo 출력을 `/servo_setpoints`
(`sensor_msgs/JointState`)로 녹화하고, 이 모듈이 export 때 그 스트림을
:class:`~.motion_label.Operation` 으로 바꾼다. 그러면 레이블 함수는 트윈 연산과 같은
:class:`~.motion_label.PlanLabel` 하나로 남는다(검토 초안 §2).

**`header.stamp` 가 곧 목표 timestamp(`target_stamp`)다**(초안 §2.3.2 선택지 C) — 적재가
그 값으로 에피소드를 배정하고, 여기서도 같은 값으로 경유점을 놓는다. 그래서 에피소드 창을
다시 거를 필요가 없다.

연속 구간 하나가 연산 하나다. 인접한 두 설정값의 간격이 **간격 중앙값 × 2**
(:data:`~.command_label.DEFAULT_GAP_FACTOR`)를 넘으면 앞 구간을 닫고 새 연산을 연다.
**구간을 임의 길이로 쪼개지 않는다** — 쪼개면 조각 경계에서 다음 조각의 첫 경유점이 앞당겨진다
(초안 §3, `_sample` 의 ``rel <= waypoints[0].t``).

**목표 timestamp가 같은 설정값은 마지막 것만 남긴다.** Isaac 은 sim 시계가 `/clock`(60 Hz)
단위로만 움직여 목표 timestamp가 16.67 ms 격자에 놓이고, servo 메시지 둘이 한 tick 안에 오면
같은 timestamp가 된다(2026-12-11 실측 — 에피소드마다 0~5건, 값 차이 최대 2.76 mrad). JTC 도 같은
sim 시각에 두 궤적을 받아 뒤의 것으로 바꿨으므로 컨트롤러가 따른 것은 마지막 값이다. 남겨 두면
레이블이 그 직전 구간에서 버려진 값 쪽으로 보간한다. 순서는 적재 순서(`load_joint_series` 의
``id`` 정렬)를 따른다.

**이 모듈은 ROS 를 모른다.** :func:`stream_to_operations` 는 순수 계산이고
:func:`load_servo_operations` 만 커넥션을 받는다.
"""

from __future__ import annotations

from typing import Any, Optional, Sequence

import statistics
from dataclasses import dataclass, field

from .command_label import DEFAULT_GAP_FACTOR
from .motion_label import SOURCE_SERVO, Operation, Waypoint
from .observation import JointSeries, load_joint_series

#: 설정값 기록 노드가 내는 토픽. `config/recording_topics.list` 에 들어간다.
SERVO_SETPOINT_TOPIC = '/servo_setpoints'

NS = 1_000_000_000


@dataclass
class StreamStats:
    """스트림을 연산으로 바꾸며 드러난 것 — `episodes.jsonl` 진단에 남는다."""

    #: 스트림의 설정값 수.
    setpoints: int = 0
    #: 만든 연산(연속 구간) 수. 공백으로 닫힌 구간 수는 이 값 − 1 이다.
    operations: int = 0
    #: 설정값 간격의 중앙값(초) — servo 주기의 추정값이다.
    period_sec: float = 0.0
    #: 공백 판정 임계(초).
    gap_sec: float = 0.0
    #: 목표 timestamp가 뒤 설정값과 같아 버린 설정값 수 (``setpoints`` 에 포함된다).
    superseded: int = 0
    notes: list = field(default_factory=list)


def stream_to_operations(series: JointSeries, *, gap_sec: Optional[float] = None,
                         gap_factor: float = DEFAULT_GAP_FACTOR) -> tuple[list, StreamStats]:
    """설정값 시간열을 연속 구간별 연산으로 바꾼다.

    Args:
        series: `/servo_setpoints` 의 시간열. 관절 순서는 레이블 정본에 맞춰 둔다
            (:func:`~.observation.load_joint_series` 의 ``joint_names``).
        gap_sec: 공백 판정 임계(초). ``None`` 이면 **간격 중앙값 × ``gap_factor``** 다 —
            평균이 아닌 이유는 무입력 구간의 긴 공백 몇 개가 평균을 끌어올리기 때문이다.

    Returns:
        ``(operations, stats)``. 각 연산은 ``t0`` = 구간 첫 timestamp, 경유점 ``t`` =
        timestamp − ``t0``, ``end`` = 구간 마지막 timestamp, 속도 없음(선형 보간)이다.
        스트림이 비면 빈 목록이다.
    """
    stats = StreamStats(setpoints=len(series.stamps_ns))
    if not series.stamps_ns:
        return [], stats
    # 같은 timestamp 의 마지막 값만 남긴다 (모듈 docstring).
    keep = [i for i in range(len(series.stamps_ns))
            if i + 1 == len(series.stamps_ns) or series.stamps_ns[i + 1] != series.stamps_ns[i]]
    stats.superseded = len(series.stamps_ns) - len(keep)
    if stats.superseded:
        stats.notes.append(f'{stats.superseded} setpoint(s) superseded by a later one with the '
                           f'same target stamp')
    stamps = [series.stamps_ns[i] for i in keep]
    positions = [series.positions[i] for i in keep]
    gaps = [(b - a) / NS for a, b in zip(stamps, stamps[1:])]
    stats.period_sec = statistics.median(gaps) if gaps else 0.0
    stats.gap_sec = gap_sec if gap_sec is not None else stats.period_sec * gap_factor

    segments, start = [], 0
    for i, gap in enumerate(gaps, start=1):
        # 간격이 0 이하(같은 stamp)는 공백이 아니다 — 중앙값이 0 이 되는 퇴화한 스트림에서
        # 모든 점이 제각각 연산이 되지 않게 한다.
        if stats.gap_sec > 0 and gap > stats.gap_sec:
            segments.append((start, i))
            start = i
    segments.append((start, len(stamps)))

    operations = []
    for n, (a, b) in enumerate(segments):
        t0_ns = stamps[a]
        operations.append(Operation(
            t0=t0_ns / NS, joint_names=tuple(series.joint_names),
            waypoints=tuple(Waypoint(t=(stamps[i] - t0_ns) / NS,
                                     positions=tuple(positions[i]))
                            for i in range(a, b)),
            end=stamps[b - 1] / NS, operation_id=f'servo-{n}', source=SOURCE_SERVO))
    stats.operations = len(operations)
    return operations, stats


def servo_joint_names(conn: Any, episode_id: int,
                      topic: str = SERVO_SETPOINT_TOPIC) -> tuple:
    """그 에피소드의 첫 설정값의 관절 이름. 행이 없거나 이름이 비면 빈 튜플이다."""
    sql = ('SELECT j.joint_names FROM joint_states j JOIN topics t ON t.id = j.topic_id '
           'WHERE j.episode_id = %s AND t.topic_name = %s '
           'ORDER BY j.stamp_sec, j.stamp_nanosec LIMIT 1')
    with conn.cursor() as cur:
        cur.execute(sql, (episode_id, topic))
        row = cur.fetchone()
    return tuple(row[0]) if row and row[0] else ()


def _has_rows(conn: Any, episode_id: int, topic: str) -> bool:
    sql = ('SELECT 1 FROM joint_states j JOIN topics t ON t.id = j.topic_id '
           'WHERE j.episode_id = %s AND t.topic_name = %s LIMIT 1')
    with conn.cursor() as cur:
        cur.execute(sql, (episode_id, topic))
        return cur.fetchone() is not None


def load_servo_operations(conn: Any, episode_id: int, *, joint_names: Sequence[str],
                          topic: str = SERVO_SETPOINT_TOPIC,
                          gap_sec: Optional[float] = None) -> tuple[list, StreamStats]:
    """한 에피소드의 설정값 스트림을 읽어 연산 목록으로 만든다.

    **스트림이 없는 것은 정상이다** — 트윈 연산만 한 에피소드가 그렇다. 그때는 빈 목록이다.
    행은 있는데 관절 이름이 비었거나 관절이 빠졌으면 예외(`ObservationError`)를 올린다 —
    순서로 때우면 관절이 뒤바뀌어도 데이터에서 안 드러난다.
    """
    if not _has_rows(conn, episode_id, topic):
        return [], StreamStats()
    series = load_joint_series(conn, episode_id, topic, joint_names=joint_names)
    return stream_to_operations(series, gap_sec=gap_sec)


__all__ = ['SERVO_SETPOINT_TOPIC', 'StreamStats', 'load_servo_operations', 'servo_joint_names',
           'stream_to_operations']
