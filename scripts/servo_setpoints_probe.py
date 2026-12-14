#!/usr/bin/env python3
"""servo 설정값 기록(teleop 레이블 통일 P1a)을 **라이브로** 잰다 — 검증 1단계 (Isaac · 펑션베이).

절차는 ``docs/learning/teleop_P1a_검증_절차.md`` (두 백엔드 공통)다. 이 스크립트는 세 토픽을 한 노드에서 함께
구독해, 같은 시계로 다음을 잰다. 토픽 · 타입은 백엔드 프로파일에서 고른다.

    백엔드             servo 원본 (servo 전용)                    하류 (다른 발행자도 쓴다)
    panda_isaac        /servo_node/joint_trajectory (JointTrajectory)  /panda_arm_controller/joint_trajectory
                                                                       — 기록 노드가 relay 한 JTC 입력
    panda_functionbay  /servo_node/commands (Float64MultiArray)       /input/panda_joint (JointState)
                                                                       — servo_command_bridge 출력

    기록: /servo_setpoints (sensor_msgs/JointState, header.stamp = 목표 timestamp)

    ./scripts/servo_setpoints_probe.py --backend panda_isaac          # 60 초 동안 모으고 요약
    ./scripts/servo_setpoints_probe.py --backend panda_functionbay --seconds 120 --csv /tmp/sp.csv

출력 블록:

    [1] servo 원본   — 건수, 경유점 수 분포, **stamp 0 비율**, time_from_start 값, 주기,
                       **발행 구간**(공백으로 가른 연속 구간 — 키를 놓은 뒤 발행이 멈추는가).
                       펑션베이는 Float64MultiArray 라 stamp · time_from_start 가 없다.
    [2] 하류         — 원본 → 하류 지연(이 노드의 수신 기준), 전달 안 된 원본 수,
                       **servo 가 아닌 하류 입력 수**(재생 GUI · 트윈 · fb_* 스크립트 등).
                       펑션베이는 전달된 메시지의 `velocity` 가 채워졌는지도 본다.
    [3] 기록         — 기록 수, **원본과 짝이 안 맞는 기록 수(혼입 — 0 이어야 한다)**, 기록 안 된
                       기록 대상 원본 수, 목표 timestamp − 원본 수신 timestamp(ROS 시계), 기록 간격

판정 기준:

* 종료 코드 1 — 혼입이 있거나(기록이 servo 원본에 없는 값) 하류가 원본을 빠뜨렸다. P1a 의
  불변식이 깨진 것이다.
* 종료 코드 2 — servo 원본을 한 건도 못 받았다 (키를 안 눌렀거나 스택 · 도메인이 다르다).
* 그 밖의 값(지연 · stamp 0 비율 · 구간)은 판정하지 않는다 — 표를 채우는 도구다.

**`use_sim_time` 은 프로파일을 따른다** (Isaac 켬, 펑션베이 끔). 기록 노드가 그 시계로 찍으므로
[3] 의 차이를 같은 시계로 재려면 이 노드도 같은 시계여야 한다. 지연([2])은 시계와 무관하게
``time.monotonic_ns`` 로 잰다.

**`teleop_keyboard` 는 이 스크립트와 함께 띄운다** — 이 스크립트는 servo 에 아무것도 넣지
않는다. 사람이 키를 누르는 동안의 흐름을 엿듣기만 한다.
"""
from __future__ import annotations

from typing import Optional

import argparse
import csv
import math
import statistics
import sys
import time
from collections import Counter, defaultdict

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

from robot_control.backends import get_backend

# Isaac 의 JTC 입력은 프로파일에 없다 (launch 상수 `JTC_COMMAND_TOPIC` — servo 가 아닌
# 발행자 모두가 이 이름을 쓴다).
JTC_TOPIC = '/panda_arm_controller/joint_trajectory'
SETPOINT_TOPIC = '/servo_setpoints'
BACKENDS = ('panda_isaac', 'panda_functionbay')
NS = 1_000_000_000
# 하류 출력이 원본보다 이만큼 넘게 늦으면 짝이 아니라고 본다.
MATCH_WINDOW_NS = NS
# 이 노드의 두 구독 콜백은 도착 순서대로 불린다는 보장이 없다 — 하류 메시지의 콜백이 원본보다
# 먼저 불리면 지연이 음수로 잰다. 그 여유. 없으면 같은 위치가 되풀이되는 구간(유휴 중 servo 가
# 같은 값을 계속 낼 때)에서 짝이 한 칸씩 밀려 '전달 안 됨'과 '다른 발행자'가 같은 수로 생긴다
# (2026-12-11 Isaac 실측 — 기록 수가 원본 수와 같은데 4 · 4 로 나왔다).
REORDER_NS = 50_000_000


def _key(positions) -> tuple:
    """같은 메시지인지 가르는 열쇠. relay 는 원본을 그대로 넘기므로 값이 비트 단위로 같다."""
    return tuple(float(v) for v in positions)


def _pct(values: list, q: float) -> float:
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def _summary(values: list, unit: str = 'ms', scale: float = 1e-6) -> str:
    if not values:
        return '(없음)'
    v = [x * scale for x in values]
    return (f'n={len(v)} min {min(v):.2f} median {statistics.median(v):.2f} '
            f'p95 {_pct(v, 0.95):.2f} max {max(v):.2f} {unit}')


class Topics:
    """백엔드 프로파일에서 고른 토픽 · 타입."""

    def __init__(self, backend: str) -> None:
        profile = get_backend(backend)
        self.backend = backend
        self.servo = profile.value('servo', 'command_out_topic')
        if not self.servo:
            raise SystemExit(f'{backend}: profile has no servo.command_out_topic')
        self.joint_names = list(profile.arm_command_joint_names or [])
        self.use_sim_time = bool(profile.use_sim_time)
        if backend == 'panda_isaac':
            self.servo_type, self.down, self.down_type = JointTrajectory, JTC_TOPIC, JointTrajectory
            self.down_label = 'relay'
        else:
            if profile.arm_command_format != 'joint_state' or not profile.arm_command_topic:
                raise SystemExit(f'{backend}: arm_command is not a JointState topic')
            self.servo_type, self.down, self.down_type = (Float64MultiArray,
                                                          profile.arm_command_topic, JointState)
            self.down_label = 'bridge'


class Probe(Node):
    def __init__(self, topics: Topics, use_sim_time: bool) -> None:
        super().__init__('servo_setpoints_probe', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
        self.topics = topics
        self.servo: list = []      # (mono, ros, stamp_ns, tfs_ns, npoints, key, recordable)
        self.down: list = []       # (mono, ros, npoints, key, velocity_ok)
        self.setpoints: list = []  # (mono, ros, stamp_ns, names, key)
        self.create_subscription(topics.servo_type, topics.servo, self._on_servo, 200)
        self.create_subscription(topics.down_type, topics.down, self._on_down, 200)
        self.create_subscription(JointState, SETPOINT_TOPIC, self._on_setpoint, 200)

    def _now(self) -> tuple:
        return time.monotonic_ns(), self.get_clock().now().nanoseconds

    def _on_servo(self, msg) -> None:
        mono, ros = self._now()
        if isinstance(msg, Float64MultiArray):
            # 기록 노드 · bridge 와 같은 조건 — 길이가 맞고 전부 유한해야 기록 대상이다.
            key = _key(msg.data)
            ok = len(key) == len(self.topics.joint_names) and all(math.isfinite(v) for v in key)
            self.servo.append((mono, ros, 0, 0, 1, key, ok))
            return
        p = msg.points[0] if msg.points else None
        key = _key(p.positions) if p else ()
        ok = len(msg.points) == 1 and all(math.isfinite(v) for v in key)
        self.servo.append((mono, ros, msg.header.stamp.sec * NS + msg.header.stamp.nanosec,
                           (p.time_from_start.sec * NS + p.time_from_start.nanosec) if p else 0,
                           len(msg.points), key, ok))

    def _on_down(self, msg) -> None:
        mono, ros = self._now()
        if isinstance(msg, JointState):
            self.down.append((mono, ros, 1, _key(msg.position),
                              len(msg.velocity) == len(msg.position)))
            return
        p = msg.points[0] if msg.points else None
        self.down.append((mono, ros, len(msg.points), _key(p.positions) if p else (), True))

    def _on_setpoint(self, msg: JointState) -> None:
        mono, ros = self._now()
        self.setpoints.append((mono, ros, msg.header.stamp.sec * NS + msg.header.stamp.nanosec,
                               tuple(msg.name), _key(msg.position)))


def _segments(times: list, gap_ns: int) -> list:
    """공백(> gap_ns)으로 가른 연속 구간 — (시작, 끝, 건수)."""
    if not times:
        return []
    out, start, prev, n = [], times[0], times[0], 1
    for t in times[1:]:
        if t - prev > gap_ns:
            out.append((start, prev, n))
            start, n = t, 0
        prev, n = t, n + 1
    out.append((start, prev, n))
    return out


def report(p: Probe) -> int:
    t = p.topics
    servo, down, sps = p.servo, p.down, p.setpoints
    t_origin = min([r[0] for r in servo + down + sps] or [0])
    trajectory = t.servo_type is JointTrajectory

    print(f'\n[1] servo 원본 ({t.servo})')
    if not servo:
        print('    한 건도 못 받았다 — teleop 키를 눌렀나, 스택 · ROS_DOMAIN_ID 가 같은가, '
              'servo 가 이 토픽으로 내는가(`ros2 topic info -v`)')
        return 2
    print(f'    건수 {len(servo)}, 경유점 수 분포 {dict(Counter(r[4] for r in servo))}, '
          f'기록 대상 {sum(1 for r in servo if r[6])}')
    if trajectory:
        zero = sum(1 for r in servo if r[2] == 0)
        tfs = Counter(round(r[3] / 1e6, 3) for r in servo)
        print(f'    header.stamp == 0: {zero}/{len(servo)}  '
              '(0 이면 기록 노드가 수신 timestamp를 기준으로 쓴다)')
        print(f'    time_from_start(ms): {dict(tfs.most_common(5))}')
    else:
        print('    Float64MultiArray — stamp · time_from_start 없음 (목표 timestamp = 기록 노드 수신)')
    gaps = [b[0] - a[0] for a, b in zip(servo, servo[1:])]
    print(f'    간격(벽시계): {_summary(gaps)}')
    period = statistics.median(gaps) if gaps else 0
    gap_ns = max(int(period * 5), NS // 2)
    segs = _segments([r[0] for r in servo], gap_ns)
    print(f'    발행 구간 (공백 > {gap_ns / 1e6:.0f} ms 로 가름): {len(segs)}개')
    for s, e, n in segs[:20]:
        print(f'      +{(s - t_origin) / NS:7.2f} s ~ +{(e - t_origin) / NS:7.2f} s  '
              f'({(e - s) / NS:6.2f} s, {n}건)')
    if len(segs) > 20:
        print(f'      … {len(segs) - 20}개 더')

    print(f'\n[2] {t.down_label} ({t.servo} → {t.down})')
    down_by_key = defaultdict(list)
    for i, r in enumerate(down):
        down_by_key[r[3]].append(i)
    used, latencies, lost, dropped = set(), [], 0, 0
    for r in servo:
        if not r[6] and not trajectory:
            # bridge 가 버리는 메시지(길이 불일치 · NaN)는 전달되지 않는 것이 정상이다.
            dropped += 1
            continue
        match = next((i for i in down_by_key.get(r[5], ())
                      if i not in used and -REORDER_NS <= down[i][0] - r[0] <= MATCH_WINDOW_NS
                      and down[i][2] == r[4]), None)
        if match is None:
            lost += 1
            continue
        used.add(match)
        latencies.append(down[match][0] - r[0])
    others = len(down) - len(used)
    print(f'    지연(이 노드 수신 기준): {_summary(latencies)}')
    print(f'    전달 안 된 원본: {lost}  (0 이어야 한다)')
    if not trajectory:
        print(f'    bridge 가 버린 원본(길이 · NaN): {dropped}')
        novel = sum(1 for i in used if not down[i][4])
        print(f'    velocity 가 비어 나간 전달: {novel}  (0 이어야 한다 — 비면 시뮬레이터가 버린다)')
    print(f'    servo 가 아닌 하류 입력: {others}  '
          '(재생 GUI · 트윈 · 스크립트를 함께 돌렸다면 > 0 이 정상)')

    print(f'\n[3] 기록 ({SETPOINT_TOPIC})')
    servo_by_key = defaultdict(list)
    for i, r in enumerate(servo):
        servo_by_key[r[5]].append(i)
    matched, offsets, foreign = set(), [], 0
    for r in sps:
        cand = [i for i in servo_by_key.get(r[4], ()) if i not in matched]
        if not cand:
            foreign += 1
            continue
        i = min(cand, key=lambda j: abs(servo[j][0] - r[0]))
        matched.add(i)
        offsets.append(r[2] - servo[i][1])
    missing = sum(1 for i, r in enumerate(servo) if r[6] and i not in matched)
    names = Counter(r[3] for r in sps)
    print(f'    기록 {len(sps)}건, 관절 이름 {[list(n) for n in names][:1]}')
    print(f'    servo 원본에 없는 기록(혼입): {foreign}  (0 이어야 한다)')
    print(f'    기록 안 된 기록 대상 원본: {missing}  (0 이어야 한다 — 노드 로그의 경고를 본다)')
    expect = '≈ time_from_start' if trajectory else '≈ 0 (기록 노드도 수신 timestamp로 찍는다)'
    print(f'    목표 timestamp − 원본 수신 timestamp(ROS 시계): {_summary(offsets)}  '
          f'({expect} 여야 한다. 수 초 어긋나면 시계가 다르다)')
    stamps = sorted(r[2] for r in sps)
    print(f'    기록 간격(목표 timestamp): '
          f'{_summary([b - a for a, b in zip(stamps, stamps[1:])])}')

    bad = foreign > 0 or lost > 0
    print('\n판정: ' + ('불변식 위반 — 위 [2] · [3] 의 0 이어야 하는 값을 본다' if bad else
                      f'혼입 없음 · {t.down_label} 누락 없음'))
    return 1 if bad else 0


def _write_csv(p: Probe, path: str) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as fp:
        w = csv.writer(fp)
        w.writerow(['kind', 'mono_ns', 'ros_ns', 'stamp_ns', 'time_from_start_ns', 'points',
                    'positions', 'velocity_ok'])
        for r in p.servo:
            w.writerow(['servo', r[0], r[1], r[2], r[3], r[4], ' '.join(map(repr, r[5]))])
        for r in p.down:
            w.writerow(['downstream', r[0], r[1], '', '', r[2], ' '.join(map(repr, r[3])),
                        int(r[4])])
        for r in p.setpoints:
            w.writerow(['setpoint', r[0], r[1], r[2], '', 1, ' '.join(map(repr, r[4]))])
    print(f'원자료: {path}')


class _Recorded:
    """``--from-csv`` 용 — CSV 를 Probe 와 같은 모양으로 되살린다."""

    def __init__(self, topics: Topics, path: str) -> None:
        self.topics = topics
        self.servo, self.down, self.setpoints = [], [], []
        float_input = topics.servo_type is not JointTrajectory
        with open(path, newline='', encoding='utf-8') as fp:
            for row in csv.DictReader(fp):
                key = tuple(float(v) for v in row['positions'].split())
                mono, ros, points = int(row['mono_ns']), int(row['ros_ns']), int(row['points'])
                if row['kind'] == 'servo':
                    finite = all(math.isfinite(v) for v in key)
                    ok = (finite and len(key) == len(topics.joint_names)) if float_input else \
                        (finite and points == 1)
                    self.servo.append((mono, ros, int(row['stamp_ns']),
                                       int(row['time_from_start_ns']), points, key, ok))
                elif row['kind'] in ('downstream', 'jtc'):
                    self.down.append((mono, ros, points, key, row.get('velocity_ok', '1') != '0'))
                elif row['kind'] == 'setpoint':
                    self.setpoints.append((mono, ros, int(row['stamp_ns']), (), key))


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--seconds', type=float, default=60.0, help='모으는 시간(초, 기본 60)')
    ap.add_argument('--backend', required=True, choices=BACKENDS, help='토픽 · 시계를 고를 백엔드')
    ap.add_argument('--sim-time', choices=('profile', 'on', 'off'), default='profile',
                    help='use_sim_time (기본: 프로파일을 따른다)')
    ap.add_argument('--csv', help='받은 메시지를 CSV 로 남긴다')
    ap.add_argument('--from-csv', metavar='PATH',
                    help='구독하지 않고 전에 남긴 CSV 를 다시 분석한다 (판정 규칙을 고친 뒤 재평가)')
    args = ap.parse_args(argv)
    if args.from_csv:
        return report(_Recorded(Topics(args.backend), args.from_csv))

    topics = Topics(args.backend)
    sim_time = topics.use_sim_time if args.sim_time == 'profile' else args.sim_time == 'on'
    rclpy.init()
    probe = Probe(topics, use_sim_time=sim_time)
    print(f'[servo_setpoints_probe] {args.backend}: {topics.servo} → {topics.down}, '
          f'use_sim_time={sim_time}')
    print(f'[servo_setpoints_probe] {args.seconds:.0f} 초 동안 모은다 — teleop 키를 눌렀다 떼기를 '
          '섞는다 (Ctrl-C 로 일찍 끝낼 수 있다)')
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    try:
        code = report(probe)
        if args.csv:
            _write_csv(probe, args.csv)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
