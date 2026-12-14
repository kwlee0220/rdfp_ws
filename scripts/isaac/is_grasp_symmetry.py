#!/usr/bin/env python3
"""파지 · 놓기 때 두 손가락이 대칭으로 움직이는지, 손이 얼마나 비틀리는지 bag 에서 잰다.

배경: Isaac 쌓기 수집(69 에피소드)에서 블록을 무는 동안 손이 **손 x축 둘레로 약 1~2° 돌고
손가락 축(y)으로 0.5 mm 밀리며**, 놓을 때 반대로 +1.6° · −2.2 mm 되돌아갔다 — 방향이 매번 같았고
블록이 손 안에서 어느 쪽으로 어긋났는지와는 무관했다. 쥐는 동안 손을 비트는 짝힘이 걸린다는
뜻인데, 원인 후보가 둘이다.

  1. 두 손가락이 비대칭으로 움직인다 (구동 · 형상 차이 — 한쪽이 먼저 닿거나 덜 닫힌다)
  2. 두 손가락은 대칭인데 접촉점 높이가 달라 힘이 한 직선 위에 있지 않다

`/joint_states` 로는 못 가른다 — ros2_control 이 `panda_finger_joint2` 를 joint1 의 mimic 으로
두어 두 값이 늘 같다. Isaac 이 직접 내는 **`/isaac_joint_states`** 에는 두 손가락이 따로 있다.

녹화 (수집 스택이 떠 있는 상태에서, 다른 터미널로 `robot-twin-collect --repeat 3` 등):

    ros2 bag record -s mcap -o /tmp/grasp_probe /isaac_joint_states /ee_pose /gripper_states

분석 (ROS 를 source 하지 않아도 된다 — mcap 에 박힌 스키마로 읽는다):

    ./scripts/isaac/is_grasp_symmetry.py /tmp/grasp_probe
    ./scripts/isaac/is_grasp_symmetry.py /tmp/grasp_probe --window 1.5 --csv /tmp/grasp_probe.csv

사건은 `/gripper_states` 의 `goal` 이 `grasp` 또는 `open` 으로 바뀐 순간이다. 사건마다 그 순간부터
`--window` 초 또는 **팔이 움직이기 시작하기 직전**(손 위치가 세계 z 로 `--lift-mm` 넘게 바뀐 때)
중 이른 쪽까지를 본다 — 들어 올리기가 섞이면 비틀림 측정이 오염된다.

판정 기준(사건 종류별 중앙값):

  * 손가락 위치 차 |f1 − f2| > 0.5 mm, 또는 접촉 시점 차의 부호가 한쪽으로 몰림 → 후보 1
  * 손가락 effort 비가 1 에서 20 % 넘게 벗어남 → 후보 1 (힘이 다르다)
  * 손가락은 대칭인데 roll 이 일관됨 → 후보 2 (충돌 형상 · 접촉점 높이를 본다)

후보 2 의 접촉점 높이 · 짝힘은 Isaac 안에서 ``scripts/isaac/sim_side/probe_finger_contacts.py`` 가 직접 잰다.
"""

from __future__ import annotations

from typing import Optional

import argparse
import csv
import math
import statistics
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

import numpy as np
from mcap_ros2.reader import read_ros2_messages

JOINT_TOPIC = '/isaac_joint_states'
EE_TOPIC = '/ee_pose'
GRIPPER_TOPIC = '/gripper_states'
FINGERS = ('panda_finger_joint1', 'panda_finger_joint2')
ARM = tuple(f'panda_joint{i}' for i in range(1, 8))
# 손가락이 '닫히는 중'으로 볼 속도(m/s)와 '멈췄다'로 볼 속도. 열린 폭 0.04 m 를 약 0.1 s 에
# 닫으므로 닫히는 중에는 0.1 m/s 대다.
MOVING_SPEED = 0.01
STOPPED_SPEED = 0.002

# 이 값 아래의 effort 는 비율을 내지 않는다 — 열린 손가락의 0 · −0.0 이 비율 −1 같은 헛값이 된다.
MIN_EFFORT = 1.0


def _effort_ratio(effort) -> float:
    """두 손가락 effort 의 비를 돌려준다. 어느 쪽이든 MIN_EFFORT 미만이면 NaN 이다."""
    if any(math.isnan(e) or abs(e) < MIN_EFFORT for e in effort):
        return math.nan
    return effort[0] / effort[1]


def _stamp(msg, log_time_ns: int, clock: str) -> float:
    if clock == 'stamp':
        stamp = msg.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9
    return log_time_ns * 1e-9


def _bag_files(path: Path) -> list[Path]:
    if path.is_file():
        return [path]
    files = sorted(path.glob('*.mcap'))
    if not files:
        raise SystemExit(f'{path} 에 .mcap 파일이 없다')
    return files


def load(path: Path, clock: str) -> dict:
    """세 토픽을 읽어 시간순 배열로 만든다."""
    joints: list[tuple[float, dict, dict]] = []
    ee: list[tuple[float, np.ndarray, np.ndarray]] = []
    gripper: list[tuple[float, str]] = []
    for file in _bag_files(path):
        for rec in read_ros2_messages(str(file), topics=[JOINT_TOPIC, EE_TOPIC, GRIPPER_TOPIC]):
            msg, topic = rec.ros_msg, rec.channel.topic
            t = _stamp(msg, rec.log_time_ns, clock)
            if topic == JOINT_TOPIC:
                pos = dict(zip(msg.name, msg.position))
                eff = dict(zip(msg.name, msg.effort)) if len(msg.effort) == len(msg.name) else {}
                joints.append((t, pos, eff))
            elif topic == EE_TOPIC:
                p, q = msg.pose.position, msg.pose.orientation
                ee.append((t, np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])))
            else:
                gripper.append((t, msg.goal))
    for series in (joints, ee, gripper):
        series.sort(key=lambda item: item[0])
    missing = [name for name, series in ((JOINT_TOPIC, joints), (EE_TOPIC, ee), (GRIPPER_TOPIC, gripper))
               if not series]
    if missing:
        raise SystemExit(f'bag 에 없는 토픽: {", ".join(missing)} — 녹화 명령의 토픽 목록을 확인한다')
    names = set(joints[0][1])
    absent = [f for f in FINGERS + ARM if f not in names]
    if absent:
        raise SystemExit(f'{JOINT_TOPIC} 에 없는 관절: {absent} (있는 관절: {sorted(names)})')
    return {'joints': joints, 'ee': ee, 'gripper': gripper}


def events(gripper: list[tuple[float, str]]) -> list[tuple[float, str]]:
    """goal 이 grasp / open 으로 바뀐 순간. 첫 메시지는 바뀐 것으로 보지 않는다."""
    found = []
    for (_, before), (t, goal) in zip(gripper, gripper[1:]):
        if goal != before and goal in ('grasp', 'open'):
            found.append((t, goal))
    return found


def _rot(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _rotvec(m: np.ndarray) -> np.ndarray:
    angle = math.acos(max(-1.0, min(1.0, (np.trace(m) - 1) / 2)))
    if angle < 1e-9:
        return np.zeros(3)
    return angle / (2 * math.sin(angle)) * np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])


def _at(series: list, t: float):
    """t 이하의 마지막 표본. 없으면 첫 표본."""
    i = bisect_right([s[0] for s in series], t) - 1
    return series[max(i, 0)]


def _contact_time(times: list[float], values: list[float], t0: float) -> Optional[float]:
    """닫히던 손가락이 멈춘 첫 시점(t0 기준 초). 닫히는 움직임이 없었으면 None."""
    moving = False
    for (ta, va), (tb, vb) in zip(zip(times, values), zip(times[1:], values[1:])):
        if tb <= t0 or tb - ta <= 0:
            continue
        speed = (vb - va) / (tb - ta)
        if speed < -MOVING_SPEED:
            moving = True
        elif moving and abs(speed) < STOPPED_SPEED:
            return ta - t0
    return None


def measure(data: dict, t0: float, kind: str, *, window: float, lift_mm: float) -> Optional[dict]:
    joints, ee = data['joints'], data['ee']
    _, p0, q0 = _at(ee, t0 - 0.005)
    # 팔이 움직이기 시작하면(세계 z 변화) 거기서 자른다.
    t_end = t0 + window
    for t, p, _ in ee[bisect_left([s[0] for s in ee], t0):]:
        if t > t_end:
            break
        if abs(p[2] - p0[2]) * 1000 > lift_mm:
            t_end = t - 0.01
            break
    if t_end <= t0 + 0.02:
        return None
    _, p1, q1 = _at(ee, t_end)
    r0 = _rot(q0)
    roll = np.degrees(_rotvec(r0.T @ _rot(q1)))
    move = r0.T @ ((p1 - p0) * 1000)

    times = [s[0] for s in joints]
    lo, hi = bisect_left(times, t0 - 0.05), bisect_right(times, t_end)
    seg = joints[lo:hi]
    if len(seg) < 3:
        return None
    seg_t = [s[0] for s in seg]
    f_start = [_at(joints, t0)[1][f] for f in FINGERS]
    f_end = [seg[-1][1][f] for f in FINGERS]
    contact = [_contact_time(seg_t, [s[1][f] for s in seg], t0) for f in FINGERS]
    # effort 는 끝 0.1 s 평균 (쥐고 있는 힘).
    tail = [s for s in seg if s[0] >= t_end - 0.1 and s[2]]
    effort = [statistics.fmean(s[2][f] for s in tail) if tail else math.nan for f in FINGERS]
    arm_end = np.array([seg[-1][1][j] for j in ARM])
    arm_start = np.array([_at(joints, t0)[1][j] for j in ARM])
    # 팔 정착: 끝값에서 1 mrad 넘게 벗어난 마지막 시점.
    settle = 0.0
    for t, pos, _ in seg:
        if t >= t0 and np.max(np.abs(np.array([pos[j] for j in ARM]) - arm_end)) > 0.001:
            settle = t - t0
    return {
        'kind': kind, 't0': t0, 'window_s': t_end - t0,
        'f1_start_mm': f_start[0] * 1000, 'f2_start_mm': f_start[1] * 1000,
        'f1_end_mm': f_end[0] * 1000, 'f2_end_mm': f_end[1] * 1000,
        'f_diff_end_mm': (f_end[0] - f_end[1]) * 1000,
        'contact1_s': contact[0], 'contact2_s': contact[1],
        'contact_diff_ms': (None if None in contact else (contact[0] - contact[1]) * 1000),
        'effort1': effort[0], 'effort2': effort[1],
        'effort_ratio': _effort_ratio(effort),
        'd_joint5_mrad': (arm_end[4] - arm_start[4]) * 1000, 'd_joint7_mrad': (arm_end[6] - arm_start[6]) * 1000,
        'arm_max_mrad': float(np.max(np.abs(arm_end - arm_start)) * 1000), 'arm_settle_s': settle,
        'roll_x_deg': roll[0], 'roll_y_deg': roll[1], 'roll_z_deg': roll[2],
        'hand_dx_mm': move[0], 'hand_dy_mm': move[1], 'hand_dz_mm': move[2],
    }


def _fmt(v, spec: str) -> str:
    return '   -  ' if v is None or (isinstance(v, float) and math.isnan(v)) else format(v, spec)


def report(rows: list[dict]) -> None:
    print(f'{"#":>3} {"종류":5} {"창s":>5} {"f1끝":>6} {"f2끝":>6} {"f1-f2":>6} {"접촉차ms":>8} '
          f'{"eff1":>7} {"eff2":>7} {"j5mrad":>7} {"정착s":>5} {"roll_x°":>7} {"dy_mm":>6}')
    for i, r in enumerate(rows, 1):
        print(f'{i:>3} {r["kind"]:5} {r["window_s"]:5.2f} {r["f1_end_mm"]:6.2f} {r["f2_end_mm"]:6.2f} '
              f'{r["f_diff_end_mm"]:+6.2f} {_fmt(r["contact_diff_ms"], "+8.1f")} '
              f'{_fmt(r["effort1"], "7.1f")} {_fmt(r["effort2"], "7.1f")} {r["d_joint5_mrad"]:+7.1f} '
              f'{r["arm_settle_s"]:5.2f} {r["roll_x_deg"]:+7.2f} {r["hand_dy_mm"]:+6.2f}')

    for kind in ('grasp', 'open'):
        sel = [r for r in rows if r['kind'] == kind]
        if not sel:
            continue
        print(f'\n== {kind} {len(sel)} 건 (중앙값, 괄호는 최소~최대) ==')

        def line(key: str, unit: str) -> None:
            vals = [r[key] for r in sel if r[key] is not None and not math.isnan(r[key])]
            if not vals:
                print(f'  {key:15} 값 없음')
                return
            pos = sum(v > 0 for v in vals)
            print(f'  {key:15} {statistics.median(vals):+8.3f} {unit:4} ({min(vals):+.3f} ~ {max(vals):+.3f})'
                  f'  양수 {pos}/{len(vals)}')
        for key, unit in (('f_diff_end_mm', 'mm'), ('contact_diff_ms', 'ms'), ('effort_ratio', ''),
                          ('d_joint5_mrad', 'mrad'), ('d_joint7_mrad', 'mrad'), ('arm_settle_s', 's'),
                          ('roll_x_deg', '°'), ('hand_dy_mm', 'mm')):
            line(key, unit)
        verdict(sel)


def verdict(sel: list[dict]) -> None:
    """후보 1(손가락 비대칭) / 2(접촉점 높이) 중 어느 쪽인지 기준에 따라 적는다."""
    diff = statistics.median(abs(r['f_diff_end_mm']) for r in sel)
    contacts = [r['contact_diff_ms'] for r in sel if r['contact_diff_ms'] is not None]
    ratios = [r['effort_ratio'] for r in sel if not math.isnan(r['effort_ratio'])]
    rolls = [r['roll_x_deg'] for r in sel]
    notes = []
    if diff > 0.5:
        notes.append(f'손가락 끝 위치가 {diff:.2f} mm 다르다 — 후보 1 (한쪽이 덜 닫히거나 블록이 한쪽으로 밀렸다)')
    if len(contacts) >= 3:
        same = max(sum(c > 0 for c in contacts), sum(c < 0 for c in contacts))
        if same >= 0.8 * len(contacts) and statistics.median(abs(c) for c in contacts) >= 5:
            first = 'finger1' if statistics.median(contacts) < 0 else 'finger2'
            notes.append(f'{first} 가 먼저 닿는다 ({same}/{len(contacts)} 건) — 후보 1')
    if ratios and abs(statistics.median(ratios) - 1) > 0.2:
        notes.append(f'effort 비 {statistics.median(ratios):.2f} — 두 손가락 힘이 다르다, 후보 1')
    consistent = max(sum(r > 0 for r in rolls), sum(r < 0 for r in rolls)) >= 0.8 * len(rolls)
    if not notes and consistent and statistics.median(abs(r) for r in rolls) > 0.3:
        notes.append('손가락은 대칭인데 roll 이 한 방향이다 — 후보 2 (충돌 형상 · 접촉점 높이를 본다)')
    if not notes:
        notes.append('뚜렷한 비대칭도, 일관된 roll 도 없다')
    for note in notes:
        print(f'  → {note}')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', type=Path, help='bag 디렉터리 또는 .mcap 파일')
    parser.add_argument('--window', type=float, default=1.0, help='사건 뒤 최대 관찰 시간(s). 기본 1.0')
    parser.add_argument('--lift-mm', type=float, default=3.0,
                        help='이만큼 손이 세계 z 로 움직이면 팔이 움직이기 시작한 것으로 보고 자른다. 기본 3 mm')
    parser.add_argument('--clock', choices=('stamp', 'log'), default='stamp',
                        help='시간축: header.stamp(기본, sim 시계) 또는 녹화 시각')
    parser.add_argument('--csv', type=Path, help='사건별 값을 CSV 로 남긴다')
    args = parser.parse_args()

    data = load(args.bag, args.clock)
    found = events(data['gripper'])
    if not found:
        print(f'{GRIPPER_TOPIC} 에 grasp/open 전환이 없다 — 녹화 중에 그리퍼를 움직였는지 확인한다')
        return 1
    rows = [r for t, kind in found
            if (r := measure(data, t, kind, window=args.window, lift_mm=args.lift_mm)) is not None]
    skipped = len(found) - len(rows)
    same = all(abs(p[FINGERS[0]] - p[FINGERS[1]]) < 1e-9 for _, p, _ in data['joints'])
    print(f'{args.bag}: 관절 표본 {len(data["joints"])} · ee 표본 {len(data["ee"])} · 사건 {len(found)} 건'
          + (f' (관찰 창이 너무 짧아 {skipped} 건 제외)' if skipped else ''))
    if same:
        print(f'⚠ {JOINT_TOPIC} 의 두 손가락 값이 처음부터 끝까지 같다 — mimic 된 값을 녹화했을 수 있다. '
              f'토픽 이름을 확인한다')
    if not rows:
        return 1
    report(rows)
    if args.csv:
        with args.csv.open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print(f'\nCSV: {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
