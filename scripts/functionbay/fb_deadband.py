#!/usr/bin/env python3
"""작은 데카르트 지령의 **데드밴드**를 잰다 (남은 작업 #14).

2026-09-09 에 수평 185 mm 이동은 95.7 % 도달인데 8.2 mm 보정은 29 %, 5.8 mm 보정은
10 % 만 움직였다 — 작은 변위에서 무응답이라 보정을 반복해도 5 mm 근처에서 섰다
(`docs/backends/functionbay/grasp_center_frame.md` §5). 그때는 중력 보상이 없었다.
지금(우리 보상 · `publish_rate` 50 Hz)도 그런지 두 가지로 본다.

1. **계단** — 작업 자세에서 x · y · z 각각 ±1 · 2 · 5 · 8 · 20 mm 를 지령하고, 팔이
   멈춘 뒤 실제 변위를 잰다. 매 시행 뒤 작업 자세로 **절대 목표**로 돌아간다.
2. **수렴** — `ready` 에서 수평 약 185 mm 떨어진 목표로 간 뒤, 남은 오차를 재서
   같은 절대 목표로 다시 지령하기를 3번 한다(당시의 보정 절차).

측정은 `panda_link0 → panda_link8` TF 다 — 데카르트 목표의 프레임과 같아야 한다
(`fb_ee.py` docstring). 자세는 `ready` 에서 한 번 읽은 값을 **상수로** 쓴다(현재 자세를
다시 읽어 이어받으면 기울기가 쌓인다 — CLAUDE.md).

    ./fb_deadband.py                  # 계단 + 수렴
    ./fb_deadband.py --json out.json  # 원자료 저장
"""
from __future__ import annotations

from typing import Optional

import copy
import json
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

import fb_ready

from robot_control.moveit.move_group_factory import create_move_group_client

BASE_FRAME = 'panda_link0'
TIP_FRAME = 'panda_link8'
PUBLISH_RATE_HZ = 50.0
WORK = (0.45, 0.20, 0.30)          # 작업 자세의 panda_link8 위치 (grasp_center z 약 0.15)
STEPS_MM = (1.0, 2.0, 5.0, 8.0, 20.0)
CONVERGE_TARGET = (0.45, 0.10, 0.30)   # ready (0.307, 0, 0.590) 에서 수평 약 175 mm
STILL_MM = 0.02                    # 0.5 s 동안 이만큼 안에 있으면 멈춘 것으로 본다
STILL_WINDOW_SEC = 0.5
STILL_TIMEOUT_SEC = 8.0


def _spin(node, seconds: float) -> None:
    end = time.time() + seconds
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def _tip(node, tf_buffer: Buffer, timeout: float = 10.0) -> Pose:
    """`BASE_FRAME → TIP_FRAME` 을 TF 로 읽는다."""
    end = time.time() + timeout
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        try:
            tf = tf_buffer.lookup_transform(BASE_FRAME, TIP_FRAME, Time()).transform
        except Exception:
            continue
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (
            tf.translation.x, tf.translation.y, tf.translation.z)
        pose.orientation = tf.rotation
        return pose
    raise SystemExit(f'no TF {BASE_FRAME} -> {TIP_FRAME}')


def _xyz(p: Pose) -> tuple[float, float, float]:
    return (p.position.x, p.position.y, p.position.z)


def _wait_still(node, tf_buffer: Buffer) -> tuple[tuple[float, float, float], float]:
    """팔이 멈출 때까지 기다려 그 위치와 걸린 시간을 돌려준다 (고정 대기는 쓰지 않는다)."""
    start = time.time()
    hist: list[tuple[float, tuple[float, float, float]]] = []
    while time.time() - start < STILL_TIMEOUT_SEC:
        now = time.time()
        hist.append((now, _xyz(_tip(node, tf_buffer))))
        hist = [h for h in hist if now - h[0] <= STILL_WINDOW_SEC]
        if now - start >= STILL_WINDOW_SEC and len(hist) > 5:
            span = max(max(abs(a[1][k] - b[1][k]) for k in range(3)) for a in hist for b in hist)
            if span * 1000.0 <= STILL_MM:
                return hist[-1][1], now - start
        _spin(node, 0.03)
    return hist[-1][1], STILL_TIMEOUT_SEC


def _goal(xyz, orientation) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = xyz
    p.orientation = copy.deepcopy(orientation)
    return p


def _go(node, client, tf_buffer, xyz, orientation):
    client.follow_trajectory_streamed([_goal(xyz, orientation)], publish_rate=PUBLISH_RATE_HZ)
    return _wait_still(node, tf_buffer)


def main() -> None:
    out_json: Optional[str] = None
    if '--json' in sys.argv:
        i = sys.argv.index('--json')
        out_json = sys.argv[i + 1]
        del sys.argv[i:i + 2]

    rclpy.init()
    node = rclpy.create_node('fb_deadband')
    cur, pub = fb_ready.attach(node)
    fb_ready.goto_ready(node, cur, pub)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    _spin(node, 1.0)
    orientation = _tip(node, tf_buffer).orientation        # 상수로 쓴다
    client = create_move_group_client(node, backend='panda_functionbay')
    client.wait_until_ready(timeout_sec=30.0)
    record: dict = {'work': WORK, 'steps': [], 'converge': []}

    # 1. 계단
    base, t = _go(node, client, tf_buffer, WORK, orientation)
    print(f'작업 자세 도착 {tuple(round(v, 4) for v in base)} ({t:.1f} s)\n')
    print(f'{"축":>2} {"지령(mm)":>9} {"실제(mm)":>9} {"달성률":>7} {"옆(mm)":>7} {"정착(s)":>7}')
    for step in STEPS_MM:
        for axis, name in enumerate('xyz'):
            for sign in (1.0, -1.0):
                before, _ = _wait_still(node, tf_buffer)
                target = list(WORK)
                target[axis] += sign * step / 1000.0
                after, settle = _go(node, client, tf_buffer, tuple(target), orientation)
                moved = [(after[k] - before[k]) * 1000.0 for k in range(3)]
                cmd = sign * step
                side = max(abs(moved[k]) for k in range(3) if k != axis)
                ratio = moved[axis] / cmd * 100.0
                print(f'{name:>2} {cmd:>+9.1f} {moved[axis]:>+9.2f} {ratio:>6.0f}% '
                      f'{side:>7.2f} {settle:>7.1f}')
                record['steps'].append(dict(axis=name, cmd_mm=cmd, moved_mm=moved,
                                            ratio=ratio, settle_s=settle,
                                            target=target, before=before, after=after))
                _go(node, client, tf_buffer, WORK, orientation)      # 절대 목표로 복귀

    print('\n요약 (크기별 달성률 — 6방향 평균 · 최소)')
    for step in STEPS_MM:
        rs = [r['ratio'] for r in record['steps'] if abs(r['cmd_mm']) == step]
        print(f'  {step:>5.1f} mm  평균 {statistics.fmean(rs):6.1f} %  최소 {min(rs):6.1f} %')

    # 2. 수렴 — 당시 절차(큰 이동 → 오차를 재서 같은 목표로 다시)
    print('\n수렴 시험 — ready → 수평 약 175 mm 목표 → 같은 절대 목표로 재지령 3회')
    for trial in range(2):
        fb_ready.goto_ready(node, cur, pub, ramp_sec=3.0, verbose=False)
        start = _xyz(_tip(node, tf_buffer))
        rows = []
        for k in range(4):
            pos, settle = _go(node, client, tf_buffer, CONVERGE_TARGET, orientation)
            err = [(pos[i] - CONVERGE_TARGET[i]) * 1000.0 for i in range(3)]
            norm = sum(e * e for e in err) ** 0.5
            rows.append(dict(pass_=k, err_mm=err, norm_mm=norm, settle_s=settle))
            label = '이동' if k == 0 else f'재지령 {k}'
            print(f'  시행 {trial + 1} {label:<6} 오차 ({err[0]:+.2f}, {err[1]:+.2f}, {err[2]:+.2f}) mm'
                  f' |{norm:.2f}| ({settle:.1f} s)')
        dist = sum((CONVERGE_TARGET[i] - start[i]) ** 2 for i in range(2)) ** 0.5 * 1000.0
        record['converge'].append(dict(start=start, horizontal_mm=dist, passes=rows))
        print(f'    (수평 이동 {dist:.1f} mm)')

    fb_ready.goto_ready(node, cur, pub, ramp_sec=3.0)
    if out_json:
        with open(out_json, 'w') as f:
            json.dump(record, f, indent=1)
        print(f'\n저장: {out_json}')
    client.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
