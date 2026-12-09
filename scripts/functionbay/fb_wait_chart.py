#!/usr/bin/env python3
"""시뮬레이션 시작 직후 자동으로 도는 **SignalChart 가 끝날 때까지** 기다린다.

`/scene/start` 로 시뮬레이션을 시작하면 씬의 Operation 블록이 가리키는 차트
(`Chart_File_Name` — json 씬은 `<씬>_ms.json`, 옛 빌드는 `<씬>__panda_robotiq_ref_1_vm.xml`)가
재생되어 팔·그리퍼가
움직인다 — `MMR-Build_260929` 에서 t1 은 `panda_peginhole_file`(11 s, 끝에 peg 를 문다),
r2 는 `panda_peginhole_g2`(20 s, 11 s 뒤 9 s 동안 그리퍼를 연다).

**차트가 끝나기 전에 `/input/*` 로 명령을 보내면 차트가 끊긴다.** 시뮬레이터는 첫 토픽
명령에서 `토픽 명령 감지 → 토픽 모드 전환 (이후 커맨드 파일 무시)` 로 바꾼다(Player.log
`[PandaCommandTopicApplier]`). 그래서 팔·그리퍼를 움직이는 작업은 이 스크립트가 끝난
뒤에 한다. 로봇 스택은 기동만으로는 `/input/*` 에 아무것도 내지 않으므로 먼저 띄워도 된다.

**끝났다는 판정**(팔 · 그리퍼가 멈춤 + 끝 자세 또는 차트 길이 경과)은
`robot_control.functionbay.chart_wait` 에 있다 — `/scene/reset` 을 처리하는 scene 노드가 같은 판정을 쓴다.

차트 길이와 끝 자세는 차트 파일에서 읽는다. 활성 씬은 `SolverConfig.json` 의 `MsFile` 로
안다 — 시뮬레이션을 시작해야 그 씬으로 바뀌므로 **`/scene/start` 뒤에** 돌린다.

    ./fb_wait_chart.py                              # 기본 경로
    ./fb_wait_chart.py /mnt/d/MMR-Build_261002/MMR_Database
    ./fb_wait_chart.py --timeout 120

인자: [MMR_Database 경로] [--timeout <초>, 기본 120]   (경로: 인자 > 환경변수 `FB_MMR_DATABASE` > 프로파일 `simulator.database_dir`)
종료 코드: 0 = 끝났다 · 1 = 시간 초과 · 2 = 보고가 안 온다 · 3 = 차트를 못 읽었다
"""
from __future__ import annotations

import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from sensor_msgs.msg import JointState

from robot_control.functionbay.chart_wait import (
    END_POSE_RAD, STILL_RAD, STILL_SEC, ChartWatcher, chart_of)

import fb_gains

ARM_TOPIC = '/output/panda_joint'
GRIPPER_TOPIC = '/output/gripper_joint'
FIRST_REPORT_TIMEOUT_SEC = 10.0
DEFAULT_TIMEOUT_SEC = 120.0
PROGRESS_SEC = 2.0


def main() -> int:
    args = list(sys.argv[1:])
    timeout = DEFAULT_TIMEOUT_SEC
    if '--timeout' in args:
        i = args.index('--timeout')
        timeout = float(args[i + 1])
        del args[i:i + 2]
    try:
        database = args[0] if args else fb_gains.default_database()
    except SystemExit as exc:
        print(exc)
        return 3

    scene = fb_gains.active_scene(database)
    if scene is None:
        print(f'활성 씬을 판별하지 못했다 — {database}/Database/SolverConfig/SolverConfig.json 을 본다')
        return 3
    try:
        name, chart_sec, final = chart_of(database, scene)
    except (OSError, ET.ParseError, ValueError, AttributeError) as exc:
        print(f'차트를 못 읽었다 ({exc}) — 경로: {database}')
        return 3
    print(f'씬 {scene} · 차트 {name} · 길이 {chart_sec:g} s · 끝 자세 {[round(q, 4) for q in final]}')
    print(f'판정: 팔·그리퍼가 {STILL_SEC:g} s 동안 {STILL_RAD} rad 안에서 멈춤 + (끝 자세 {END_POSE_RAD} rad 안 '
          f'또는 {chart_sec:g} s 경과)')

    rclpy.init()
    node = rclpy.create_node('fb_wait_chart')
    began = time.monotonic()
    watcher = ChartWatcher(chart_sec, final, began)
    axes: dict[str, int] = {}

    def on_arm(msg: JointState) -> None:
        watcher.add_arm(time.monotonic(), msg.position)

    def on_gripper(msg: JointState) -> None:
        watcher.add_gripper(time.monotonic(), msg.position)
        axes[GRIPPER_TOPIC] = len(msg.position)

    node.create_subscription(JointState, ARM_TOPIC, on_arm, 50)
    node.create_subscription(JointState, GRIPPER_TOPIC, on_gripper, 50)

    last_progress = 0.0
    code = 1
    try:
        while time.monotonic() - began < timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            elapsed = now - began
            if not watcher.arm:
                if elapsed > FIRST_REPORT_TIMEOUT_SEC:
                    print(f'{ARM_TOPIC} 보고가 {FIRST_REPORT_TIMEOUT_SEC:g} s 동안 안 왔다 — '
                          '시뮬레이션을 시작했나(/scene/start), endpoint 가 떠 있나')
                    code = 2
                    break
                continue
            finished, why = watcher.done(now)
            if finished:
                print(f'[{elapsed:5.1f} s] 차트 종료 — {why}. 그리퍼 축 {axes.get(GRIPPER_TOPIC, 0)}')
                code = 0
                break
            if now - last_progress >= PROGRESS_SEC:
                last_progress = now
                print(f'[{elapsed:5.1f} s] {why}')
        else:
            print(f'{timeout:g} s 안에 끝나지 않았다')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
