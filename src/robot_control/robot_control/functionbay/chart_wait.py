"""펑션베이 **시작 차트가 끝났는지** 판정한다 — ROS 없이.

`/scene/start` 로 시뮬레이션을 시작하면 씬의 Operation 블록이 가리키는 차트(지금은 우리
`rdfp_ready_<씬>`, 4 s — 그리퍼를 열고 팔을 `ready` 로)가 재생된다. **차트가 끝나기 전에
`/input/*` 로 명령을 보내면 차트가 끊기고** 팔이 중간 상태에 남으므로, 시작 뒤에는 이 판정이
설 때까지 기다린다. `fb_wait_chart.py`(명령줄)와 `functionbay_scene_state_node`
(`/scene/reset`)가 같은 판정을 쓴다.

**끝났다는 판정은 두 조건을 함께 본다.**

1. 팔과 그리퍼 보고가 :data:`STILL_SEC` 동안 :data:`STILL_RAD` 안에서 멈춰 있다 — 차트 안의
   가장 긴 정지 구간(1 s)보다 길게 잡는다. 수신 공백(정지, 체크리스트 A-17)은 멈춤으로 세지
   않는다.
2. 팔이 차트의 **끝 자세**에 와 있다 — 또는 판정을 시작한 뒤 차트 길이만큼 지났다
   (토픽 명령으로 차트가 이미 끊긴 경우 끝 자세에 오지 않으므로).
"""

from __future__ import annotations

from typing import Optional

import collections
import math
import os
import xml.etree.ElementTree as ET

# 멈춤 판정 — 차트 안의 가장 긴 정지(1 s)보다 길게 잡는다.
STILL_SEC = 3.0
STILL_RAD = 0.0005
# 멈춤 창 안에 이만큼은 보고가 와야 한다 (50 Hz 의 절반). 정지(A-17) 공백을 멈춤으로 세지 않으려는 것이다.
MIN_RATE_HZ = 25.0
# 끝 자세 판정 — 처짐(보상 없는 t1 에서 약 0.001 rad)보다 넉넉하게.
END_POSE_RAD = 0.01


def chart_name(database: str, scene: str) -> str:
    """씬이 시작할 때 재생하는 차트 이름 (`Chart_File_Name`) — json 씬은 `<씬>_ms.json` 의
    `JointReference` 블록, 옛 빌드(~`261002`)는 `<씬>__panda_robotiq_ref_1_vm.xml`.

    Raises:
        ValueError: 파일에 `Chart_File_Name` 이 없을 때.
    """
    from robot_control.functionbay import sim_db

    # `MMR-Build_261120` 부터는 씬 json 의 `JointReference` 블록이 갖는다.
    if sim_db.uses_json(database, scene):
        return sim_db.chart_file_name(database, scene)
    vm = os.path.join(database, 'Database', 'VariableModel', f'{scene}__panda_robotiq_ref_1_vm.xml')
    with open(vm, encoding='utf-8-sig', errors='ignore') as handle:
        operation = ET.fromstring(handle.read())
    name = next((e.get('Chart_File_Name') for e in operation.iter() if e.get('Chart_File_Name')), None)
    if not name:
        raise ValueError(f'{vm} has no Chart_File_Name')
    return name


def chart_of(database: str, scene: str) -> tuple:
    """씬의 차트 `(이름, 길이 s, 팔 끝 자세 rad 7개)` 를 차트 파일에서 읽는다.

    Raises:
        OSError · ET.ParseError: 파일을 못 읽을 때.
        ValueError: 팔 관절이 7개가 아닐 때.
    """
    name = chart_name(database, scene)
    path = os.path.join(database, 'Database', 'SignalChart', f'{name}.xml')
    with open(path, encoding='utf-8-sig', errors='ignore') as handle:
        chart = ET.fromstring(handle.read())
    end = max(float(t) for e in chart.iter() if e.get('Time') for t in e.get('Time').split())
    arm = chart.find('Arm')
    if arm is not None:
        joints = sorted(arm.findall('Joint'), key=lambda j: int(j.get('Index')))
    else:
        # `MMR-Build_261125` 형식 — `<Arm>` 없이 `<Joint Name="panda_jointN">` 를 나열한다.
        named = {j.get('Name', '').strip(): j for j in chart.findall('Joint')}
        joints = [named[n] for n in (f'panda_joint{i}' for i in range(1, 8)) if n in named]
        if not named:
            raise ValueError(f'{path} has neither <Arm> nor <Joint Name=...>')
    if len(joints) != 7:
        raise ValueError(f'{path}: {len(joints)} arm joints, expected 7')
    final = [math.radians(float(j.find('Position').get('Value').split()[-1])) for j in joints]
    return name, end, final


def spread(window) -> float:
    """창 안의 축별 (최대 − 최소) 가운데 가장 큰 값."""
    columns = list(zip(*(positions for _, positions in window)))
    return max((max(c) - min(c)) for c in columns) if columns else math.inf


def still(history, now: float) -> tuple:
    """최근 :data:`STILL_SEC` 동안 멈춰 있었는지와 그 창의 변화폭을 돌려준다.

    기록이 창 전체를 덮어야 판정한다 — 건수만 보면 구독 직후 1 s 남짓한 기록으로도 통과해
    차트 안의 짧은 정지 구간을 끝으로 오판한다(2026-10-01 첫 실행에서 1.3 s 만에 통과했다).
    """
    if not history or now - history[0][0] < STILL_SEC:
        return False, math.inf
    window = [(t, p) for t, p in history if now - t <= STILL_SEC]
    if len(window) < STILL_SEC * MIN_RATE_HZ:
        return False, math.inf
    width = spread(window)
    return width <= STILL_RAD, width


class ChartWatcher:
    """보고를 받아 차트가 끝났는지 판정한다. 시간은 호출자가 준다(단조 시계).

    판정을 시작한 시점(`began`) 뒤의 보고만 본다 — 시작 **전**의 멈춤(stop 상태)을 차트의
    끝으로 읽으면 안 된다.
    """

    def __init__(self, chart_sec: float, final: list, began: float) -> None:
        self.chart_sec = float(chart_sec)
        self.final = list(final)
        self.began = float(began)
        self.arm: collections.deque = collections.deque(maxlen=1000)
        self.gripper: collections.deque = collections.deque(maxlen=1000)

    def add_arm(self, t: float, positions) -> None:
        if t >= self.began:
            self.arm.append((t, list(positions)))

    def add_gripper(self, t: float, positions) -> None:
        if t >= self.began:
            self.gripper.append((t, list(positions)))

    def distance_to_end(self) -> float:
        if not self.arm:
            return math.inf
        return max(abs(a - b) for a, b in zip(self.arm[-1][1], self.final))

    def done(self, now: float) -> tuple:
        """`(끝났는가, 이유)`. 이유는 사람이 읽는 한 줄이다(끝나지 않았으면 진행 상황)."""
        arm_still, arm_width = still(self.arm, now)
        grip_still, grip_width = still(self.gripper, now)
        distance = self.distance_to_end()
        elapsed = now - self.began
        at_end = distance <= END_POSE_RAD
        if arm_still and grip_still and (at_end or elapsed >= self.chart_sec):
            if at_end:
                return True, 'stopped at the end pose'
            return True, (f'{self.chart_sec:g} s elapsed and stopped '
                          f'({distance:.4f} rad from the end pose)')
        return False, (f'{distance:.4f} rad to the end pose, arm spread {arm_width:.4f}, '
                       f'gripper spread {grip_width:.4f} rad')

    def last_report_age(self, now: float) -> Optional[float]:
        return now - self.arm[-1][0] if self.arm else None


__all__ = ['ChartWatcher', 'END_POSE_RAD', 'MIN_RATE_HZ', 'STILL_RAD', 'STILL_SEC', 'chart_name',
           'chart_of', 'spread', 'still']
