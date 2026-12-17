#!/usr/bin/env python3
"""시뮬레이터 **제어 게인**을 읽어 우리 설정과 대조한다 (체크리스트 A-19).

    ./fb_gains.py                                   # 프로파일의 simulator.database_dir
    ./fb_gains.py /mnt/d/MMR-Build_260910/MMR_Database
    FB_MMR_DATABASE=/mnt/d/... ./fb_gains.py

인자: [MMR_Database 경로]   (인자 > 환경변수 `FB_MMR_DATABASE` > 프로파일 `simulator.database_dir`)

**왜 보는가.** 우리는 중력 보상을 `Δq = −τ_g(q)/Kp` 로 거는데, 그 `Kp` 는 **시뮬레이터
씬 설정에서 옮겨 적은 값**이다(json 씬은 `JointDriver` 블록 + `ConstantModel/controls/
joint_parameters_*.json`, 옛 빌드는 `<씬>__Manipulator_1_vm.xml` 의 `<Gain Kp=...>`). 새 빌드가
그 값을 바꾸면 **보상량이 그만큼 틀어지는데 에러가 나지 않는다** — 증상은 "팔이 몇 mm
어긋난 곳에 선다" 뿐이다.

**같은 빌드 안에서도 씬마다 다르다.** 실측(`MMR-Build_260907` — 그 뒤 `t1` 은 20000 이 됐다):

    t1 · r2   Kp 2000   ← 우리가 쓰는 값
    r1        Kp  200   ← **1/10**. 이 씬을 띄우면 보상이 1/10 만 걸린다
    indy7_01  Kp 20000  (다른 로봇)

**중력 보상 주체도 대조한다** — 프로파일 보상 블록과 씬 솔버의 `Gravity_Compensation.Use` 가
**둘 다 켜졌거나(이중 보상) 둘 다 꺼졌으면** 종료 코드 1 이다(`robot_control.functionbay.gravity_owner`).
게인이 맞아도 이중 보상은 통과해 버렸다(2026-12-14, `MMR-Build_261214`). 솔버가 보상하는 씬에서는
우리 `Kp` 를 쓰지 않으므로 게인 대조를 건너뛴다.

**활성 씬은 `Database/SolverConfig/SolverConfig.json` 이 알려 준다** (`MsFile`). 그래서
이 스크립트는 어느 씬이 떠 있는지까지 자동으로 판단한다 — 팔을 움직이지 않는다.

배경: `docs/backends/functionbay/펑션베이_중력_보상.md` §4.3
"""
from __future__ import annotations

from typing import Optional

import os
import re
import sys

BACKEND = 'panda_functionbay'
# 직전에 확인한 값. 새 빌드에서 달라지면 이 표와 비교해 드러낸다 (t1 팔은 MMR-Build_260929 에서
# 2000 → 20000, 나머지는 2026-09-11 실측).
KNOWN = {
    ('t1', 'arm'): 20000.0, ('t1', 'gripper'): 200.0,
    ('r2', 'arm'): 2000.0, ('r2', 'gripper'): 200.0,
    ('r1', 'arm'): 200.0, ('r1', 'gripper'): 200.0}


def gains_of(path: str) -> tuple:
    """`<Gain Kp="..." Kd="..."/>` 에서 값 목록을 뽑는다."""
    with open(path, encoding='utf-8-sig', errors='ignore') as handle:
        text = handle.read()
    match = re.search(r'<Gain\s+Kp="([^"]*)"\s+Kd="([^"]*)"', text)
    if not match:
        return [], []
    return ([float(v) for v in match.group(1).split()],
            [float(v) for v in match.group(2).split()])


def default_database() -> str:
    """**지금 쓰는 빌드**의 `MMR_Database` — `FB_MMR_DATABASE` > 프로파일 `simulator.database_dir`.

    새 빌드를 받으면 프로파일의 그 한 줄을 바꾼다. 예전에는 여기 상수로 적혀 있어 빌드를
    바꿀 때마다 스크립트를 고쳐야 했고, 옛 빌드를 가리킨 채 그 빌드의 `SolverConfig.json` 으로
    씬을 판별해 조용히 틀렸다. `fb_wait_chart` 도 이 함수를 쓴다.
    """
    from robot_control.functionbay import sim_db

    try:
        return sim_db.database_root()
    except FileNotFoundError as exc:
        raise SystemExit(f'MMR_Database 를 정하지 못했다 — {exc}') from exc


def active_scene(database: str) -> Optional[str]:
    """`SolverConfig.json` 의 `MsFile` 에서 활성 씬 이름을 얻는다 (`sim_db.active_scene`)."""
    from robot_control.functionbay import sim_db

    return sim_db.active_scene(database)


def scan(database: str) -> dict:
    """씬별 팔·그리퍼 게인을 모은다."""
    found: dict = {}
    from robot_control.functionbay import sim_db

    # `MMR-Build_261120` 부터는 씬 json 의 `JointDriver` 블록 + 게인 표(`controls/`)에 있다.
    # 활성 씬만 본다 — json 씬은 여럿이지만 팔 관절 이름이 씬마다 달라 일괄 비교가 어렵다.
    scene = sim_db.active_scene(database)
    if scene and sim_db.uses_json(database, scene):
        gains = sim_db.joint_gains(database, scene)
        source = os.path.basename(sim_db.scene_json_path(database, scene))
        for role, pick in (('arm', lambda j: j.startswith('panda_joint')),
                           ('gripper', lambda j: not j.startswith('panda_joint'))):
            rows = [gains[j] for j in gains if pick(j)]
            if rows:
                found[(scene, role)] = ([kp for kp, _ in rows], [kd for _, kd in rows], source)
        return found
    folder = os.path.join(database, 'Database', 'VariableModel')
    if not os.path.isdir(folder):
        raise SystemExit(f'{folder} 가 없다 — MMR_Database 경로를 확인한다')
    for name in sorted(os.listdir(folder)):
        match = re.match(r'(.+?)__(Manipulator|Gripper6?)_\d+_vm\.xml$', name)
        if not match:
            continue
        scene, kind = match.group(1), match.group(2)
        role = 'arm' if kind == 'Manipulator' else 'gripper'
        kp, kd = gains_of(os.path.join(folder, name))
        if not kp:
            continue
        # 한 씬에 Gripper 와 Gripper6 가 함께 있으면 **축이 많은 쪽**이 실제 배선이다.
        previous = found.get((scene, role))
        if previous is None or len(kp) > len(previous[0]):
            found[(scene, role)] = (kp, kd, name)
    return found


def profile_kp() -> Optional[float]:
    """우리 프로파일이 쓰는 `Kp`. 중력 보상이 꺼져 있으면 `None`."""
    from robot_control.backend_profiles import BACKEND_PROFILES

    spec = (BACKEND_PROFILES[BACKEND].get('motion') or {}).get('gravity_compensation')
    return None if not spec else float(spec.get('kp', 2000.0))


def check_owner(database: str, active: Optional[str]) -> bool:
    """중력 보상 주체를 출력하고, 정확히 한 쪽만 보상하면 참이다.

    **이중 보상(둘 다)과 무보상(둘 다 아님)을 잡는다** — 게인 대조만으로는 못 잡는다. 2026-12-14 의
    `MMR-Build_261214` 는 배포본이 솔버 보상을 켜고(`Gravity_Compensation Use=true`) 우리 프로파일도 켜서
    이중이었는데, 게인은 일치해 A-19 를 통과했다.
    """
    from robot_control.functionbay import gravity_owner

    try:
        result = gravity_owner.inspect(BACKEND, database)
    except (OSError, ValueError) as exc:
        print(f'중력 보상 주체: 판정 실패 — {exc}')
        return False
    label = {gravity_owner.OWNER_RDFP: '우리 스택', gravity_owner.OWNER_SIMULATOR: '시뮬레이터 솔버',
             gravity_owner.OWNER_BOTH: '**둘 다 — 이중 보상**', gravity_owner.OWNER_NONE: '**없음 — 무보상**'}
    print(f'중력 보상 주체 ({result.scene}): {label[result.owner]}   '
          f'[씬 Use={"true" if result.simulator else "false"} · '
          f'프로파일 {"블록" if result.ours else "null"}]')
    if active and active != result.scene:
        print(f'  ⚠ 활성 씬 {active} 이 프로파일 sim_scene {result.scene} 과 다르다 — 프로파일 씬으로 판정했다')
    if not result.ok:
        print(f'  ❌ 한 쪽만 켠다 — 씬 {result.scene} 솔버의 Use 를 바꾸거나 프로파일 블록을 바꾼다.')
        print(f'     {result.message}')
        return False
    print('  ✅ 한 쪽만 보상한다')
    return True


def main() -> None:
    database = sys.argv[1] if len(sys.argv) > 1 else default_database()
    print(f'MMR_Database: {database}')
    found = scan(database)
    scene = active_scene(database)
    print(f'활성 씬 (SolverConfig.json): {scene or "판별 실패"}\n')

    print(f'{"씬":<10}{"역할":<9}{"축":>4}{"Kp":>10}{"Kd":>9}   기록값 대조')
    for (name, role), (kp, kd, source) in sorted(found.items()):
        known = KNOWN.get((name, role))
        if known is None:
            note = '(기록 없음)'
        elif abs(kp[0] - known) < 1e-9:
            note = '일치'
        else:
            note = f'**바뀜 — 기록 {known:g}**'
        flag = ' ←활성' if name == scene else ''
        kd_text = f'{kd[0]:>9.0f}' if kd else f'{"-":>9}'
        print(f'{name:<10}{role:<9}{len(kp):>4}{kp[0]:>10.0f}{kd_text}   {note}{flag}')
        if len(set(kp)) > 1:
            print(f'{"":<23}⚠ 축마다 다르다: {kp}')

    print()
    if not check_owner(database, scene):
        raise SystemExit(1)
    ours = profile_kp()
    if ours is None:
        print('우리 설정: 중력 보상 꺼짐 — 시뮬레이터가 보상하므로 우리 Kp 대조는 하지 않는다.')
        return
    if scene is None:
        raise SystemExit('활성 씬을 판별하지 못해 대조할 수 없다 — SolverConfig.json 을 본다')
    entry = found.get((scene, 'arm'))
    if entry is None:
        raise SystemExit(f'{scene} 씬의 Manipulator 게인을 못 찾았다')
    actual = entry[0][0]
    print(f'우리 설정 Kp = {ours:g}   ·   활성 씬({scene}) 실제 Kp = {actual:g}')
    if abs(actual - ours) < 1e-9:
        print('  ✅ 일치 — 중력 보상이 올바른 게인으로 걸린다')
        return
    ratio = actual / ours
    print(f'  ⚠️ **불일치 (실제/설정 = {ratio:.2f})** — 보상이 '
          f'{"과" if ratio < 1 else "미"}보정된다')
    print(f'     config/backends/panda_functionbay.yaml 의 '
          f'motion.gravity_compensation.kp 를 {actual:g} 로 고치고 재빌드한다.')
    raise SystemExit(1)


if __name__ == '__main__':
    main()
