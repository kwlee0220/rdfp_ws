"""시험용 **가짜 시뮬레이터 설정 DB** — 실제 빌드와 같은 형식(UTF-8 BOM · CRLF)으로 만든다.

실제 DB(`/mnt/d/...`)는 개발 기계에만 있으므로 시험은 이것으로 돈다. 형식을 실제와 맞추는
이유는 쓰기 함수가 **바이트를 보존하는지**를 보려는 것이다 — LF 파일로 시험하면 CRLF 를
망가뜨리는 버그가 숨는다.
"""

from __future__ import annotations

from typing import Optional

import json
import os

BOM = b'\xef\xbb\xbf'

#: 2026-12-06 의 `MMR-Build_261002` · `t1` 배치 — `(링크, xyz, static)`.
T1_FLOATING = {
    1: ('peg_hole_round_16', '0.5 0 0.003', True),
    2: ('peg_round_16', '0.5 -0.1 0.028001', False),
    3: ('peg_tray_round_16', '0.5 -0.1 0.003', True)}


def _write(path: str, lines: list) -> None:
    with open(path, 'wb') as handle:
        handle.write(BOM + '\r\n'.join(lines).encode('utf-8'))


def floating_xml(index: int, link: str, xyz: str, static: bool) -> list:
    return ['<?xml version="1.0" encoding="utf-8"?>',
            f'<Joint name="floating_{index}" type="Open_Loop">',
            f'  <General static="{"true" if static else "false"}" />',
            f'  <child link="{link}" />',
            f'  <origin xyz="{xyz}" rpy="0 0 0" />',
            '</Joint>']


def make_database(root: str, scene: str = 't1', floating: Optional[dict] = None,
                  base_xyz: str = '0 0 0', active: Optional[str] = None) -> str:
    """`root` 아래에 `Database/VariableModel` · `SolverConfig` 를 만들고 `root` 를 돌려준다."""
    folder = os.path.join(root, 'Database', 'VariableModel')
    os.makedirs(folder, exist_ok=True)
    for index, (link, xyz, static) in (floating or T1_FLOATING).items():
        _write(os.path.join(folder, f'{scene}__floating_{index}_vm.xml'),
               floating_xml(index, link, xyz, static))
    _write(os.path.join(folder, f'{scene}__Fixed_1_vm.xml'),
           ['<?xml version="1.0" encoding="utf-8"?>',
            '<Joint name="Fixed_1" type="Open_Loop">',
            '  <axis xyz="0 0 1" />',
            '  <child link="panda_link0" />',
            f'  <origin xyz="{base_xyz}" rpy="0 0 0" />',
            '  <parent link="ground" />',
            '</Joint>'])
    config = os.path.join(root, 'Database', 'SolverConfig')
    os.makedirs(config, exist_ok=True)
    with open(os.path.join(config, 'SolverConfig.json'), 'w', encoding='utf-8') as handle:
        json.dump({'NumRobotSystems': 1,
                   'RobotSystems': [{'ID': 0, 'MsFile': f'{active or scene}_ms.xml'}]}, handle)
    return root
