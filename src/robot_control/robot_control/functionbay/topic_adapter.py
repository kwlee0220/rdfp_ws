"""펑션베이 **관절 토픽 합본 ↔ 분리** 변환 — ROS 없이 시험하는 순수 함수.

`MMR-Build_261120` 부터 시뮬레이터의 관절 채널이 하나로 합쳐졌다.

- 보고 — 옛 `/output/panda_joint` + `/output/gripper_joint` (각 `JointState`) →
  `/out_/joint_states` 하나 (`JointState`, 팔 7 + 그리퍼 6)
- 명령 — 옛 `/input/panda_joint` (`JointState`) + `/input/gripper_joint` (`Float64MultiArray`) →
  `/in_/joint_command` 하나 (`JointState`, 이름으로 대응)

우리 스택과 `fb_*` 진단 스크립트는 옛 이름을 쓰므로 `fb_topic_adapter` 가 그 사이에서 나누고
합친다. 명령은 **일부 관절만** 보내도 된다 — 나머지는 현재 자세를 유지한다(2026-12-07 실측:
팔만 보내도 그리퍼가, 그리퍼만 보내도 팔이 그대로였다).

**그리퍼 오른쪽 세 칸은 시뮬레이터가 이름을 잘못 붙인다** (2026-12-07 실측). 솔버는 URDF
순서(`right_inner_knuckle → right_inner_finger → right_outer_knuckle`)로 칸을 쓰는데 시뮬레이터는
`right_outer_knuckle → right_inner_knuckle → right_inner_finger` 로 이름을 단다. 이름대로 닫으면
두 관절이 한계에 막혀 effort 가 ±145(= Kp 200 × 0.725)로 포화하고 손가락 하나가 안 닫힌다.
같은 어긋남이 보고와 명령에 똑같이 걸리므로 `label_map`(시뮬레이터 이름 → 실제 관절) 하나로
양쪽을 바로잡는다.
"""

from __future__ import annotations

from typing import Optional

import math


def parse_label_map(entries) -> dict:
    """`['시뮬레이터이름=실제이름', ...]` 을 사전으로. 일대일이 아니면 거부한다.

    Raises:
        ValueError: 형식이 틀리거나, 값이 겹치거나, 키 집합과 값 집합이 다를 때(순열이 아니면
            어떤 관절은 두 번 쓰이고 어떤 관절은 안 쓰인다).
    """
    mapping: dict = {}
    for entry in entries or []:
        entry = str(entry).strip()
        if not entry:
            continue
        native, sep, actual = entry.partition('=')
        native, actual = native.strip(), actual.strip()
        if not sep or not native or not actual:
            raise ValueError(f"label_map entry {entry!r} is not 'native=actual'")
        if native in mapping:
            raise ValueError(f'label_map lists {native!r} twice')
        mapping[native] = actual
    if set(mapping) != set(mapping.values()):
        raise ValueError(f'label_map must be a permutation of the same joint names, got {mapping}')
    return mapping


def invert(mapping: dict) -> dict:
    """실제 관절 → 시뮬레이터 이름."""
    return {actual: native for native, actual in mapping.items()}


def split_state(names, positions, velocities, efforts, groups: dict, label_map: dict) -> dict:
    """합본 보고 한 건을 그룹별 `(이름, 위치, 속도, 힘)` 으로 나눈다.

    Args:
        groups: 그룹 이름 → 내보낼 관절 이름(실제 이름) 목록. 이 순서로 낸다.
        label_map: 시뮬레이터 이름 → 실제 관절.

    Returns:
        그룹 이름 → `(names, positions, velocities, efforts)`. **그룹의 관절이 하나라도 빠진
        보고면 그 그룹은 결과에 없다** — 일부만 채워 내면 인덱스 계약(그리퍼)이 어긋난다.
        속도 · 힘이 비어 있으면 `NaN` 으로 채우지 않고 빈 목록으로 둔다.
    """
    index: dict = {}
    for i, native in enumerate(names):
        index[label_map.get(native, native)] = i
    has_vel = len(velocities) == len(names)
    has_eff = len(efforts) == len(names)
    out: dict = {}
    for group, joints in groups.items():
        if not all(j in index for j in joints):
            continue
        rows = [index[j] for j in joints]
        out[group] = (list(joints),
                      [float(positions[i]) for i in rows],
                      [float(velocities[i]) for i in rows] if has_vel else [],
                      [float(efforts[i]) for i in rows] if has_eff else [])
    return out


def command_names(actual_names, label_map: dict) -> list:
    """실제 관절 이름을 시뮬레이터가 받는 이름으로 바꾼다."""
    inverse = invert(label_map)
    return [inverse.get(n, n) for n in actual_names]


def array_command(values, joint_names) -> Optional[tuple]:
    """`Float64MultiArray` 명령(인덱스 계약)을 `(이름, 위치)` 로. 길이가 다르거나 비유한값이면 `None`.

    **비유한값을 통과시키지 않는다** — NaN 이 시뮬레이터로 가면 그리퍼만이 아니라 전 관절이
    발산했다(그리퍼 규약 문서).
    """
    values = [float(v) for v in values]
    if len(values) != len(joint_names) or not all(math.isfinite(v) for v in values):
        return None
    return list(joint_names), values


__all__ = ['array_command', 'command_names', 'invert', 'parse_label_map', 'split_state']
