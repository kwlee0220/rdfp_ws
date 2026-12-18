"""Robotiq 2F-85 의 개구 폭 — 보고된 관절각에서 두 패드 손끝 사이 거리를 푼다.

`GripperState.width` 는 두 손가락 안쪽 면 사이 거리(m)다. 2F-85 는 링키지라 구동각 하나로
폭이 정해지지 않고, **펑션베이는 링키지를 강제하지 않아**(mimic 미강제, 실측) 물체에 막히면
`inner_knuckle` 은 멈추고 `inner_finger` 만 더 돈다 — 패드가 평행을 잃는다. 그래서 구동각이
아니라 **패드를 직접 움직이는 두 사슬**(`inner_knuckle` → `inner_finger`, 좌우)의 보고값으로
정운동학을 푼다. `finger_joint`(바깥 사슬)는 패드 자세를 정하지 않으므로 쓰지 않는다.

**패드 손끝에서 잰다.** 패드가 평행하면 어디서 재도 같고, 기울면 물체를 실제로 쥐는 자리가
손끝이다 — peg 은 손끝 15 mm 만 물리고(그 위 패드는 비어 있어 더 좁혀진다) 실측 파지에서
손끝 간격 16.79 mm 가 peg 지름 16.0 mm 와 맞았고, 패드 뿌리 쪽은 9.75 mm 였다.

값의 근거 (2026-12-17, `MMR-Build_261214` t1 실측 보고값 + 아래 기하):

============== ==================================== ===========
상태            보고(finger, l_ik, l_if, r_ok, r_ik, r_if)   폭
============== ==================================== ===========
열림            전부 0                                78.49 mm
빈손 닫힘       0.725 · 축 부호                          0.63 mm
peg(16 mm) 파지 0.725, 0.6574, −0.7527, −0.725, −0.6574, 0.7527   16.79 mm
============== ==================================== ===========

열림이 2F-85 제원(85 mm)보다 작은 것은 이 모델(벤더 URDF 의 손가락 메시 — 별도 패드 링크가
없다)의 기하 그대로다. 시뮬레이터의 실제 접촉면(`geosurfs`)은 더 단순한 상자라 파지 폭이
약 1 mm 크게 나온다(16.79 vs 16.0). 열림 · 닫힘 · 쥠을 가르고 쥔 물체 크기를 mm 단위로
나타내기에 충분하지만 **접촉 위치를 재는 값은 아니다.**

기하는 `panda_ftsensor_robotiq` URDF 의 조인트 원점 · 축과 `inner_finger_coarse.stl` 의 패드
안쪽 면(손가락 프레임 x = −7.8 mm, z 7~44 mm)에서 왔다. 상수가 그 파일들과 어긋나지 않는지는
`tests/test_robotiq_2f85_width.py` 가 원본을 읽어 대조한다.
"""

from __future__ import annotations

from typing import Mapping, Optional

import math

import numpy as np

# 패드를 움직이는 조인트 — 이름이 하나라도 없으면 폭을 모른다(r2 씬은 inner_finger 를 보고하지 않는다).
LEFT_KNUCKLE = 'left_inner_knuckle_joint'
LEFT_FINGER = 'left_inner_finger_joint'
RIGHT_KNUCKLE = 'right_inner_knuckle_joint'
RIGHT_FINGER = 'right_inner_finger_joint'
REQUIRED_JOINTS = (LEFT_KNUCKLE, LEFT_FINGER, RIGHT_KNUCKLE, RIGHT_FINGER)

# URDF `robotiq_85_base_link` 기준 조인트 원점 [m] · yaw [rad] · 회전축.
_LEFT_KNUCKLE_XYZ = (0.0127000000001501, 0.0, 0.0693074999999639)
_LEFT_FINGER_XYZ = (0.034585310861294, 0.0, 0.0454970193817975)
_RIGHT_KNUCKLE_XYZ = (-0.0126999999998499, 0.0, 0.0693075000000361)
_RIGHT_KNUCKLE_YAW = math.pi
_RIGHT_FINGER_XYZ = (0.0341060475457406, 0.0, 0.0458573878541688)
_LEFT_AXIS = (0.0, -1.0, 0.0)
_RIGHT_AXIS = (0.0, 1.0, 0.0)

# `inner_finger` 프레임에서 패드 안쪽 면의 손끝 점 [m] — 좌우 같은 메시다.
PAD_TIP = (-0.0078, 0.0, 0.044)


def _transform(rotation: np.ndarray, translation) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


def _axis_rotation(axis, angle: float) -> np.ndarray:
    """로드리게스 회전 — 축은 단위 벡터다."""
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def _yaw(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _pad_tip(knuckle_xyz, knuckle_yaw: float, finger_xyz, axis, q_knuckle: float, q_finger: float) -> np.ndarray:
    """그리퍼 베이스 기준 패드 손끝 점."""
    t = (_transform(_yaw(knuckle_yaw), knuckle_xyz)
         @ _transform(_axis_rotation(axis, q_knuckle), (0.0, 0.0, 0.0))
         @ _transform(np.eye(3), finger_xyz)
         @ _transform(_axis_rotation(axis, q_finger), (0.0, 0.0, 0.0)))
    return (t @ np.array([*PAD_TIP, 1.0]))[:3]


def pad_gap(positions: Mapping[str, float]) -> float:
    """관절 이름 → 각도 [rad] 에서 개구 폭 [m]. 필요한 관절이 없거나 비유한값이면 `NaN`.

    폭은 그리퍼 베이스 x 축(닫히는 방향)으로 잰 좌우 패드 손끝 사이 거리다. 손끝이 서로를
    지나치면(관절 상한 너머) 음수가 될 수 있다 — 자르지 않고 그대로 낸다.
    """
    try:
        q = [float(positions[name]) for name in REQUIRED_JOINTS]
    except (KeyError, TypeError, ValueError):
        return math.nan
    if not all(math.isfinite(v) for v in q):
        return math.nan
    left = _pad_tip(_LEFT_KNUCKLE_XYZ, 0.0, _LEFT_FINGER_XYZ, _LEFT_AXIS, q[0], q[1])
    right = _pad_tip(_RIGHT_KNUCKLE_XYZ, _RIGHT_KNUCKLE_YAW, _RIGHT_FINGER_XYZ, _RIGHT_AXIS, q[2], q[3])
    return float(left[0] - right[0])


def positions_by_name(names, positions, fallback_names: Optional[list] = None) -> dict:
    """보고를 이름 → 값으로 묶는다. 이름이 비면 `fallback_names`(규약의 축 순서)를 쓴다.

    이름 수와 값 수가 다르면 빈 사전이다 — 순서로 때우면 관절이 뒤바뀌어도 값이 그럴듯하게
    나온다.
    """
    keys = list(names) if names else list(fallback_names or [])
    if len(keys) != len(positions):
        return {}
    return dict(zip(keys, positions))
