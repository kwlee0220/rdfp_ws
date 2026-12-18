"""`robotiq_2f85_width` — 보고 관절각에서 개구 폭을 푸는 기하 (ROS 없음)."""

from __future__ import annotations

import math
import pathlib
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from robot_control.gripper import robotiq_2f85_width as w

_DESCRIPTION = pathlib.Path(__file__).resolve().parents[4] / 'panda_ftsensor_robotiq'
_URDF = _DESCRIPTION / 'urdf' / 'panda_ftsensor_robotiq.urdf'
_MESH = _DESCRIPTION / 'meshes' / 'inner_finger_coarse.stl'

# 시뮬레이터 6축 보고 순서 — 펑션베이 t1 규약(`functionbay_gripper_crisp.json`)의 `native_joint_names`.
_NAMES = ['finger_joint', 'left_inner_knuckle_joint', 'left_inner_finger_joint',
          'right_outer_knuckle_joint', 'right_inner_knuckle_joint', 'right_inner_finger_joint']
_SIGNS = [1.0, 1.0, -1.0, -1.0, -1.0, 1.0]


def _scalar(s: float) -> dict:
    return dict(zip(_NAMES, [s * sign for sign in _SIGNS]))


def test_open_is_the_model_stroke():
    """열림 — 벤더 URDF 손가락 메시 그대로의 행정(제원 85 mm 보다 작다)."""
    assert w.pad_gap(_scalar(0.0)) == pytest.approx(0.07849, abs=5e-5)


def test_empty_close_nearly_touches():
    """빈손 닫힘(관절 상한 0.725) — 패드가 거의 맞닿는다."""
    assert w.pad_gap(_scalar(0.725)) == pytest.approx(0.00063, abs=5e-5)


def test_measured_peg_grasp_matches_the_peg_diameter():
    """2026-12-17 t1 실측 파지 보고 — peg 지름 16.0 mm 와 1 mm 안이다.

    `inner_knuckle` 이 peg 에 막혀 0.6574 에 멈추고 `inner_finger` 만 0.7527 까지 돌았다(링키지 미강제).
    구동각 하나로 폭을 풀면 빈손 닫힘과 구분하지 못한다 — 이 시험이 그것을 막는다.
    """
    report = dict(zip(_NAMES, [0.725, 0.6574, -0.7527, -0.725, -0.6574, 0.7527]))
    gap = w.pad_gap(report)
    assert gap == pytest.approx(0.01679, abs=5e-5)
    assert abs(gap - 0.016) < 0.001


def test_width_shrinks_monotonically_while_closing():
    gaps = [w.pad_gap(_scalar(s)) for s in np.linspace(0.0, 0.725, 30)]
    assert all(a > b for a, b in zip(gaps, gaps[1:]))


def test_mirrored_report_gives_the_same_width():
    """좌우를 바꿔 놓아도(대칭 자세) 같은 폭이다 — 오른쪽 사슬의 yaw · 축 부호가 맞다는 뜻이다."""
    for s in (0.1, 0.4, 0.7):
        left_only = _scalar(s)
        gap = w.pad_gap(left_only)
        tip_left = w._pad_tip(w._LEFT_KNUCKLE_XYZ, 0.0, w._LEFT_FINGER_XYZ, w._LEFT_AXIS, s, -s)
        assert tip_left[0] == pytest.approx(gap / 2.0, abs=4e-4)


def test_missing_or_bad_joints_give_nan():
    assert math.isnan(w.pad_gap({}))
    # r2 씬은 inner_finger 를 보고하지 않는다
    r2 = {'left_inner_knuckle_joint': 0.3, 'right_inner_knuckle_joint': -0.3}
    assert math.isnan(w.pad_gap(r2))
    bad = _scalar(0.3)
    bad['left_inner_finger_joint'] = math.nan
    assert math.isnan(w.pad_gap(bad))


def test_positions_by_name_uses_the_fallback_order_only_when_names_are_empty():
    assert w.positions_by_name(['a', 'b'], [1.0, 2.0]) == {'a': 1.0, 'b': 2.0}
    assert w.positions_by_name([], [1.0, 2.0], ['x', 'y']) == {'x': 1.0, 'y': 2.0}
    assert w.positions_by_name([], [1.0, 2.0], ['x']) == {}
    assert w.positions_by_name(['a'], [1.0, 2.0]) == {}


# ---------- 상수가 원본과 같은가 ----------

@pytest.mark.skipif(not _URDF.is_file(), reason='panda_ftsensor_robotiq 가 없는 트리')
def test_constants_match_the_urdf():
    joints = {j.get('name'): j for j in ET.parse(_URDF).getroot().findall('joint')}

    def origin(name):
        o = joints[name].find('origin')
        return ([float(v) for v in o.get('xyz').split()], [float(v) for v in o.get('rpy', '0 0 0').split()],
                [float(v) for v in joints[name].find('axis').get('xyz').split()])

    for name, xyz, yaw, axis in (
            (w.LEFT_KNUCKLE, w._LEFT_KNUCKLE_XYZ, 0.0, w._LEFT_AXIS),
            (w.LEFT_FINGER, w._LEFT_FINGER_XYZ, 0.0, w._LEFT_AXIS),
            (w.RIGHT_KNUCKLE, w._RIGHT_KNUCKLE_XYZ, w._RIGHT_KNUCKLE_YAW, w._RIGHT_AXIS),
            (w.RIGHT_FINGER, w._RIGHT_FINGER_XYZ, 0.0, w._RIGHT_AXIS)):
        got_xyz, rpy, got_axis = origin(name)
        assert got_xyz == pytest.approx(list(xyz), abs=1e-12), name
        assert rpy == pytest.approx([0.0, 0.0, yaw], abs=1e-9), name
        assert got_axis == pytest.approx(list(axis)), name
    # 부모 사슬 — 패드는 inner_knuckle 아래 inner_finger 다
    assert joints[w.LEFT_FINGER].find('parent').get('link') == 'left_inner_knuckle'
    assert joints[w.RIGHT_FINGER].find('parent').get('link') == 'right_inner_knuckle'


def _stl_vertices(path) -> np.ndarray:
    data = path.read_bytes()
    count = struct.unpack('<I', data[80:84])[0]
    rows = np.frombuffer(data[84:84 + count * 50],
                         dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return rows['v'].reshape(-1, 3).astype(float)


@pytest.mark.skipif(not _MESH.is_file(), reason='panda_ftsensor_robotiq 메시가 없는 트리')
def test_pad_tip_is_on_the_mesh_inner_face():
    """패드 안쪽 면 = 메시에서 x 가 가장 작은 평면, 손끝 = 그 면의 z 최댓값."""
    v = _stl_vertices(_MESH)
    face = v[np.abs(v[:, 0] - v[:, 0].min()) < 1e-5]
    assert v[:, 0].min() == pytest.approx(w.PAD_TIP[0], abs=5e-6)
    assert face[:, 2].max() == pytest.approx(w.PAD_TIP[2], abs=5e-6)
    assert face[:, 1].min() < w.PAD_TIP[1] < face[:, 1].max()
