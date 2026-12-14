"""카메라 커버리지 판정 — 투영 · 물체 기준점 · 프레임별 판정 · 통계.

투영이 맞는지는 **기록된 실측값**에 대 본다: Isaac 은 `isaac_scene.json` 주석의 블록 픽셀,
펑션베이는 고정물 배치 설계서 §4.3 의 그리퍼 픽셀. 구현과 같은 추론으로 기대값을 만들면 부호 ·
축 실수를 함께 저지르므로(CLAUDE.md 의 중력 보상 부호 사례) 기대값은 바깥 기록에서 가져온다.
DB 질의는 PostgreSQL 이 필요해 여기서 보지 않는다(test_db_inspect.py 와 같은 선택).
"""

from __future__ import annotations

import ast
import math
from pathlib import Path

import numpy as np
import pytest

from rdfp.dataset import coverage_cmd
from rdfp.dataset.inspect import coverage as cov

# .../src/rdfp/rdfp/dataset/inspect/tests/<this> -> src/
_SRC = Path(__file__).resolve().parents[5]
_REPO = _SRC.parent
ISAAC_SCENE = _SRC / 'robot_control' / 'config' / 'isaac_scene.json'
FB_CAMERA = _SRC / 'rdfp' / 'config' / 'coverage_camera_panda_functionbay.yaml'
FB_PROFILE = _SRC / 'robot_control' / 'config' / 'backends' / 'panda_functionbay.yaml'
SETUP_SCENE = _REPO / 'scripts' / 'isaac' / 'sim_side' / 'setup_scene.py'


def _camera(width=640, height=480, f=500.0) -> cov.PinholeCamera:
    """원점에서 +x 를 보는 카메라 (화면 오른쪽 = −y, 아래 = −z)."""
    rot = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    return cov.PinholeCamera(width=width, height=height, fx=f, fy=f, cx=width / 2, cy=height / 2,
                             rotation=rot, position=np.zeros(3))


def _box(name='cube', x=1.0, y=0.0, z=0.0, size=0.1) -> dict:
    return {'name': name, 'type': 'box', 'dimensions': [size, size, size], 'position': [x, y, z],
            'orientation': [0.0, 0.0, 0.0, 1.0]}


# ------------------------------------------------------------ 투영


def test_quat_identity_and_norm() -> None:
    assert np.allclose(cov.quat_to_matrix([0, 0, 0, 1]), np.eye(3))
    assert np.allclose(cov.quat_to_matrix([0, 0, 0, 2]), np.eye(3))
    with pytest.raises(ValueError):
        cov.quat_to_matrix([0, 0, 0, 0])


def test_point_on_axis_hits_principal_point_and_behind_is_nan() -> None:
    cam = _camera()
    uv, depth = cam.project([[2.0, 0.0, 0.0], [-1.0, 0.0, 0.0]])
    assert uv[0] == pytest.approx([320.0, 240.0])
    assert depth[0] == pytest.approx(2.0)
    assert np.isnan(uv[1]).all() and depth[1] < 0
    # +y 는 화면 왼쪽, +z 는 화면 위
    (u, v), = cam.project([[1.0, 0.1, 0.1]])[0]
    assert u < 320 and v < 240


def test_isaac_projection_matches_recorded_pixels() -> None:
    """`isaac_scene.json` 주석: 블록을 x=0.42 로 당기면 640x480 의 u = 251 / 389 에 들어온다.

    같은 주석의 v=196 은 시선을 8° 올리기 **전** 값이다 — 올린 뒤에는 약 100 px 아래(≈ 298)다.
    """
    if not ISAAC_SCENE.is_file():
        pytest.skip('isaac_scene.json not in this tree')
    cam = cov.camera_from_isaac_scene(str(ISAAC_SCENE))
    assert (cam.width, cam.height) == (640, 480)
    (ua, va), (uc, vc) = cam.project([[0.42, -0.10, 0.325], [0.42, 0.10, 0.33]])[0]
    assert ua == pytest.approx(251, abs=2) and uc == pytest.approx(389, abs=2)
    assert va == pytest.approx(298, abs=5) and vc == pytest.approx(295, abs=5)


def test_isaac_aperture_default_matches_scene_script() -> None:
    if not SETUP_SCENE.is_file():
        pytest.skip('scripts/ not in this tree')
    tree = ast.parse(SETUP_SCENE.read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'get' and len(node.args) == 2
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == 'horizontal_aperture'):
            assert float(ast.literal_eval(node.args[1])) == cov.ISAAC_DEFAULT_H_APERTURE
            return
    pytest.fail('horizontal_aperture default not found in setup_scene.py')


def test_functionbay_preset_matches_recorded_gripper_pixels() -> None:
    """설계서 §4.3: 그리퍼(x≈0.46, 꽂는 높이)가 y 0.0 이면 px ≈ 1000, y 0.40 이면 px ≈ 600."""
    cam = cov.camera_from_file(str(FB_CAMERA))
    (u0, _), (u4, _) = cam.project([[0.46, 0.0, 0.06], [0.46, 0.40, 0.06]])[0]
    assert u0 == pytest.approx(1000, abs=60)
    assert u4 == pytest.approx(600, abs=60)
    # 화면 위가 +x
    (_, v_near), (_, v_far) = cam.project([[0.40, 0.2, 0.06], [0.50, 0.2, 0.06]])[0]
    assert v_far < v_near


def test_functionbay_preset_resolution_follows_backend_profile() -> None:
    """카메라를 바꾸면 프로파일 해상도가 바뀐다 — 프리셋이 뒤처지면 여기서 드러난다."""
    yaml = pytest.importorskip('yaml')
    profile = yaml.safe_load(FB_PROFILE.read_text(encoding='utf-8'))
    w, h = (int(v) for v in str(profile['camera']['resolution']).split('x'))
    cam = cov.camera_from_file(str(FB_CAMERA))
    assert (cam.width, cam.height) == (w, h)


def test_camera_file_rejects_unknown_key_and_other_axes(tmp_path) -> None:
    base = ('width: 640\nheight: 480\nfx: 500\nfy: 500\ncx: 320\ncy: 240\n'
            'position: [0, 0, 1]\norientation: [0, 0, 0, 1]\n')
    p = tmp_path / 'cam.yaml'
    p.write_text(base + 'fov: 60\n')
    with pytest.raises(ValueError, match='unknown'):
        cov.camera_from_file(str(p))
    p.write_text(base + 'axes: usd\n')
    with pytest.raises(ValueError, match='axes'):
        cov.camera_from_file(str(p))
    p.write_text(base.replace('fx: 500\n', ''))
    with pytest.raises(ValueError, match='missing'):
        cov.camera_from_file(str(p))


# ------------------------------------------------------------ 물체 · 판정


def test_object_points_follow_solid_primitive_order() -> None:
    cyl = {'name': 'peg', 'type': 'cylinder', 'dimensions': [0.05, 0.008], 'position': [0, 0, 0]}
    pts = cov.object_points(cyl)
    assert pts.shape == (9, 3)
    assert np.ptp(pts[:, 2]) == pytest.approx(0.05)       # 높이가 첫 값
    assert np.ptp(pts[:, 0]) == pytest.approx(0.016)      # 반지름이 두 번째 값
    mesh = {'name': 'peg_hole', 'type': 'mesh', 'dimensions': [], 'position': [1, 2, 3]}
    assert cov.object_points(mesh).tolist() == [[1.0, 2.0, 3.0]]


def test_object_points_apply_orientation() -> None:
    s = math.sqrt(0.5)
    long_x = {'type': 'box', 'dimensions': [0.4, 0.1, 0.1], 'position': [0, 0, 0],
              'orientation': [0.0, 0.0, s, s]}       # z 축 90° — 긴 변이 y 로 간다
    pts = cov.object_points(long_x)
    assert np.ptp(pts[:, 1]) == pytest.approx(0.4)
    assert np.ptp(pts[:, 0]) == pytest.approx(0.1)


def test_classify_in_partial_out() -> None:
    cam = _camera()
    assert cov.classify(cam, cov.object_points(_box(x=1.0))) == cov.IN
    # 오른쪽 가장자리(u = 639)에 걸친다: 중심 u = 320 + 500*0.63 = 635
    edge = _box(x=1.0, y=-0.63)
    assert cov.classify(cam, cov.object_points(edge)) == cov.PARTIAL
    assert cov.classify(cam, cov.object_points(_box(x=1.0, y=-2.0))) == cov.OUT
    assert cov.classify(cam, cov.object_points(_box(x=-1.0))) == cov.OUT
    # 여유를 두면 화면 안쪽 물체도 가장자리 판정이 바뀐다
    near_edge = _box(x=1.0, y=-0.5)
    assert cov.classify(cam, cov.object_points(near_edge)) == cov.IN
    assert cov.classify(cam, cov.object_points(near_edge), margin_px=60) == cov.PARTIAL


def test_scene_track_uses_last_snapshot_before_frame() -> None:
    track = cov.SceneTrack([(200, [_box('b')]), (100, [_box('a')])])
    assert [o['name'] for o in track.at(50)] == ['a']       # 첫 스냅샷 이전 → 첫 스냅샷
    assert [o['name'] for o in track.at(150)] == ['a']
    assert [o['name'] for o in track.at(200)] == ['b']
    assert track.names() == ['a', 'b']
    assert cov.SceneTrack([]).at(0) == []


def test_evaluate_counts_gap_and_missing() -> None:
    cam = _camera()
    sec = 1_000_000_000
    # cube: 0~1 s 안, 2~3 s 밖(화면 오른쪽 밖), 4 s 다시 안. ball 은 3 s 부터 사라진다.
    track = cov.SceneTrack([
        (0, [_box('cube'), _box('ball', y=0.2)]),
        (2 * sec, [_box('cube', y=-2.0), _box('ball', y=0.2)]),
        (3 * sec, [_box('cube', y=-2.0)]),
        (4 * sec, [_box('cube')]),
    ])
    stamps = [i * sec for i in range(5)]
    results = {r.name: r for r in cov.evaluate(cam, stamps, {cov.OBJECTS_TOPIC: track})}
    cube, ball = results['cube'], results['ball']
    assert cube.states == [cov.IN, cov.IN, cov.OUT, cov.OUT, cov.IN]
    assert cube.ratio(cov.IN) == pytest.approx(0.6)
    assert cube.longest_gap_sec == pytest.approx(1.0)
    assert ball.counts[cov.MISSING] == 2
    assert ball.as_dict()['ratio']['in'] == pytest.approx(0.6)


def test_overlay_indices_include_gap_starts() -> None:
    r = cov.ObjectCoverage(topic=cov.OBJECTS_TOPIC, name='x',
                           states=[cov.IN] * 5 + [cov.OUT] * 3 + [cov.IN] * 4)
    assert coverage_cmd.overlay_indices([r], 12, every=10, limit=100) == [0, 5, 10]
    assert coverage_cmd.overlay_indices([r], 12, every=10, limit=2) == [0, 5]


def test_draw_overlay_leaves_input_untouched() -> None:
    pytest.importorskip('cv2')
    cam = _camera()
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    out = cov.draw_overlay(img, cam, [(_box(), cov.IN), (_box('gone', x=-1.0), cov.OUT)])
    assert img.sum() == 0 and out.sum() > 0


# ------------------------------------------------------------ CLI


def test_default_camera_file_per_backend() -> None:
    assert coverage_cmd.default_camera_file('panda_functionbay').endswith(
        'coverage_camera_panda_functionbay.yaml')
    if ISAAC_SCENE.is_file():
        assert coverage_cmd.default_camera_file('panda_isaac').endswith('isaac_scene.json')
    with pytest.raises(ValueError, match='no camera model'):
        coverage_cmd.default_camera_file('panda_mock')
