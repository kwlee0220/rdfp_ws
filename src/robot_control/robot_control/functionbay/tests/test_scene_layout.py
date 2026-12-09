"""`/scene/reset` 배치 검증 — **틀린 배치를 설정 파일에 쓰지 않는가.**

여기서 통과한 값이 그대로 vm.xml 에 쓰이고, 다음 `/scene/start` 에서 물리 배치가 된다.
틀리면 에러가 아니라 "구멍이 겹쳐 있다" · "peg 가 허공에서 떨어진다"로 나타난다.
"""

from __future__ import annotations

import math
import os

import pytest

from robot_control.functionbay.scene_layout import (
    PEG_CLEARANCE, LayoutError, Limits, Requested, host_of, plan_layout)
from robot_control.scene.fixtures import load_fixtures_file

DEFINITION = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))), 'config', 'functionbay_fixtures.json')
IDENTITY = (0.0, 0.0, 0.0, 1.0)
PEG_HEIGHT = 0.05


@pytest.fixture
def fixtures():
    """2026-12-06 t1 원래 배치 — 구멍 (0.5, 0), 트레이 (0.5, −0.1), 둘 다 z 0.003."""
    return load_fixtures_file(DEFINITION, poses={
        'peg_hole': ((0.5, 0.0, 0.003), (0.0, 0.0, 0.0)),
        'peg_tray': ((0.5, -0.1, 0.003), (0.0, 0.0, 0.0))})


def _req(hole=(0.5, 0.0), tray=(0.5, -0.1), peg=(0.5, -0.1), z=0.0, quat=IDENTITY):
    return [Requested('peg_hole', (*hole, z), quat), Requested('peg_tray', (*tray, z), IDENTITY),
            Requested('peg', (*peg, 0.0), IDENTITY)]


def test_the_original_layout_reproduces_the_simulator_values(fixtures):
    """시뮬레이터 원본 vm.xml 과 같은 값 — peg 는 트레이 바닥 위 `0.028001`."""
    plan = plan_layout(_req(), fixtures, 'peg', PEG_HEIGHT)

    assert plan['peg_hole'] == (0.5, 0.0, 0.003)
    assert plan['peg_tray'] == (0.5, -0.1, 0.003)
    assert plan['peg'] == pytest.approx((0.5, -0.1, 0.028001), abs=1e-12)
    assert host_of(plan, 'peg') == 'peg_tray'


def test_peg_follows_the_fixture_it_is_placed_in(fixtures):
    plan = plan_layout(_req(hole=(0.45, 0.1), tray=(0.4, -0.2), peg=(0.45, 0.1)), fixtures, 'peg',
                       PEG_HEIGHT)

    assert plan['peg'][:2] == (0.45, 0.1)
    assert plan['peg'][2] == pytest.approx(0.003 + PEG_HEIGHT / 2 + PEG_CLEARANCE)
    assert host_of(plan, 'peg') == 'peg_hole'


def test_peg_xy_is_snapped_onto_the_fixture_center(fixtures):
    """1 mm 안의 어긋남은 고정물 중심으로 맞춘다 — 반쯤 걸친 peg 를 만들지 않는다."""
    plan = plan_layout(_req(peg=(0.5004, -0.1003)), fixtures, 'peg', PEG_HEIGHT)

    assert plan['peg'][:2] == (0.5, -0.1)


def test_peg_outside_every_fixture_is_refused(fixtures):
    """탁자 위 시작은 아직 안 받는다(설계서 O1) — r2 에서는 탁자를 뚫고 떨어진다."""
    with pytest.raises(LayoutError, match='not in a fixture'):
        plan_layout(_req(peg=(0.45, -0.05)), fixtures, 'peg', PEG_HEIGHT)


@pytest.mark.parametrize('objects, match', [
    ([], 'cannot clear'),
    (_req()[:2], 'missing'),
    (_req() + [Requested('cube', (0.4, 0.0, 0.0), IDENTITY)], 'unknown'),
    (_req() + [Requested('peg', (0.5, -0.1, 0.0), IDENTITY)], 'twice')])
def test_the_request_must_be_the_whole_scene(fixtures, objects, match):
    with pytest.raises(LayoutError, match=match):
        plan_layout(objects, fixtures, 'peg', PEG_HEIGHT)


def test_a_rotated_fixture_is_refused(fixtures):
    yaw = (0.0, 0.0, math.sin(0.1), math.cos(0.1))
    with pytest.raises(LayoutError, match='upright'):
        plan_layout(_req(quat=yaw), fixtures, 'peg', PEG_HEIGHT)


def test_a_negated_identity_is_still_upright(fixtures):
    """`q` 와 `-q` 는 같은 회전이다 — 펑션베이 TF 가 항등을 `(0,0,0,-1)` 로 준다."""
    plan_layout(_req(quat=(0.0, 0.0, 0.0, -1.0)), fixtures, 'peg', PEG_HEIGHT)


def test_outside_the_workspace_is_refused(fixtures):
    with pytest.raises(LayoutError, match='workspace'):
        plan_layout(_req(hole=(0.8, 0.0)), fixtures, 'peg', PEG_HEIGHT)


def test_custom_limits_are_used(fixtures):
    with pytest.raises(LayoutError, match='workspace'):
        plan_layout(_req(), fixtures, 'peg', PEG_HEIGHT, Limits(x=(0.3, 0.45)))


def test_fixtures_too_close_for_the_fingers_are_refused(fixtures):
    """발자국 40 mm + 틈 20 mm — 중심 50 mm 는 손가락이 내려갈 자리가 없다."""
    with pytest.raises(LayoutError, match='too close'):
        plan_layout(_req(hole=(0.5, -0.05)), fixtures, 'peg', PEG_HEIGHT)


def test_fixtures_apart_along_one_axis_are_fine(fixtures):
    """축 정렬 사각형이라 한 축으로만 충분히 떨어져 있으면 된다 (60 mm)."""
    plan_layout(_req(hole=(0.56, -0.1)), fixtures, 'peg', PEG_HEIGHT)


def test_requested_z_must_match_or_be_left_zero(fixtures):
    """높이는 노드가 정한다 — 다른 높이를 원하는 호출자를 조용히 무시하지 않는다."""
    plan_layout(_req(z=0.003), fixtures, 'peg', PEG_HEIGHT)
    with pytest.raises(LayoutError, match='height is fixed'):
        plan_layout(_req(z=0.1), fixtures, 'peg', PEG_HEIGHT)


def test_non_finite_positions_are_refused(fixtures):
    with pytest.raises(LayoutError, match='finite'):
        plan_layout(_req(hole=(float('nan'), 0.0)), fixtures, 'peg', PEG_HEIGHT)
