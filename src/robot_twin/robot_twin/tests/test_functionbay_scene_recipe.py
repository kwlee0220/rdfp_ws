"""펑션베이 트윈의 `reset_scene` — 레시피의 `in:` 키와, **트윈이 뽑은 배치를 노드가 받는가.**

트윈은 레시피대로 배치를 뽑아 `/scene/reset` 으로 보내고, `functionbay_scene_state_node` 는
`robot_control.functionbay.scene_layout` 으로 검증해 **거부**한다(겹침 · 작업 영역 · peg 자리).
**두 곳의 규칙이라 조용히 갈라진다** — 레시피의 `min_separation` 은 중심 거리(원)이고 노드는
축마다 발자국 + 틈(사각형)을 본다. 거부는 런타임에만, 수집 루프가 이미 돈 뒤에 드러나므로
여기서 seed 를 많이 돌려 묶는다.
"""

from __future__ import annotations

import math
import os

import pytest

from robot_twin.backends import _sample_scene, scene_recipes, validate_operation_config
from robot_twin.config import OperationConfig, load_config

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), 'config', 'twins', 'rdfp01.yaml')

HOLE_TRAY = [{'name': 'peg_hole', 'x': [0.40, 0.55], 'y': [-0.15, 0.15]},
             {'name': 'peg_tray', 'x': [0.40, 0.55], 'y': [-0.15, 0.15]}]


def _recipe(peg_in, **extra):
    return {'min_separation': 0.09,
            'objects': HOLE_TRAY + [{'name': 'peg', 'type': 'cylinder', 'in': peg_in, **extra}]}


# ----- `in:` — 좌표가 아니라 꽂힐 자리로 놓는다 ------------------------------------


def test_peg_takes_the_xy_of_its_host():
    out = {o['name']: o for o in _sample_scene(_recipe('peg_tray'), 7)}

    assert out['peg']['in'] == 'peg_tray'
    assert (out['peg']['position']['x'], out['peg']['position']['y']) == (
        out['peg_tray']['position']['x'], out['peg_tray']['position']['y'])
    assert out['peg']['position']['z'] == 0.0, '높이는 scene 노드가 정한다'


def test_a_list_of_hosts_is_chosen_from_and_both_occur():
    hosts = {_sample_scene(_recipe(['peg_hole', 'peg_tray']), seed)[2]['in'] for seed in range(40)}

    assert hosts == {'peg_hole', 'peg_tray'}


def test_the_same_seed_gives_the_same_layout():
    assert _sample_scene(_recipe(['peg_hole', 'peg_tray']), 3) == \
        _sample_scene(_recipe(['peg_hole', 'peg_tray']), 3)


def test_the_hosted_object_does_not_count_against_min_separation():
    """peg 는 꽂힌 고정물과 겹치는 것이 정상이다 — 세면 어떤 배치도 성립하지 않는다."""
    _sample_scene(_recipe('peg_hole'), 0)


def test_output_keeps_the_recipe_order():
    names = [o['name'] for o in _sample_scene(
        {'objects': [{'name': 'peg', 'in': 'peg_tray'}] + HOLE_TRAY}, 0)]

    assert names == ['peg', 'peg_hole', 'peg_tray']


@pytest.mark.parametrize('spec, match', [
    ({'name': 'peg', 'in': 'table'}, 'not placed by coordinates'),
    ({'name': 'peg', 'in': 'peg_tray', 'x': 0.5}, 'do not also give x'),
    ({'name': 'peg', 'in': []}, 'object name or a list'),
    ({'name': 'peg', 'in': 3}, 'object name or a list')])
def test_malformed_in_is_refused(spec, match):
    with pytest.raises(ValueError, match=match):
        _sample_scene({'objects': HOLE_TRAY + [spec]}, 0)


def test_two_objects_cannot_share_one_host():
    recipe = {'objects': HOLE_TRAY + [{'name': 'peg', 'in': 'peg_tray'},
                                      {'name': 'peg2', 'in': 'peg_tray'}]}
    with pytest.raises(ValueError, match='already taken'):
        _sample_scene(recipe, 0)


def test_unnamed_objects_are_refused_with_in():
    with pytest.raises(ValueError, match='name every object'):
        _sample_scene({'objects': [{'x': 0.5, 'y': 0.0}, {'name': 'peg', 'in': 'box_0'}]}, 0)


def test_max_separation_bounds_the_distance():
    recipe = dict(_recipe('peg_tray'), max_separation=0.12)
    for seed in range(100):
        out = {o['name']: o['position'] for o in _sample_scene(recipe, seed)}
        a, b = out['peg_hole'], out['peg_tray']
        assert 0.09 <= math.hypot(a['x'] - b['x'], a['y'] - b['y']) <= 0.12


def test_max_separation_alone_works_and_below_min_is_refused():
    _sample_scene({'max_separation': 0.2, 'objects': HOLE_TRAY}, 0)
    with pytest.raises(ValueError, match='below min_separation'):
        _sample_scene(dict(_recipe('peg_tray'), max_separation=0.05), 0)


def test_unsatisfiable_max_separation_fails():
    far = {'max_separation': 0.01, 'objects': [{'name': 'a', 'x': 0.0, 'y': 0.0},
                                               {'name': 'b', 'x': 0.5, 'y': 0.0}]}
    with pytest.raises(ValueError, match='max_separation'):
        _sample_scene(far, 0)


def test_a_broken_recipe_fails_at_startup_not_at_the_first_call():
    op = OperationConfig.model_validate({
        'name': 'reset_scene', 'kind': 'sync', 'resource': ['scene', 'arm'],
        'backend': {'service': '/scene/reset', 'service_type': 'rdfp_msgs/srv/ResetScene',
                    'scenes': {'bad': {'objects': HOLE_TRAY + [{'name': 'peg', 'in': 'nowhere'}]}}}})

    with pytest.raises(ValueError, match="scene recipe 'bad'"):
        validate_operation_config(op)


# ----- 출하 설정 — 트윈이 뽑는 배치를 노드가 받는가 -----------------------------------


@pytest.fixture(scope='module')
def shipped():
    return scene_recipes(load_config(CONFIG).operation('reset_scene'))


@pytest.fixture(scope='module')
def node_check():
    """노드와 **같은 검증 함수**로 본다 — 규칙을 여기 다시 쓰면 둘이 갈라진다."""
    layout = pytest.importorskip('robot_control.functionbay.scene_layout')
    fixtures_mod = pytest.importorskip('robot_control.scene.fixtures')

    def check(objects):
        poses = {o['name']: ((o['position']['x'], o['position']['y'], 0.003), (0.0, 0.0, 0.0))
                 for o in objects if o['name'] != 'peg'}
        fixtures = fixtures_mod.load_fixtures_at('panda_functionbay', poses)
        requested = [layout.Requested(o['name'], (o['position']['x'], o['position']['y'],
                                                  o['position']['z']),
                                      tuple(o['orientation'][k] for k in 'xyzw'))
                     for o in objects]
        return layout.plan_layout(requested, fixtures, 'peg', 0.05)

    return check


def test_shipped_recipes_are_initial_and_peg_layout(shipped):
    assert set(shipped) == {'initial', 'peg_layout'}


def test_initial_is_the_simulators_original_layout(shipped, node_check):
    plan = node_check(_sample_scene(shipped['initial'], 0))

    assert plan['peg_hole'][:2] == (0.5, 0.0)
    assert plan['peg_tray'][:2] == (0.5, -0.1)
    assert plan['peg'][:2] == (0.5, -0.1)


def test_peg_layout_starts_the_fixtures_at_most_30_cm_apart(shipped):
    """에피소드 시작 때 두 고정물 거리 ≤ 0.30 m (사용자 요청, 2026-12-07).

    범위(x 0.43–0.48, y 0.00–0.40)의 대각선이 0.403 이라 상한이 실제로 묶인다 — 레시피에서
    `max_separation` 이 빠지면 이 시험이 그 거리를 넘는 배치를 잡는다.
    """
    assert shipped['peg_layout']['max_separation'] <= 0.30
    longest = 0.0
    for seed in range(300):
        out = {o['name']: o['position'] for o in _sample_scene(shipped['peg_layout'], seed)}
        a, b = out['peg_hole'], out['peg_tray']
        d = math.hypot(a['x'] - b['x'], a['y'] - b['y'])
        assert 0.09 <= d <= 0.30
        longest = max(longest, d)
    assert longest > 0.25, '범위가 상한까지 쓰이는가 — 너무 좁혀졌으면 레시피를 본다'


def test_peg_layout_always_starts_the_peg_in_the_tray(shipped):
    """수집은 트레이 → 구멍이다 — 클라이언트가 peg 가 꽂힌 반대쪽으로 옮기므로 시작이 정한다."""
    for seed in range(100):
        peg = {o['name']: o for o in _sample_scene(shipped['peg_layout'], seed)}['peg']
        assert peg['in'] == 'peg_tray'


def test_every_peg_layout_sample_is_accepted_by_the_node(shipped, node_check):
    """`min_separation` 이 노드의 축별 틈보다 작으면 대각 배치가 가끔 거부된다 — 300 개를 본다."""
    for seed in range(300):
        node_check(_sample_scene(shipped['peg_layout'], seed))
