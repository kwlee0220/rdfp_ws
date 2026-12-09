"""트윈의 `fixtures` 변수 — 고정물 목록을 어디서 어떻게 싣는가.

구멍·트레이는 `/tf` 에도 `/scene/objects` 에도 없다. 이 변수가 없으면 에이전트는
*"다른 hole 로 옮겨라"* 의 목적지를 **알 길이 없다.**

위치는 `/scene/fixtures`(scene 노드가 시뮬레이터 설정 DB 에서 읽어 낸다)가 정본이고,
형상은 백엔드 정의 json 에 있다. `fixture_map` projection 이 둘을 합친다. 확인하는 것은
① 합친 값이 예전 정적 변수와 같은 모양인가(클라이언트가 그대로 읽는다), ② **배치가 바뀌면
다음 읽기가 새 자리를 내는가**(예전 정적 변수는 첫 값을 붙들어 팔을 옛 자리로 보냈다 —
2026-12-06), ③ 빠지거나 어긋난 값을 조용히 넘기지 않는가 다.
"""

from __future__ import annotations

from typing import Any

import functools
import math
import os

import pytest

pytest.importorskip('robot_control.scene.fixtures')

from robot_twin.config import TwinConfig, VariableConfig      # noqa: E402
from robot_twin.serialize import SerializationError, project_fixture_map  # noqa: E402
from robot_twin.snapshot import Snapshot                       # noqa: E402
from robot_twin.variables import VariableCache                 # noqa: E402

BACKEND = 'panda_functionbay'


def _message(poses: dict, frame: str = 'panda_link0') -> dict:
    """`to_jsonable` 을 거친 `SceneObjects` 와 같은 모양. `poses`: 이름 → (xyz, yaw)."""
    objects = []
    for name, ((x, y, z), yaw) in poses.items():
        objects.append({'name': name, 'type': 'mesh', 'dimensions': [],
                        'pose': {'position': {'x': x, 'y': y, 'z': z},
                                 'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2),
                                                 'w': math.cos(yaw / 2)}}})
    return {'header': {'stamp': {'sec': 1, 'nanosec': 0}, 'frame_id': frame}, 'objects': objects}


LAYOUT = {'peg_hole': ((0.5, 0.0, 0.003), 0.0), 'peg_tray': ((0.5, -0.1, 0.003), 0.0)}


def test_positions_from_the_topic_are_combined_with_the_geometry() -> None:
    payload = project_fixture_map(_message(LAYOUT), backend=BACKEND)

    assert payload['frame'] == 'panda_link0'
    assert set(payload['fixtures']) == {'peg_hole', 'peg_tray'}
    hole = payload['fixtures']['peg_hole']
    assert hole['position'] == pytest.approx({'x': 0.5, 'y': 0.0, 'z': 0.003})
    # 입구 = 원점 + 형상의 entry_z (실측 2026-09-09)
    assert hole['entry_point']['z'] == pytest.approx(0.028)
    assert hole['depth'] == pytest.approx(0.025)
    assert hole['inner_diameter'] == pytest.approx(0.017)


def test_a_moved_fixture_moves_its_entry_point() -> None:
    moved = {**LAYOUT, 'peg_tray': ((0.4, -0.2, 0.003), 0.0)}

    tray = project_fixture_map(_message(moved), backend=BACKEND)['fixtures']['peg_tray']

    assert (tray['entry_point']['x'], tray['entry_point']['y']) == pytest.approx((0.4, -0.2))


def test_a_fixture_missing_from_the_message_is_an_error_not_the_origin() -> None:
    with pytest.raises(SerializationError, match='peg_tray'):
        project_fixture_map(_message({'peg_hole': LAYOUT['peg_hole']}), backend=BACKEND)


def test_a_message_in_another_frame_is_refused() -> None:
    with pytest.raises(SerializationError, match='frame'):
        project_fixture_map(_message(LAYOUT, frame='world'), backend=BACKEND)


# ----- 캐시를 거쳐서 — 트윈이 실제로 내는 값 --------------------------------------


class _Logger:
    def info(self, *_: Any) -> None: ...
    def warning(self, *_: Any) -> None: ...
    def error(self, *_: Any) -> None: ...


class _Node:
    def get_logger(self) -> _Logger:
        return _Logger()


def _fixtures_config() -> VariableConfig:
    return VariableConfig.model_validate({
        'name': 'fixtures', 'projection': 'fixture_map', 'staleness_ms': 3000,
        'source': {'type': 'topic', 'topic': '/scene/fixtures', 'msg': 'rdfp_msgs/msg/SceneObjects'}})


def test_the_twin_reports_the_new_layout_on_the_next_read() -> None:
    """F8 회귀 — 예전 정적 변수는 첫 읽기 값을 기동 동안 붙들었다.

    배치를 옮긴 뒤에도 트윈이 옛 구멍 자리를 내 팔이 peg 를 탁자에 놓았다(2026-12-06).
    """
    cache = VariableCache(_Node(), [_fixtures_config()], projections={
        'fixture_map': functools.partial(project_fixture_map, backend=BACKEND)})
    entry = cache.entry('fixtures')

    entry.snapshot = Snapshot(msg=_message(LAYOUT), received_at=0.0, gen=1)
    before = entry.value()['fixtures']['peg_hole']['entry_point']
    entry.snapshot = Snapshot(msg=_message({**LAYOUT, 'peg_hole': ((0.45, 0.1, 0.003), 0.0)}),
                              received_at=0.5, gen=2)
    after = entry.value()['fixtures']['peg_hole']['entry_point']

    assert (before['x'], before['y']) == pytest.approx((0.5, 0.0))
    assert (after['x'], after['y']) == pytest.approx((0.45, 0.1))


def test_an_unwired_fixture_map_fails_instead_of_leaking_the_raw_message() -> None:
    """런타임이 구현을 안 넣었으면 원본 메시지(형상 없는 위치)를 내지 않는다."""
    entry = VariableCache(_Node(), [_fixtures_config()]).entry('fixtures')
    entry.snapshot = Snapshot(msg=_message(LAYOUT), received_at=0.0, gen=1)

    with pytest.raises(SerializationError, match='not wired'):
        entry.value()


# ----- 설정 ------------------------------------------------------------------------


def test_fixture_map_requires_a_backend() -> None:
    """형상을 어느 정의에서 읽을지 모른다 — 기동 때 거부한다."""
    with pytest.raises(ValueError, match='twin.backend'):
        TwinConfig.model_validate({'twin': {'id': 'panda_test'}, 'moveit': {'move_group_mode': 'jtc'},
                                   'variables': [_fixtures_config().model_dump()]})


def test_functionbay_config_reads_fixtures_from_the_topic() -> None:
    """설정에 없으면 코드가 아무리 맞아도 `/variables` 에 안 나온다."""
    from robot_twin.config import load_config

    path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__)))), 'config', 'twins', 'rdfp01.yaml')
    var = load_config(path).variable('fixtures')

    assert var is not None
    assert var.source.type == 'topic' and var.source.topic == '/scene/fixtures'
    assert var.source.qos.durability == 'transient_local'     # 노드가 TRANSIENT_LOCAL 로 낸다
    assert var.projection == 'fixture_map'
    # 발행이 끊기면(노드가 위치를 못 읽으면) stale 로 보여야 한다 — 옛 위치가 신선해 보이면 안 된다.
    assert var.staleness_ms is not None
