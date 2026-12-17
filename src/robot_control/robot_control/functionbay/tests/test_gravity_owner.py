"""중력 보상 주체 판정 — 씬 솔버 `Gravity_Compensation.Use` × 프로파일 보상 블록.

**이중 보상과 무보상은 에러 없이 "팔이 몇 mm 어긋난 곳에 선다"로만 나타난다** — 2026-12-14
`MMR-Build_261214` 인수에서 배포본(솔버 보상 켬) + 기존 프로파일(우리 보상 켬)이 이중이었고,
게인 대조(A-19)는 그것을 통과시켰다. 그래서 판정을 실행 가능하게 둔다. ROS 없이 돈다.
"""

from __future__ import annotations

import os

import pytest

from robot_control.functionbay import gravity_owner, sim_db
from robot_control.functionbay.gravity_owner import (OWNER_BOTH, OWNER_NONE, OWNER_RDFP, OWNER_SIMULATOR,
                                                     owner_of)
from robot_control.functionbay.tests.fake_sim_db import make_database, make_json_scene


@pytest.mark.parametrize('ours, simulator, owner', [
    (True, False, OWNER_RDFP), (False, True, OWNER_SIMULATOR),
    (True, True, OWNER_BOTH), (False, False, OWNER_NONE)])
def test_owner_table(ours, simulator, owner):
    assert owner_of(ours, simulator) == owner


@pytest.mark.parametrize('use, expected', [('true', True), ('false', False), ('True', True), (None, False)])
def test_json_scene_solver_flag(tmp_path, use, expected):
    """블록이 없으면 보상 없음이다 — 벤더 릴리즈노트(261214)의 규약."""
    root = make_json_scene(str(tmp_path), gravity_use=use)
    assert sim_db.solver_gravity_compensation(root, 't1') is expected


def test_an_unknown_use_value_is_refused_not_read_as_off(tmp_path):
    root = make_json_scene(str(tmp_path), gravity_use='yes')
    with pytest.raises(ValueError, match='Use'):
        sim_db.solver_gravity_compensation(root, 't1')


def test_xml_scene_reads_the_solver_vm_file(tmp_path):
    """옛 xml 씬(`r2__RecurDyn_1_vm.xml`)은 `<Gravity_Compensation Use=... />` 요소다."""
    root = make_database(str(tmp_path), scene='r2')
    assert sim_db.solver_gravity_compensation(root, 'r2') is False
    path = os.path.join(root, 'Database', 'VariableModel', 'r2__RecurDyn_1_vm.xml')
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write('<?xml version="1.0"?><Solver><Gravity_Compensation Use="true" URDF="panda_urdf_tool" />'
                     '</Solver>')
    assert sim_db.solver_gravity_compensation(root, 'r2') is True


def test_missing_scene_is_an_error_not_off(tmp_path):
    os.makedirs(tmp_path / 'Database')
    with pytest.raises(FileNotFoundError):
        sim_db.solver_gravity_compensation(str(tmp_path), 't1')


@pytest.mark.parametrize('use, ours, owner, ok', [
    ('true', True, OWNER_BOTH, False), ('true', False, OWNER_SIMULATOR, True),
    ('false', True, OWNER_RDFP, True), ('false', False, OWNER_NONE, False)])
def test_inspect_pairs_the_scene_with_the_profile(tmp_path, monkeypatch, use, ours, owner, ok):
    monkeypatch.setattr(gravity_owner, 'profile_compensates', lambda backend=None: ours)
    root = make_json_scene(str(tmp_path), gravity_use=use)
    result = gravity_owner.inspect(database=root, scene='t1')
    assert (result.owner, result.ok) == (owner, ok)
    if owner == OWNER_BOTH:
        assert 'Double gravity compensation' in result.message
    if owner == OWNER_NONE:
        assert 'No gravity compensation' in result.message


def test_inspect_reads_the_database_from_the_environment(tmp_path, monkeypatch):
    monkeypatch.setattr(gravity_owner, 'profile_compensates', lambda backend=None: True)
    monkeypatch.setenv(sim_db.DATABASE_ENV, make_json_scene(str(tmp_path), gravity_use='true'))
    assert gravity_owner.inspect('panda_functionbay', scene='t1').owner == OWNER_BOTH
