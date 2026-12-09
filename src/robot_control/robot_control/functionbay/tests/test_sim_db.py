"""시뮬레이터 설정 DB 읽기 · 쓰기 — **배치의 정본을 틀리게 읽거나 망가뜨리지 않는가.**

이 파일들은 시뮬레이터 편집기가 만든 것이고, 우리가 쓴 값이 다음 `/scene/start` 에서
그대로 물리 배치가 된다. 틀리면 에러가 아니라 "구멍이 엉뚱한 데 있다"로 나타난다.
"""

from __future__ import annotations

import json
import os
import stat

import pytest

from robot_control.functionbay import sim_db
from robot_control.functionbay.tests.fake_sim_db import BOM, make_database

REAL_DATABASE = '/mnt/d/MMR-Build_261002/MMR_Database'


@pytest.fixture
def database(tmp_path):
    return make_database(str(tmp_path / 'MMR_Database'))


def test_reads_every_floating_joint_by_link(database):
    joints = sim_db.read_floating_joints(database, 't1')

    assert set(joints) == {'peg_hole_round_16', 'peg_round_16', 'peg_tray_round_16'}
    hole = joints['peg_hole_round_16']
    assert hole.xyz == (0.5, 0.0, 0.003)
    assert hole.rpy == (0.0, 0.0, 0.0)
    assert hole.static is True and hole.name == 'floating_1'
    assert joints['peg_round_16'].static is False


def test_other_scenes_files_are_not_mixed_in(database):
    """같은 폴더에 `r2__floating_*` 가 있어도 `t1` 만 읽는다."""
    make_database(database, scene='r2', floating={1: ('peg_hole_round_16', '9 9 9', True)})

    assert sim_db.read_floating_joints(database, 't1')['peg_hole_round_16'].xyz[0] == 0.5


def test_unknown_scene_is_an_error_not_an_empty_set(database):
    """씬 이름 오타를 빈 배치로 받으면 "고정물이 없다"로 뭉개진다."""
    with pytest.raises(FileNotFoundError, match='t9'):
        sim_db.read_floating_joints(database, 't9')


def test_base_not_at_the_origin_is_refused(tmp_path):
    """`panda_link0` 가 원점에 없으면 씬 좌표가 로봇 좌표가 아니다 — 값을 주지 않는다."""
    root = make_database(str(tmp_path / 'db'), base_xyz='0.1 0 0')

    with pytest.raises(ValueError, match='panda_link0'):
        sim_db.read_floating_joints(root, 't1')


def test_the_same_link_placed_twice_is_refused(tmp_path):
    root = make_database(str(tmp_path / 'db'), floating={
        1: ('peg_hole_round_16', '0.5 0 0.003', True),
        2: ('peg_hole_round_16', '0.4 0 0.003', True)})

    with pytest.raises(ValueError, match='already placed'):
        sim_db.read_floating_joints(root, 't1')


def test_a_malformed_origin_is_refused(tmp_path):
    root = make_database(str(tmp_path / 'db'), floating={1: ('peg_hole_round_16', '0.5 0', True)})

    with pytest.raises(ValueError, match='three'):
        sim_db.read_floating_joints(root, 't1')


# ----- 쓰기 — 다음 /scene/start 에 그대로 물리 배치가 된다 ------------------------


def test_write_changes_only_the_origin_and_keeps_bom_and_crlf(database):
    joint = sim_db.read_floating_joints(database, 't1')['peg_tray_round_16']
    with open(joint.path, 'rb') as handle:
        before = handle.read()

    sim_db.write_floating_origin(joint, (0.4, -0.2, 0.003))

    with open(joint.path, 'rb') as handle:
        after = handle.read()
    assert after.startswith(BOM)
    assert after.count(b'\r\n') == before.count(b'\r\n')
    assert after == before.replace(b'xyz="0.5 -0.1 0.003"', b'xyz="0.4 -0.2 0.003"')
    assert sim_db.read_floating_joints(database, 't1')['peg_tray_round_16'].xyz == (0.4, -0.2, 0.003)


def test_write_uses_the_simulators_number_style(database):
    """`0.45` · `-0.1` · `0` — `0.45000000000000001` 이나 `-0` 을 쓰지 않는다."""
    joint = sim_db.read_floating_joints(database, 't1')['peg_hole_round_16']

    sim_db.write_floating_origin(joint, (0.45, -0.0, 0.028001), rpy=(0.0, 0.0, 0.0))

    with open(joint.path, 'rb') as handle:
        text = handle.read().decode('utf-8-sig')
    assert 'xyz="0.45 0 0.028001"' in text and 'rpy="0 0 0"' in text


def test_write_leaves_no_temporary_file_and_keeps_permissions(database):
    joint = sim_db.read_floating_joints(database, 't1')['peg_hole_round_16']
    os.chmod(joint.path, 0o644)

    sim_db.write_floating_origin(joint, (0.45, 0.1, 0.003))

    folder = os.path.dirname(joint.path)
    assert not [n for n in os.listdir(folder) if n.endswith('.tmp')]
    assert stat.S_IMODE(os.stat(joint.path).st_mode) == 0o644


def test_write_refuses_non_finite_values(database):
    joint = sim_db.read_floating_joints(database, 't1')['peg_hole_round_16']
    with open(joint.path, 'rb') as handle:
        before = handle.read()

    with pytest.raises(ValueError, match='finite'):
        sim_db.write_floating_origin(joint, (float('nan'), 0.0, 0.003))

    with open(joint.path, 'rb') as handle:
        assert handle.read() == before, '실패한 쓰기가 파일을 건드렸다'


# ----- 경로 · 활성 씬 ------------------------------------------------------------


def test_environment_variable_wins_over_the_profile(database, monkeypatch):
    monkeypatch.setenv(sim_db.DATABASE_ENV, database)

    assert sim_db.database_root() == database


def test_a_folder_without_database_is_refused(tmp_path, monkeypatch):
    """마운트가 빠진 경로를 받으면 다른 빌드나 빈 배치로 물러서지 않고 멈춘다."""
    monkeypatch.setenv(sim_db.DATABASE_ENV, str(tmp_path))

    with pytest.raises(FileNotFoundError, match='Database'):
        sim_db.database_root()


def test_profile_names_a_database_dir():
    """펑션베이 프로파일이 `simulator.database_dir` 을 가진다 — 없으면 고정물을 못 읽는다."""
    from robot_control.backend_profiles import BACKEND_PROFILES

    assert BACKEND_PROFILES['panda_functionbay']['simulator'].get('database_dir')


def test_active_scene_reads_the_solver_config(tmp_path):
    root = make_database(str(tmp_path / 'db'), active='r2')

    assert sim_db.active_scene(root) == 'r2'


@pytest.mark.skipif(not os.path.isdir(os.path.join(REAL_DATABASE, 'Database')),
                    reason='simulator build is not mounted')
def test_the_real_build_parses():
    """실제 빌드 파일도 읽힌다 — 형식이 바뀌면 여기서 드러난다."""
    joints = sim_db.read_floating_joints(REAL_DATABASE, 't1')

    assert {'peg_hole_round_16', 'peg_tray_round_16', 'peg_round_16'} <= set(joints)
    assert joints['peg_hole_round_16'].static and not joints['peg_round_16'].static


# ── json 형식 (`MMR-Build_261120`~) ───────────────────────────────────────────

_SCENE_JSON = '''﻿{
  "Name": "t1",
  "Assembly": {
    "Joint": [
      {"BlockType": "Open_Loop", "DisplayName": "Fixed_1", "BlockName": "Fixed",
       "Variables": {"child": {"link": "panda_link0"}, "origin": {"xyz": "0 0 0", "rpy": "0 0 0"},
                     "parent": {"link": "ground"}}},
      {"BlockType": "Open_Loop", "DisplayName": "floating_1", "BlockName": "floating",
       "Variables": {"General": {"static": "true"}, "child": {"link": "peg_hole_round_16"},
                     "origin": {"xyz": "0.5 0 0.003", "rpy": "0 0 0"}}},
      {"BlockType": "Open_Loop", "DisplayName": "floating_2", "BlockName": "floating",
       "Variables": {"General": {"static": "false"}, "child": {"link": "peg_round_16"},
                     "origin": {"xyz": "0.5 -0.1 0.028001", "rpy": "0 0 0"}}}
    ],
    "Force": [
      {"BlockType": "JointDriver", "DisplayName": "Joints_1", "BlockName": "Joints",
       "Variables": {"Target": {"joints": "panda_joint1 finger_joint"},
                     "model": {"id": "Kp20000 Kp200"}}}
    ],
    "Operation": [
      {"BlockType": "JointReference", "DisplayName": "joints_ref_1",
       "Variables": {"Input": {"SignalChart": {"Chart_File_Name": "rdfp_ready_t1"}}}}
    ]
  }
}
'''.replace('\n', '\r\n')


def _json_database(tmp_path):
    db = tmp_path / 'MMR_Database'
    (db / 'Database' / 'ModelSystem').mkdir(parents=True)
    # 261120 시뮬레이터는 실행 중에 빈 VariableModel/ 을 만든다 — 그래도 json 으로 읽어야 한다.
    (db / 'Database' / 'VariableModel').mkdir()
    (db / 'Database' / 'ModelSystem' / 't1_ms.json').write_bytes(_SCENE_JSON.encode('utf-8'))
    controls = db / 'Database' / 'ConstantModel' / 'controls'
    controls.mkdir(parents=True)
    (controls / 'joint_parameters_01.json').write_text(json.dumps({'models': [
        {'id': 'Kp20000', 'pid': {'Kp_Nm_per_rad': 20000.0, 'Kd_Nms_per_rad': 2000.0}},
        {'id': 'Kp200', 'pid': {'Kp_Nm_per_rad': 200.0, 'Kd_Nms_per_rad': 20.0}}]}))
    return str(db)


def test_json_scene_reads_floating_gains_and_chart(tmp_path):
    db = _json_database(tmp_path)
    assert sim_db.uses_json(db, 't1')
    joints = sim_db.read_floating_joints(db, 't1')
    assert joints['peg_hole_round_16'].xyz == (0.5, 0.0, 0.003)
    assert joints['peg_hole_round_16'].static
    assert not joints['peg_round_16'].static
    assert sim_db.joint_gains(db, 't1') == {'panda_joint1': (20000.0, 2000.0),
                                            'finger_joint': (200.0, 20.0)}
    assert sim_db.chart_file_name(db, 't1') == 'rdfp_ready_t1'


def test_json_scene_write_changes_only_that_origin(tmp_path):
    db = _json_database(tmp_path)
    path = sim_db.scene_json_path(db, 't1')
    before = open(path, 'rb').read()
    joint = sim_db.read_floating_joints(db, 't1')['peg_round_16']
    sim_db.write_floating_origin(joint, (0.42, 0.05, 0.028001))
    after = open(path, 'rb').read()
    assert after.startswith(b'\xef\xbb\xbf') and b'\r\n' in after
    assert sim_db.read_floating_joints(db, 't1')['peg_round_16'].xyz == (0.42, 0.05, 0.028001)
    assert sim_db.read_floating_joints(db, 't1')['peg_hole_round_16'].xyz == (0.5, 0.0, 0.003)
    assert before.replace(b'"0.5 -0.1 0.028001"', b'"0.42 0.05 0.028001"') == after
