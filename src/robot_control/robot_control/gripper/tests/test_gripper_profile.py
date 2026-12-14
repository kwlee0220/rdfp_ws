#!/usr/bin/env python3

"""그리퍼 명령 규약 — **조용히 틀릴 수 있는 것만** 고정한다.

`/input/gripper_joint` 는 이름 없는 `Float64MultiArray` 라 배열 순서·단위·packing 이
곧 계약인데, 그 계약이 **씬마다 다르다**. 틀려도 에러가 아니라 "그리퍼가 거의 안
움직인다"로 나타난다 — 라디안을 도로 읽는 씬에 라디안을 보내면 `π/180 = 1.745%` 만
움직인다 (2026-09-10 실측).
"""

from __future__ import annotations

import json
import math
import os

import pytest

from robot_control.gripper.profile import (
    describe, gripper_profile_path, load_gripper_profile,
    load_gripper_profile_file)


# **활성 씬을 읽으면 안 된다.** 규약 시험이 확인하는 것은 *파일의 규약*이고, 어느 씬을
# 띄웠는지는 `config/backends/panda_functionbay.yaml` 의 운영 선택이다. 예전에는 이 fixture 가
# `load_gripper_profile('panda_functionbay')` 였고, 그래서 2026-09-29 에 씬을 t1 로 바꾸자
# **규약이 멀쩡한데 시험 7건이 깨졌다**(도 ↔ 라디안, pvf ↔ position, 2축 ↔ 6축).
_CONFIG_DIR = os.path.dirname(gripper_profile_path('panda_functionbay') or '')


def _convention(name: str):
    return load_gripper_profile_file(os.path.join(_CONFIG_DIR, f'functionbay_gripper_{name}.json'))


@pytest.fixture(scope='module')
def profile():
    """r2(RecurDyn) 규약 — 2축 · 도 · 관절당 (위치, 속도, 힘)."""
    return _convention('recurdyn')


@pytest.fixture(scope='module')
def crisp_profile():
    """t1(Crisp) 규약 — 6축 · 라디안 · 위치 나열."""
    return _convention('crisp')


def test_the_file_is_reachable():
    import os

    path = gripper_profile_path('panda_functionbay')
    assert path and os.path.isfile(path), path


def test_axis_count_matches_the_signs(profile):
    assert profile.axis_count == len(profile.axis_signs)


def test_the_active_scene_loads_whatever_the_yaml_declares():
    """**씬 무관 불변식** — 활성 프로파일이 읽히고 `solver` 대조를 통과한다.

    로더가 `config/backends/panda_functionbay.yaml` 의 `solver` 와 규약 파일의 `solver` 를
    맞춰 보므로(`_verify_solver`), 씬을 바꾸고 한쪽만 고치면 여기서 걸린다 —
    체크리스트 함정 15.
    """
    active = load_gripper_profile('panda_functionbay')

    assert active.axis_count == len(active.axis_signs)
    assert active.command_units in ('deg', 'rad')
    assert active.command_packing in ('pvf', 'position')


# ----- 단위 — 틀리면 1.7% 만 움직인다 -----------------------------------------

def test_degree_profile_converts_the_command(profile):
    """**핵심 회귀 시험.** r2 는 도로 받는다 — 라디안을 그대로 보내면 π/180 만 간다."""
    assert profile.command_units == 'deg', '이 시험은 r2(RecurDyn) 프로파일 전제다'

    first = profile.command(0.725)[0]

    assert first == pytest.approx(math.degrees(0.725), abs=1e-6)
    assert first > 40.0, f'라디안을 그대로 내보내고 있다 ({first})'


def test_report_is_read_as_radians_not_degrees(profile):
    """**보고는 어느 규약에서도 라디안이다** — 환산은 명령 방향뿐이다."""
    assert profile.scalar_from_report([0.725, -0.725]) == pytest.approx(0.725)


# ----- packing — 슬롯을 잘못 채우면 속도·힘 자리에 각도가 들어간다 -------------

def test_pvf_packing_puts_zero_in_velocity_and_force(profile):
    """관절당 `(위치, 속도, 힘)`. **힘 슬롯이 0 이 아니면 물체를 밀어붙인다.**"""
    assert profile.command_packing == 'pvf', '이 시험은 r2 프로파일 전제다'

    data = profile.command(0.3)

    assert len(data) == 3 * profile.axis_count
    assert data[1] == 0.0 and data[2] == 0.0
    assert data[4] == 0.0 and data[5] == 0.0
    assert data[0] == pytest.approx(-data[3])


def test_position_packing_is_plain(crisp_profile):
    """t1(Crisp) 쪽 — 6축을 라디안 그대로 나열한다. **실제 규약 파일로 본다.**"""
    assert crisp_profile.command_units == 'rad'
    assert crisp_profile.command_packing == 'position'
    assert crisp_profile.axis_count == 6

    data = crisp_profile.command(0.725)

    assert len(data) == 6
    assert data == [s * 0.725 for s in crisp_profile.axis_signs]


# ----- 거부 경로 — 조용히 진행하면 명령이 통째로 오해된다 ----------------------

def test_axis_count_mismatch_is_refused(profile, crisp_profile):
    """씬을 바꾸고 파일을 안 바꿨을 때 **가장 먼저 틀리는 값이 축 수**다.

    두 규약을 서로 엇갈리게 넣어 본다 — r2 에 6축 보고, t1 에 2축 보고.
    """
    with pytest.raises(ValueError, match='reports'):
        profile.verify_report([0.0] * crisp_profile.axis_count)
    with pytest.raises(ValueError, match='reports'):
        crisp_profile.verify_report([0.0] * profile.axis_count)

    profile.verify_report([0.0] * profile.axis_count)              # 맞으면 조용히 통과한다
    crisp_profile.verify_report([0.0] * crisp_profile.axis_count)


def test_unknown_unit_is_rejected(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text(json.dumps({'axis_signs': [1, -1], 'command_units': 'turns'}),
                    encoding='utf-8')

    with pytest.raises(ValueError, match='command_units'):
        load_gripper_profile_file(str(path))


def test_unknown_packing_is_rejected(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text(json.dumps({'axis_signs': [1, -1], 'command_packing': 'interleaved'}),
                    encoding='utf-8')

    with pytest.raises(ValueError, match='command_packing'):
        load_gripper_profile_file(str(path))


def test_declared_count_must_match_the_signs(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text(json.dumps({'axis_signs': [1, -1], 'axis_count': 6}), encoding='utf-8')

    with pytest.raises(ValueError, match='axis_count'):
        load_gripper_profile_file(str(path))


def test_missing_file_is_not_an_empty_profile():
    """"규약이 필요 없는 백엔드"와 "아직 안 적은 백엔드"가 구별되어야 한다."""
    with pytest.raises(FileNotFoundError, match='gripper.profile_file'):
        load_gripper_profile('panda_mock')


def test_non_finite_command_is_refused(profile):
    """NaN 을 내보내면 **전 관절이 발산하고 되돌아오지 않는다** (2026-09-09 실측)."""
    with pytest.raises(ValueError, match='non-finite'):
        profile.command(float('nan'))


# ----- 출처 — 어느 씬 값인지 사람이 대조할 수 있어야 한다 ---------------------

def test_provenance_is_recorded(profile):
    assert profile.solver, '어느 솔버 씬인지 적혀 있어야 한다'
    assert profile.scene, '어느 씬인지 적혀 있어야 한다'


def test_describe_shows_the_convention():
    """`describe()` 는 **활성 씬**을 설명한다 — 규약 파일 fixture 가 아니라 그쪽과 대조한다."""
    active = load_gripper_profile('panda_functionbay')
    text = describe('panda_functionbay')

    assert active.command_units in text
    assert active.command_packing in text
    assert active.solver in text


# ── 합본 관절 토픽의 그리퍼 이름 (`fb_topic_adapter` 에 launch 가 넘긴다) ─────────────

def test_crisp_names_match_the_adapter_default_order(crisp_profile):
    """t1 이름 순서는 어댑터 기본값과 같아야 한다 — 그 순서로 261125 인수가 통과했다.

    `axis_signs` 가 이 순서에 붙어 있으므로 순서가 바뀌면 손가락이 반대로 움직인다.
    """
    pytest.importorskip('rclpy')
    from robot_control.functionbay import topic_adapter_node

    assert crisp_profile.native_joint_names == topic_adapter_node._GRIPPER


def test_label_map_stays_within_its_own_scene(profile, crisp_profile):
    """이름표 보정은 씬 규약 파일마다 따로 있고, 출하 규약에는 지금 하나도 없다.

    예전에는 백엔드 공통 블록에 있어 `sim_scene: r2` 로 바꾸면 r2 의 `right_inner_knuckle_joint`
    까지 `right_inner_finger_joint` 로 바꿔 그리퍼 보고가 사라졌을 것이다. t1 의 보정은
    `MMR-Build_261209` 에서 벤더가 이름표를 고쳐 지웠다 — 남아 있으면 오른쪽 세 관절이 거꾸로
    뒤섞인다(이름대로 닫으면 effort ±145 포화).
    """
    assert crisp_profile.native_label_map == []
    assert profile.native_label_map == []
    assert profile.native_joint_names == ['left_inner_knuckle_joint', 'right_inner_knuckle_joint']


def _write(tmp_path, **extra):
    raw = {'axis_signs': [1.0, -1.0], 'targets': {'open': 0.0}}
    raw.update(extra)
    path = tmp_path / 'g.json'
    path.write_text(json.dumps(raw))
    return str(path)


def test_native_names_must_match_the_axis_count(tmp_path):
    with pytest.raises(ValueError, match='axis_count'):
        load_gripper_profile_file(_write(tmp_path, native_joint_names=['a']))


def test_label_map_with_a_foreign_name_is_refused(tmp_path):
    with pytest.raises(ValueError, match='right_outer'):
        load_gripper_profile_file(_write(
            tmp_path, native_joint_names=['a', 'b'],
            native_label_map=['a=b', 'b=a', 'right_outer_knuckle_joint=a']))


def test_label_map_needs_the_names(tmp_path):
    with pytest.raises(ValueError, match='native_joint_names'):
        load_gripper_profile_file(_write(tmp_path, native_label_map=['a=b', 'b=a']))


def test_names_are_optional(tmp_path):
    loaded = load_gripper_profile_file(_write(tmp_path))
    assert loaded.native_joint_names is None and loaded.native_label_map == []
