"""`topic_adapter` — 합본 관절 토픽 나누기 · 합치기와 그리퍼 이름 바로잡기."""

from __future__ import annotations

import math

import pytest

from robot_control.functionbay.topic_adapter import (
    array_command, command_names, invert, parse_label_map, split_state)

ARM = [f'panda_joint{i}' for i in range(1, 8)]
GRIPPER = ['finger_joint', 'left_inner_knuckle_joint', 'left_inner_finger_joint',
           'right_outer_knuckle_joint', 'right_inner_knuckle_joint', 'right_inner_finger_joint']
# 시뮬레이터가 내는 순서(2026-12-07 `MMR-Build_261120` t1 실측)
NATIVE = ARM + GRIPPER
# 프로파일의 label_map — 시뮬레이터 이름 → 실제 관절
LABEL_MAP = parse_label_map([
    'right_outer_knuckle_joint=right_inner_knuckle_joint',
    'right_inner_knuckle_joint=right_inner_finger_joint',
    'right_inner_finger_joint=right_outer_knuckle_joint'])


def test_closed_gripper_report_is_relabelled_to_actual_joints():
    # 실측: 칸 순서로 닫았을 때(실제로 닫힌 상태) 시뮬레이터가 낸 값.
    # 실제 관절의 URDF 한계는 r_out_knuckle [-0.88, 0] · r_in_knuckle [-0.88, 0] · r_in_finger [0, 0.88].
    native_pos = [0.0] * 7 + [0.725, 0.725, -0.725, -0.725, 0.725, -0.725]
    parts = split_state(NATIVE, native_pos, [], [], {'gripper': GRIPPER}, LABEL_MAP)
    names, pos, vel, eff = parts['gripper']
    assert names == GRIPPER
    actual = dict(zip(names, pos))
    assert actual['right_outer_knuckle_joint'] == -0.725
    assert actual['right_inner_knuckle_joint'] == -0.725
    assert actual['right_inner_finger_joint'] == 0.725
    assert vel == [] and eff == []


def test_command_names_route_actual_joints_to_native_slots():
    # 실제 관절로 닫기(규약 부호 +,+,−,−,−,+)를 보내면 시뮬레이터 이름은 칸 순서 쪽이어야 한다.
    names = command_names(GRIPPER, LABEL_MAP)
    sent = dict(zip(names, [0.725, 0.725, -0.725, -0.725, -0.725, 0.725]))
    # 실측에서 깨끗하게 닫힌 명령: r_out=-0.725, r_in_knuckle=+0.725, r_in_finger=-0.725 (시뮬레이터 이름)
    assert sent == {'finger_joint': 0.725, 'left_inner_knuckle_joint': 0.725,
                    'left_inner_finger_joint': -0.725, 'right_outer_knuckle_joint': -0.725,
                    'right_inner_knuckle_joint': 0.725, 'right_inner_finger_joint': -0.725}


def test_report_and_command_maps_are_inverse():
    assert invert(invert(LABEL_MAP)) == LABEL_MAP
    assert command_names(ARM, LABEL_MAP) == ARM


def test_arm_split_keeps_order_and_fields():
    pos = [float(i) for i in range(13)]
    parts = split_state(NATIVE, pos, pos, pos, {'arm': ARM}, {})
    names, p, v, e = parts['arm']
    assert names == ARM and p == pos[:7] and v == pos[:7] and e == pos[:7]


def test_group_with_missing_joint_is_not_emitted():
    parts = split_state(ARM, [0.0] * 7, [], [], {'arm': ARM, 'gripper': GRIPPER}, LABEL_MAP)
    assert 'arm' in parts and 'gripper' not in parts


@pytest.mark.parametrize('entries', [
    ['a=b'],                       # 순열이 아니다
    ['a=b', 'b=a', 'a=a'],         # 같은 키 두 번
    ['a'],                         # '=' 없음
])
def test_bad_label_map_is_rejected(entries):
    with pytest.raises(ValueError):
        parse_label_map(entries)


def test_empty_label_map_entries_are_ignored():
    assert parse_label_map(['', '  ']) == {}


def test_array_command_rejects_wrong_length_and_nan():
    assert array_command([0.0] * 5, GRIPPER) is None
    assert array_command([0.0] * 5 + [math.nan], GRIPPER) is None
    assert array_command([0.1] * 6, GRIPPER) == (GRIPPER, [0.1] * 6)
