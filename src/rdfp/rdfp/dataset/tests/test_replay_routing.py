"""``replay_routing`` — 시뮬레이터 재생의 토픽 배선 규칙. ROS 없이 돈다."""

from __future__ import annotations

import numpy as np
import pytest

from rdfp.dataset.replay_routing import (
    ARM_SOURCE_MEASURED, ARM_SOURCE_OFF, ARM_SOURCE_PLAN, ARM_SOURCE_PLAN_EXEC, arm_from_plan,
    arm_is_driven, joint_goal, replay_image_topic, to_bgr)


ARM = [f'panda_joint{i}' for i in range(1, 8)]


@pytest.mark.parametrize('topic, expected', [
    ('/camera_image_aligned/compressed', '/replay/camera_image_aligned'),
    ('/isaac/camera/image_raw', '/replay/isaac/camera/image_raw'),
    ('camera/image_raw', '/replay/camera/image_raw'),
    ('/compressed', '/replay/compressed'),
])
def test_replay_image_topic_moves_under_the_prefix_and_drops_the_transport(topic, expected):
    """녹화 토픽 이름 그대로 내면 라이브 카메라와 겹친다 — 접두사 아래로 옮긴다."""
    assert replay_image_topic(topic) == expected


def test_replay_image_topic_with_an_empty_prefix_keeps_the_base_name():
    assert replay_image_topic('/camera/image_raw', '') == '/camera/image_raw'
    assert replay_image_topic('/cam/compressed', 'sim/') == '/sim/cam'


def test_to_bgr_converts_every_supported_format():
    bgr = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    assert to_bgr(bgr, 'bgr8') is bgr
    np.testing.assert_array_equal(to_bgr(bgr[..., ::-1], 'rgb8'), bgr)
    alpha = np.full((2, 3, 1), 255, np.uint8)
    np.testing.assert_array_equal(to_bgr(np.concatenate([bgr, alpha], 2), 'bgra8'), bgr)
    np.testing.assert_array_equal(to_bgr(np.concatenate([bgr[..., ::-1], alpha], 2), 'rgba8'), bgr)
    gray = np.array([[1, 2], [3, 4]], np.uint8)
    out = to_bgr(gray, 'mono8')
    assert out.shape == (2, 2, 3) and (out[..., 0] == gray).all() and (out[..., 2] == gray).all()
    with pytest.raises(ValueError):
        to_bgr(bgr, 'yuv422')


def test_joint_goal_keeps_only_arm_joints_in_order():
    """손가락을 섞으면 계획이 실패한다 — 팔 관절만, 명령 순서로."""
    names = list(reversed(ARM)) + ['panda_finger_joint1']
    positions = [float(i) for i in range(8)]
    goal = joint_goal(names, positions, ARM)
    assert list(goal) == ARM
    assert goal['panda_joint7'] == 0.0 and goal['panda_joint1'] == 6.0


def test_joint_goal_is_none_when_an_arm_joint_is_missing():
    assert joint_goal(ARM[:6], [0.0] * 6, ARM) is None
    assert joint_goal(ARM, [0.0] * 6, ARM) is None   # 길이 불일치


def test_arm_is_driven_by_source():
    """팔을 모는 동안에는 servo 를 켜지 않는다 — 그 판정이다."""
    assert arm_is_driven(ARM_SOURCE_MEASURED, ['/joint_states', '/gripper_cmds']) is True
    assert arm_is_driven(ARM_SOURCE_MEASURED, ['/ee_pose']) is False
    # 관절-계획은 토픽이 아니라 DB 의 실행 궤적에서 온다.
    assert arm_is_driven(ARM_SOURCE_PLAN, []) is True
    assert arm_is_driven(ARM_SOURCE_PLAN_EXEC, []) is True
    assert arm_is_driven(ARM_SOURCE_OFF, ['/joint_states']) is False
    with pytest.raises(ValueError):
        arm_is_driven('target', [])


def test_arm_from_plan_covers_both_plan_sources():
    """토픽 없이도 재생이 시작되는 두 방식이다."""
    assert arm_from_plan(ARM_SOURCE_PLAN) and arm_from_plan(ARM_SOURCE_PLAN_EXEC)
    assert not arm_from_plan(ARM_SOURCE_MEASURED) and not arm_from_plan(ARM_SOURCE_OFF)
