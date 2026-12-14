"""servo 설정값 기록(teleop 레이블 통일 P1a)의 배선이 끊기지 않았는가.

어긋남은 전부 **조용하다** — servo 가 전용 토픽으로 내는데 relay 가 다른 이름을 구독하면 teleop 이
무반응이 되고, 기록 토픽 이름이 녹화 목록 · export 와 갈리면 rosbag2 가 건너뛰어 레이블이 없다.
"""

from __future__ import annotations

import os
from types import SimpleNamespace

import pytest

from robot_control import backend_profiles as bp

pytest.importorskip('launch_ros', reason='requires ROS 2 runtime (launch_ros)')

from robot_control.tests.test_backend_profile_contents import _load_launch_module  # noqa: E402

_PKG = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_WS = os.path.dirname(os.path.dirname(_PKG))


def _executable(node) -> str:
    return str(node._Node__node_executable)


def _remaps(node) -> dict:
    return {_texts(a): _texts(b) for a, b in (node._Node__remappings or [])}


def _texts(value) -> str:
    """launch 파라미터 값(문자열이거나 치환자 목록)을 비교용 문자열로."""
    if isinstance(value, (list, tuple)):
        return ''.join(getattr(v, 'text', str(v)) for v in value)
    return getattr(value, 'text', str(value))


def _value(value):
    """launch 가 정규화한 파라미터 값을 파이썬 값으로.

    스칼라는 치환자 튜플(텍스트는 YAML)이고, 문자열 목록은 원소마다 치환자 목록인 튜플이다.
    """
    import yaml

    if isinstance(value, tuple) and value and all(isinstance(v, list) for v in value):
        return [yaml.safe_load(_texts(v)) for v in value]
    return yaml.safe_load(_texts(value))


def _params(node) -> dict:
    merged: dict = {}
    for entry in node._Node__parameters or []:
        if isinstance(entry, dict):
            for k, v in entry.items():
                merged[_texts(k)] = v
    return merged


def test_topic_constants_match_the_nodes():
    pytest.importorskip('moveit_msgs', reason='requires MoveIt runtime')
    from robot_control.moveit.joint_command_sink import DEFAULT_JTC_TOPIC
    from robot_control.moveit.servo_setpoint_recorder import SERVO_SETPOINT_TOPIC

    isaac = _load_launch_module('panda_isaac')
    fb = _load_launch_module('panda_functionbay')
    assert isaac.JTC_COMMAND_TOPIC == DEFAULT_JTC_TOPIC
    assert isaac.SERVO_SETPOINT_TOPIC == SERVO_SETPOINT_TOPIC
    assert fb.SERVO_SETPOINT_TOPIC == SERVO_SETPOINT_TOPIC


def test_isaac_servo_does_not_write_the_controller_topic_directly():
    """JTC 입력은 재생 GUI · 추론기도 쓴다 — servo 가 거기 직접 쓰면 기록이 비-servo 명령과 섞인다."""
    p = bp.BACKEND_PROFILES['panda_isaac']
    isaac = _load_launch_module('panda_isaac')
    assert p['servo']['command_out_topic'] != isaac.JTC_COMMAND_TOPIC
    assert isaac.SERVO_COMMAND_TOPIC == p['servo']['command_out_topic']
    servo = isaac._servo_params_with_scale()['moveit_servo']
    assert servo['command_out_topic'] == p['servo']['command_out_topic']


def test_isaac_relay_bridges_the_servo_topic_to_the_controller():
    isaac = _load_launch_module('panda_isaac')
    moveit_config = SimpleNamespace(robot_description={}, robot_description_semantic={},
                                    robot_description_kinematics={}, joint_limits={})
    nodes = isaac.create_servo_nodes(moveit_config, {'use_sim_time': 'true'})
    [recorder] = [n for n in nodes if _executable(n) == 'servo_setpoint_recorder']

    remaps = _remaps(recorder)
    assert remaps['servo_trajectory'] == isaac.SERVO_COMMAND_TOPIC
    assert remaps['controller_trajectory'] == isaac.JTC_COMMAND_TOPIC
    assert remaps['servo_setpoints'] == isaac.SERVO_SETPOINT_TOPIC
    params = _params(recorder)
    assert _value(params['input_type']) == 'joint_trajectory'
    # sim 시계를 안 넘기면 벽시계로 찍혀 적재가 전량 조용히 버린다.
    assert 'use_sim_time' in params
    # servo 와 같은 조건으로 뜬다 — servo 만 뜨고 relay 가 없으면 teleop 이 멈춘다.
    servo = [n for n in nodes if _executable(n) == 'servo_node_main'][0]
    assert recorder.condition is not None and servo.condition is not None


def test_functionbay_recorder_taps_the_bridge_input_with_the_same_joint_order():
    fb = _load_launch_module('panda_functionbay')
    recorder = fb.create_servo_setpoint_recorder_node()
    bridge = fb.create_servo_bridge_node()

    assert _remaps(recorder)['servo_commands'] == _remaps(bridge)['commands']
    assert _remaps(recorder)['servo_setpoints'] == fb.SERVO_SETPOINT_TOPIC
    params = _params(recorder)
    assert _value(params['input_type']) == 'float64_multi_array'
    names = _value(params['joint_names'])
    assert names == _value(_params(bridge)['joint_names'])
    assert names == bp.BACKEND_PROFILES['panda_functionbay']['arm_command_joint_names']


def test_the_recording_list_carries_the_setpoints():
    path = os.path.join(_WS, 'config', 'recording_topics.list')
    if not os.path.isfile(path):
        pytest.skip('워크스페이스 루트의 녹화 목록이 없다(설치 트리)')
    with open(path, encoding='utf-8') as f:
        topics = {line.strip() for line in f if line.strip() and not line.startswith('#')}
    assert '/servo_setpoints' in topics
