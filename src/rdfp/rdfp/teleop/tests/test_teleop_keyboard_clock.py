#!/usr/bin/env python3

"""`teleop_keyboard` 의 시계 — 명령 stamp 는 백엔드 시계를, 키보드 루프는 벽시계를 따른다.

2026-12-11 Isaac 실측: twist 를 벽시계로 찍으면 sim 시계로 도는 servo 가 명령을 낡았다고
보지 않아 키를 뗀 뒤에도 같은 설정값을 29 Hz 로 계속 냈다(유휴 8 초에 235건). sim 시계로
찍으면 halt 메시지 뒤 멈췄다.
"""

from __future__ import annotations

import ast
import inspect
import textwrap

import pytest

pytest.importorskip('rclpy', reason='requires ROS 2 runtime')

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402

from rdfp.teleop import teleop_keyboard  # noqa: E402
from rdfp.teleop.teleop_keyboard import TeleopKeyboard  # noqa: E402


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class _Probe(Node):
    """`_follow_backend_clock` 만 빌려 쓰는 실제 노드 (use_sim_time 은 rclpy 가 선언한다)."""

    _follow_backend_clock = TeleopKeyboard._follow_backend_clock

    def __init__(self, backend: str, **overrides) -> None:
        params = [rclpy.parameter.Parameter(k, value=v) for k, v in overrides.items()]
        super().__init__('teleop_clock_probe', parameter_overrides=params)
        self.backend = backend


@pytest.mark.parametrize('backend, expected', [
    ('panda_isaac', True),          # 프로파일 use_sim_time: true
    ('panda_functionbay', False),   # 벽시계 — 바꾸지 않는다
])
def test_the_node_clock_follows_the_backend_profile(ros, backend, expected) -> None:
    node = _Probe(backend)
    try:
        assert node.get_parameter('use_sim_time').value is False
        node._follow_backend_clock()
        assert node.get_parameter('use_sim_time').value is expected
    finally:
        node.destroy_node()


def test_an_explicit_use_sim_time_is_kept(ros) -> None:
    node = _Probe('panda_isaac', use_sim_time=True)
    try:
        node._follow_backend_clock()
        assert node.get_parameter('use_sim_time').value is True
    finally:
        node.destroy_node()


def _create_timer_calls() -> list:
    tree = ast.parse(textwrap.dedent(inspect.getsource(teleop_keyboard)))
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute) and n.func.attr == 'create_timer']


def test_every_timer_runs_on_the_loop_clock() -> None:
    """키보드 루프가 sim 시계를 따르면 sim 배속으로 느려지고 시뮬레이터를 멈추면 키도 멈춘다."""
    calls = _create_timer_calls()
    assert calls, 'no create_timer call found'
    for call in calls:
        assert any(k.arg == 'clock' for k in call.keywords), ast.unparse(call)
