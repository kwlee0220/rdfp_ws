#!/usr/bin/env python3

"""실행 시작 알림(`on_execution_start`) — 비동기 이동이 계획을 끝내고 실행을 시작하는 순간.

트윈은 이 알림으로 진행률 · 409 의 예상 잔여 시간 · 결과의 실제 소요 시간을 계산한다(트윈 설계서
6.3 · 6.6 · 6.7). 알림이 빠진 경로가 하나라도 있으면 에러 없이 그 경로에서만 값이 비므로, 배선은
소스 구조로 막고 스트리머는 실제로 돌려 본다.
"""

from __future__ import annotations

from typing import Any

import ast
import inspect
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from builtin_interfaces.msg import Duration  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

from robot_control.moveit import (  # noqa: E402
    move_group_client, move_group_jgpc_client, move_group_jtc_client, trajectory_streamer
)
from robot_control.moveit.execution_start import ExecutionStart, notify_execution_start  # noqa: E402

_ASYNC = ('move_to_named_target_async', 'move_to_joints_async', 'follow_trajectory_async')


class _Logger:
    def __init__(self) -> None:
        self.warnings: list[str] = []

    def info(self, msg: str) -> None:
        pass

    def warning(self, msg: str) -> None:
        self.warnings.append(msg)

    def error(self, msg: str) -> None:
        pass


# ---------- 알림 헬퍼 ----------------------------------------------------------

def test_notify_passes_id_and_duration() -> None:
    got: list[ExecutionStart] = []
    node = SimpleNamespace(get_logger=_Logger)
    notify_execution_start(got.append, node, operation_id='op-1', duration_sec=2.5)
    assert got == [ExecutionStart('op-1', 2.5)]


def test_a_failing_callback_never_breaks_the_motion() -> None:
    """알림은 부가 기능이다 — 콜백이 터져도 실행 경로는 그대로 가야 한다."""
    logger = _Logger()
    node = SimpleNamespace(get_logger=lambda: logger)

    def _boom(info: ExecutionStart) -> None:
        raise RuntimeError('boom')

    notify_execution_start(_boom, node, operation_id='', duration_sec=1.0)
    assert logger.warnings and 'boom' in logger.warnings[0]


def test_no_callback_is_a_no_op() -> None:
    notify_execution_start(None, SimpleNamespace(), operation_id='x', duration_sec=1.0)


# ---------- 배선 — 소스 구조 ----------------------------------------------------

def _class(module, name: str) -> ast.ClassDef:
    for node in ast.walk(ast.parse(inspect.getsource(module))):
        if isinstance(node, ast.ClassDef) and node.name == name:
            return node
    raise AssertionError(f'{name} not found')


def _methods(cls: ast.ClassDef) -> dict[str, ast.FunctionDef]:
    return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def _calls(func: ast.AST, attr: str) -> list[ast.Call]:
    return [n for n in ast.walk(func) if isinstance(n, ast.Call)
            and (getattr(n.func, 'attr', None) == attr or getattr(n.func, 'id', None) == attr)]


def _params(func: ast.FunctionDef) -> set[str]:
    return {a.arg for a in func.args.args + func.args.kwonlyargs}


@pytest.mark.parametrize('module, cls', [(move_group_client, 'MoveGroupClient'),
                                         (move_group_jtc_client, 'MoveGroupJtcClient'),
                                         (move_group_jgpc_client, 'MoveGroupJgpcClient')])
def test_every_async_move_accepts_the_callback(module, cls) -> None:
    methods = _methods(_class(module, cls))
    for name in _ASYNC:
        assert 'on_execution_start' in _params(methods[name]), f'{cls}.{name}'


def test_jtc_notifies_wherever_it_begins_a_motion() -> None:
    """R1 을 내는 곳(`_begin_motion`)이 곧 실행 시작이다 — 그 자리마다 알림이 있어야 한다."""
    for name, func in _methods(_class(move_group_jtc_client, 'MoveGroupJtcClient')).items():
        if name in ('_begin_motion', 'execute_trajectory', 'execute_trajectory_async'):
            continue      # 동기 실행과 R1 헬퍼 자체는 대상이 아니다
        if _calls(func, '_begin_motion'):
            assert _calls(func, 'notify_execution_start'), name


def test_jgpc_streams_always_forward_the_callback() -> None:
    """스트리밍 비동기 경로 셋이 모두 `stream_async(on_start=...)` 로 넘겨야 한다."""
    cls = _class(move_group_jgpc_client, 'MoveGroupJgpcClient')
    calls = _calls(cls, 'stream_async')
    assert len(calls) == 3
    for call in calls:
        assert 'on_start' in {k.arg for k in call.keywords}


def test_jgpc_public_wrappers_forward_the_callback() -> None:
    methods = _methods(_class(move_group_jgpc_client, 'MoveGroupJgpcClient'))
    for name in ('move_to_named_target_async', 'move_to_joints_async'):
        inner = _calls(methods[name], f'{name[:-len("_async")]}_streamed_async')
        assert inner and 'on_execution_start' in {k.arg for k in inner[0].keywords}, name


# ---------- 스트리머 — 실제로 돌린다 ---------------------------------------------

@pytest.fixture
def node():
    """전용 context 의 실제 노드 — 스트리머가 `rclpy.node.Node` 인지 확인한다."""
    import rclpy

    context = rclpy.Context()
    rclpy.init(context=context)
    n = rclpy.create_node('test_execution_start', context=context)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown(context=context)


def _trajectory(seconds: float) -> JointTrajectory:
    jt = JointTrajectory()
    jt.joint_names = ['j1']
    for t in (0.0, seconds):
        p = JointTrajectoryPoint(positions=[t])
        p.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        jt.points.append(p)
    return jt


@pytest.mark.parametrize('time_scaling', [1.0, 2.0])
def test_streamer_reports_the_playback_length_before_the_first_command(node, time_scaling) -> None:
    """재생 배율까지 반영한 실제 재생 시간이고, 첫 명령보다 먼저 온다."""
    streamer = trajectory_streamer.TrajectoryStreamer(node, joint_names=['j1'])
    sent: list[Any] = []
    real_publish = streamer._publisher.publish
    streamer._publisher.publish = lambda msg: (sent.append(msg), real_publish(msg))
    seen: list[tuple[ExecutionStart, int]] = []
    published = streamer.stream(_trajectory(0.04), time_scaling=time_scaling,
                                on_start=lambda info: seen.append((info, len(sent))))

    assert published == len(sent) > 0
    assert len(seen) == 1
    info, sent_before = seen[0]
    assert sent_before == 0
    assert info.duration_sec == pytest.approx(0.04 * time_scaling)
    assert info.operation_id                       # R1 의 식별자와 같다
