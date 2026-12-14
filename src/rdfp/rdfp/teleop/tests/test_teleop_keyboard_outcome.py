#!/usr/bin/env python3

"""`teleop_keyboard` 의 에피소드 종료 키 — 성패와 시연 출처.

`]` 는 '판정 없음', `S`/`F` 는 성패를 함께 남긴다. 어느 키든 **시연 출처를 노드가
스스로 싣는다** — 그래야 같은 수집 스택에 트윈이 붙어 있어도 teleop 에피소드가 트윈으로
읽히지 않는다(teleop_레이블_통일_검토_초안.md §4.4).
"""

from __future__ import annotations

import json

import pytest

pytest.importorskip('rclpy', reason='requires ROS 2 runtime')

from rdfp.teleop.teleop_keyboard import KeyMapping, TeleopKeyboard   # noqa: E402


class _Logger:
    def __init__(self) -> None:
        self.lines: list = []

    def info(self, m, *_a, **_k):
        self.lines.append(m)

    warning = error = info


class _SessionClient:
    def __init__(self) -> None:
        self.stops: list = []

    def stop_episode_async(self, outcome='', metadata='', done_callback=None):
        self.stops.append((outcome, metadata))
        if done_callback is not None:
            done_callback(True, '')


def _node(session_available: bool = True) -> TeleopKeyboard:
    """키 처리에 필요한 상태만 갖춘 인스턴스 — 생성자(ROS 연결)를 건너뛴다."""
    node = TeleopKeyboard.__new__(TeleopKeyboard)
    node.keys = KeyMapping()
    node.task_keys = {}
    km = node.keys
    node._session_keys = {km.episode_end, km.episode_success, km.episode_failure}
    node._session_available = session_available
    node._session_client = _SessionClient()
    logger = _Logger()
    node.get_logger = lambda: logger
    return node


@pytest.mark.parametrize('key, outcome', [(']', ''), ('S', 'success'), ('F', 'failure')])
def test_episode_end_keys_send_outcome_and_source(key, outcome):
    node = _node()
    assert node._handle_oneshot_key(key) is True
    [(sent_outcome, metadata)] = node._session_client.stops
    assert sent_outcome == outcome
    assert json.loads(metadata) == {'demonstration_source': 'teleop_keyboard'}


def test_outcome_keys_need_shift():
    """소문자는 종료 키가 아니다 — 'f' 는 roll 이다."""
    km = KeyMapping()
    assert (km.episode_success, km.episode_failure) == ('S', 'F')
    motion = {km.forward, km.back, km.left, km.right, km.up, km.down, km.yaw_left, km.yaw_right,
              km.pitch_up, km.pitch_down, km.roll_left, km.roll_right}
    assert not {km.episode_success, km.episode_failure} & motion


def test_outcome_keys_are_ignored_without_session_control():
    node = _node(session_available=False)
    assert node._handle_oneshot_key('S') is True
    assert node._session_client.stops == []
    assert any('session_control not available' in line for line in node.get_logger().lines)


class _OrderedSessionClient(_SessionClient):
    """호출 순서를 남긴다 — 에피소드 종료가 세션 종료보다 먼저 가야 한다."""

    def __init__(self, episode_ok: bool = True) -> None:
        super().__init__()
        self.calls: list = []
        self._episode_ok = episode_ok

    def stop_episode_async(self, outcome='', metadata='', done_callback=None):
        self.calls.append(('stop_episode', outcome, metadata))
        if done_callback is not None:
            done_callback(self._episode_ok, '' if self._episode_ok else 'rejected')

    def stop_session_async(self, done_callback=None):
        self.calls.append(('stop_session',))
        if done_callback is not None:
            done_callback(True, '')


def _session_node(state: str, episode_ok: bool = True) -> TeleopKeyboard:
    node = _node()
    node._session_keys |= {node.keys.session_stop, node.keys.session_stop_alt}
    node._session_client = _OrderedSessionClient(episode_ok)
    node._session_state = state
    return node


@pytest.mark.parametrize('key', ['>', '.'])
def test_session_stop_inside_an_episode_closes_the_episode_with_source_first(key):
    """`>` 를 에피소드 중에 누르면 출처를 실은 `stop_episode` 가 먼저 간다 (2026-12-11 실측의 구멍)."""
    node = _session_node('IN_EPISODE')
    assert node._handle_oneshot_key(key) is True
    calls = node._session_client.calls
    assert [c[0] for c in calls] == ['stop_episode', 'stop_session']
    assert calls[0][1] == ''   # 판정 없음
    assert json.loads(calls[0][2])['demonstration_source'] == 'teleop_keyboard'


def test_session_stop_outside_an_episode_only_closes_the_session():
    node = _session_node('IN_SESSION')
    node._handle_oneshot_key('>')
    assert node._session_client.calls == [('stop_session',)]


def test_session_still_closes_when_the_episode_stop_fails():
    """에피소드 종료가 거부돼도 세션은 닫는다 — 사용자가 누른 것은 세션 종료다."""
    node = _session_node('IN_EPISODE', episode_ok=False)
    node._handle_oneshot_key('>')
    assert [c[0] for c in node._session_client.calls] == ['stop_episode', 'stop_session']
