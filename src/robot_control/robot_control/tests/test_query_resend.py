"""조회 서비스 다시 보내기(`call_query_with_resend` · `_async`) 시험.

새 클라이언트의 첫 응답이 DDS 발견 경합으로 사라지는 경우를 가짜 클라이언트로 흉내 낸다 —
첫 요청의 Future 는 끝나지 않고, 다시 보낸 요청은 응답한다.
"""
from __future__ import annotations

from typing import Any, Optional

import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from rcl_interfaces.srv import GetParameters  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.task import Future  # noqa: E402

from robot_control.ros2_utils import (  # noqa: E402
    call_query_with_resend, call_query_with_resend_async
)


class _LossyClient:
    """처음 ``lost`` 번의 요청은 응답하지 않고, 그 뒤 요청은 ``reply`` 로 바로 끝내는 가짜 클라이언트."""

    def __init__(self, lost: int, reply: Any = 'reply') -> None:
        self.lost = lost
        self.reply = reply
        self.futures: list[Future] = []
        self.removed: list[Future] = []

    def call_async(self, request: Any) -> Future:
        future = Future()
        self.futures.append(future)
        if len(self.futures) > self.lost:
            future.set_result(self.reply)
        return future

    def remove_pending_request(self, future: Future) -> None:
        self.removed.append(future)


@pytest.fixture
def default_node():
    """기본 context 의 노드 — ``externally_spun=False`` 경로가 전역 executor 로 spin 한다."""
    owns = not rclpy.ok()
    if owns:
        rclpy.init()
    node = rclpy.create_node('test_query_resend')
    try:
        yield node
    finally:
        node.destroy_node()
        if owns:
            rclpy.try_shutdown()


@pytest.fixture
def spun_node():
    """전용 context 의 노드를 다른 스레드에서 spin 한다 — 재생 GUI · 트윈과 같은 배치다."""
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('test_query_resend_spun', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield node
    finally:
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown(context=context)
        thread.join(timeout=2.0)


def test_resends_when_the_first_response_is_lost_spinning_itself(default_node):
    client = _LossyClient(lost=1)
    started = time.monotonic()
    assert call_query_with_resend(default_node, client, object(), 5.0, 'probe',
                                  resend_interval_sec=0.1) == 'reply'
    assert len(client.futures) == 2
    assert time.monotonic() - started < 1.0
    assert client.removed == [client.futures[0]]          # 끝나지 않은 첫 요청은 걷어 낸다


def test_resends_when_the_first_response_is_lost_externally_spun(spun_node):
    client = _LossyClient(lost=2)
    assert call_query_with_resend(spun_node, client, object(), 5.0, 'probe',
                                  externally_spun=True, resend_interval_sec=0.1) == 'reply'
    assert len(client.futures) == 3
    assert client.removed == client.futures[:2]


def test_a_late_answer_to_an_earlier_request_is_used(spun_node):
    """다시 보낸 뒤에 첫 요청의 응답이 늦게 와도 그것을 쓴다 — 응답은 같은 조회의 답이다."""
    client = _LossyClient(lost=10)
    threading.Timer(0.25, lambda: client.futures[0].set_result('late')).start()
    assert call_query_with_resend(spun_node, client, object(), 5.0, 'probe',
                                  externally_spun=True, resend_interval_sec=0.1) == 'late'
    assert 2 <= len(client.futures) <= 4


def test_times_out_when_no_request_is_answered(spun_node):
    client = _LossyClient(lost=1000)
    started = time.monotonic()
    with pytest.raises(TimeoutError, match='probe'):
        call_query_with_resend(spun_node, client, object(), 0.5, 'probe',
                               externally_spun=True, resend_interval_sec=0.1)
    assert 0.45 < time.monotonic() - started < 1.5
    assert 4 <= len(client.futures) <= 6
    assert client.removed == client.futures


def test_a_failed_response_is_logged_and_returns_none(spun_node):
    """서비스가 예외로 끝나면 ``await_future_spin`` 처럼 ``None`` 이다(다시 보내지 않는다)."""
    class _Failing(_LossyClient):
        def call_async(self, request: Any) -> Future:
            future = Future()
            self.futures.append(future)
            future.set_exception(RuntimeError('boom'))
            return future

    failing = _Failing(lost=0)
    assert call_query_with_resend(spun_node, failing, object(), 2.0, 'probe',
                                  externally_spun=True, resend_interval_sec=0.1) is None
    assert len(failing.futures) == 1


def _wait(future: Future, timeout: float = 5.0) -> None:
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)


def test_async_resends_and_stops_its_timer(spun_node):
    client = _LossyClient(lost=1)
    result = call_query_with_resend_async(spun_node, client, object(), 5.0, 'probe',
                                          resend_interval_sec=0.1)
    _wait(result)
    assert result.done() and result.result() == 'reply'
    assert len(client.futures) == 2
    time.sleep(0.35)
    assert len(client.futures) == 2                       # 타이머가 멈췄다 — 더 보내지 않는다
    assert client.removed == [client.futures[0]]


def test_async_times_out(spun_node):
    client = _LossyClient(lost=1000)
    result = call_query_with_resend_async(spun_node, client, object(), 0.4, 'probe',
                                          resend_interval_sec=0.1)
    _wait(result)
    assert isinstance(result.exception(), TimeoutError)
    sent = len(client.futures)
    time.sleep(0.3)
    assert len(client.futures) == sent


def test_against_a_real_service(spun_node):
    """실제 서비스 왕복 — 응답을 잃지 않으면 요청 한 번으로 끝난다."""
    context = rclpy.Context()
    rclpy.init(context=context)
    server_node = rclpy.create_node('test_query_resend_server', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(server_node)
    calls: list[Any] = []

    def _handle(request: GetParameters.Request, response: GetParameters.Response):
        calls.append(list(request.names))
        return response

    server_node.create_service(GetParameters, '/test_query_resend/get_parameters', _handle)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = spun_node.create_client(GetParameters, '/test_query_resend/get_parameters')
    try:
        assert client.wait_for_service(timeout_sec=10.0)
        request = GetParameters.Request()
        request.names = ['x']
        response: Optional[GetParameters.Response] = call_query_with_resend(
            spun_node, client, request, 10.0, 'probe', externally_spun=True)
        assert isinstance(response, GetParameters.Response)
        assert calls and calls[0] == ['x']
    finally:
        spun_node.destroy_client(client)
        executor.shutdown(timeout_sec=2.0)
        server_node.destroy_node()
        rclpy.shutdown(context=context)
        thread.join(timeout=2.0)


def test_a_busy_node_still_gets_its_answer_spinning_itself(default_node):
    """고빈도 콜백이 늘 준비돼 있어도 응답을 처리한다.

    ``spin_once`` 를 짧게 되풀이하던 첫 구현은 매번 준비된 콜백 하나만 처리해, 50 Hz
    ``/joint_states`` 를 구독하는 MoveGroup 클라이언트 노드에서 응답이 굶어 mock 스택 40회 중
    19회 시간 초과했다. 여기서는 1 kHz 타이머로 바쁜 노드를 만든다 — **이 시험은 그 첫 구현을
    확실히 잡지는 못한다**(옛 구현도 통과했다). 굶주림은 고빈도 구독과 응답의 도착 순서에
    걸려 있어 시험에서 결정적으로 만들기 어렵다. 바쁜 노드에서도 응답을 받는다는 바닥선만 본다.
    """
    context = rclpy.Context()
    rclpy.init(context=context)
    server_node = rclpy.create_node('test_query_resend_busy_server', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(server_node)
    server_node.create_service(GetParameters, '/test_query_resend_busy/get_parameters',
                               lambda _req, resp: resp)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    ticks: list[int] = []
    timer = default_node.create_timer(0.001, lambda: ticks.append(1))
    client = default_node.create_client(GetParameters, '/test_query_resend_busy/get_parameters')
    try:
        assert client.wait_for_service(timeout_sec=10.0)
        started = time.monotonic()
        response = call_query_with_resend(default_node, client, GetParameters.Request(), 10.0,
                                          'probe', resend_interval_sec=0.5)
        assert isinstance(response, GetParameters.Response)
        assert time.monotonic() - started < 2.0
        assert ticks                                        # 타이머도 함께 돌았다
    finally:
        default_node.destroy_timer(timer)
        default_node.destroy_client(client)
        executor.shutdown(timeout_sec=2.0)
        server_node.destroy_node()
        rclpy.shutdown(context=context)
        thread.join(timeout=2.0)


# ----- 조회 클라이언트는 생성자에서 한 번 만든다 ---------------------------------------
# 새 클라이언트는 서버가 응답 수신자를 찾기 전까지 응답을 잃는다(펑션베이 스택에서 16 ~ 20 s).
# 쓸 때마다 만들면 매번 그 발견을 처음부터 기다리므로, 미리 만들어 두고 되쓴다.

_PANDA_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]


def _query_clients(node, service: str) -> list:
    return [c for c in node.clients if c.srv_name == service]


def test_move_group_client_creates_its_srdf_client_once(default_node, monkeypatch):
    from rcl_interfaces.msg import ParameterValue
    from robot_control.moveit import move_group_client as mgc
    from robot_control.moveit.move_group_jgpc_client import MoveGroupJgpcClient

    client = MoveGroupJgpcClient(default_node, arm_command_joint_names=_PANDA_JOINTS)
    try:
        created = _query_clients(default_node, '/move_group/get_parameters')
        assert len(created) == 1

        used = []

        def _fake_query(node, query_client, request, timeout_sec, what, **_kwargs):
            used.append(query_client)
            response = GetParameters.Response()
            response.values = [ParameterValue(string_value='<robot name="panda"/>')]
            return response

        monkeypatch.setattr(mgc, 'call_query_with_resend', _fake_query)
        monkeypatch.setattr(created[0], 'wait_for_service', lambda timeout_sec=None: True)
        client._fetch_srdf_string(timeout=1.0)
        client._fetch_srdf_string(timeout=1.0)
        assert used == [created[0], created[0]]
        assert _query_clients(default_node, '/move_group/get_parameters') == created
    finally:
        client.close()
    assert _query_clients(default_node, '/move_group/get_parameters') == []


def test_streamer_creates_its_joints_client_only_when_it_must_query(default_node):
    from robot_control.moveit.trajectory_streamer import TrajectoryStreamer

    service = '/panda_arm_controller/get_parameters'
    named = TrajectoryStreamer(default_node, joint_names=_PANDA_JOINTS)
    try:
        assert _query_clients(default_node, service) == []
    finally:
        named.close()

    querying = TrajectoryStreamer(default_node)
    try:
        assert len(_query_clients(default_node, service)) == 1
    finally:
        querying.close()
    assert _query_clients(default_node, service) == []
