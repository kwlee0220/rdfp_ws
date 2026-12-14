from __future__ import annotations

from typing import Any, Callable, Optional, TypeVar

import threading
import time

import rclpy
from rclpy.client import Client
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

T = TypeVar("T")

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=1
)
SYSTEM_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1
)


def parse_str(value: Any, name: str) -> str:
    """값을 문자열로 변환한다."""
    try:
        return str(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name!r} must be a string") from exc


def parse_stripped_str(value: Any, name: str) -> str:
    """값을 공백이 아닌 문자열로 변환한다."""
    s = parse_str(value, name).strip()
    if not s:
        raise ValueError(f"{name!r} cannot be empty or whitespace")
    return s


def parse_int(value: Any, name: str) -> int:
    """값을 정수로 변환한다."""
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name!r} must be an integer") from exc


def parse_float(value: Any, name: str) -> float:
    """값을 실수로 변환한다."""
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name!r} must be a number: {value}") from exc


def parse_bool(value: Any, name: str) -> bool:
    """값을 불리언으로 변환한다."""
    if isinstance(value, bool):
        return value
    raise ValueError(f"{name!r} must be a boolean (true/false), got {value!r})")


def parse_str_list(value: Any, name: str) -> list[str]:
    """값을 문자열 리스트로 변환한다."""
    if isinstance(value, list):
        try:
            return [str(v) for v in value]
        except (TypeError, ValueError) as exc:
            raise ValueError(f"All elements of {name!r} must be strings") from exc
    raise ValueError(f"{name!r} must be a list of strings")


def parse_topic_name(topic_name: Any, name: str) -> str:
    """topic_name 파라미터를 검증한다."""
    if not topic_name or not topic_name.strip():
        raise ValueError(f"{name!r} parameter is required and cannot be empty")

    topic_name = topic_name.strip()
    if not topic_name.startswith('/'):
        topic_name = '/' + topic_name

    return topic_name


def log_periodic(
    log_fn: Callable[[str], Any],
    message: str,
    last_timestamp: float,
    interval_sec: float,
) -> float:
    """일정 간격으로만 로그를 기록한다.

    Args:
        log_fn: 로그를 남길 callable (예: ``logger.warning``,
            ``node.get_logger().error``).
        message: 로그 메시지.
        last_timestamp: 마지막으로 로그를 남긴 ``time.monotonic()`` 값.
            최초 호출 시 ``0.0`` 을 전달하면 즉시 기록된다.
        interval_sec: 로그 기록 최소 간격(초).

    Returns:
        갱신된 타임스탬프. 호출자가 다음 호출에 그대로 전달해야 한다.
    """
    now = time.monotonic()
    if now - last_timestamp >= interval_sec:
        log_fn(message)
        return now
    return last_timestamp


def get_parameter(
    node: Node,
    param_name: str,
    validator: Callable[[Any, str], T],
    default: T | None = None,
) -> T:
    """노드에서 파라미터 값을 가져와 검증/변환한다."""
    param = node.get_parameter(param_name)
    raw = param.value if param is not None else None
    if raw is None:
        if default is not None:
            return default
        raise ValueError(f"{param_name!r} parameter is required")
    return validator(raw, param_name)


def get_optional_parameter(
    node: Node,
    param_name: str,
    validator: Callable[[Any, str], T],
    default: T | None = None,
) -> T | None:
    """노드에서 선택적 파라미터 값을 가져와 검증/변환한다."""
    param = node.get_parameter(param_name)
    value = param.value if param is not None else default
    return validator(value, param_name) if value is not None else default


def await_future_spin(
    node: Node,
    future: rclpy.Future,
    timeout_sec: float,
    what: str,
) -> Any:
    """안전한 future 대기 및 예외 처리.

    Args:
        node: spin 및 로깅에 사용할 rclpy Node.
        future: 대기할 Future 객체.
        timeout_sec: 최대 대기 시간(초).
        what: 로그에 표시할 작업 설명 문자열.

    Returns:
        성공 시 ``future.result()``.

    Raises:
        TimeoutError: 주어진 시간 내에 future 가 완료되지 않았을 때.
    """
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    if not future.done():
        node.get_logger().error(f'Timeout while waiting for {what}')
        raise TimeoutError(f'Timed out waiting for {what}: timeout={timeout_sec}s')
    exception = future.exception()
    if exception is not None:
        node.get_logger().error(f'{what} failed with exception: {exception}')
        return None
    return future.result()


def await_future_spin_nospin(
    node: Node,
    future: rclpy.Future,
    timeout_sec: float,
    what: str,
) -> Any:
    """콜백 기반 future 대기 및 예외 처리.

    ``await_future_spin`` 와 달리 Node 를 직접 spin 하지 않는다. 호출 전에
    다른 스레드에서 Node 가 spin 중이어야 콜백이 발화된다.
    ``MultiThreadedExecutor`` 환경에서 이중 spin 없이 사용할 수 있다.

    Args:
        node: 로깅에 사용할 rclpy Node.
        future: 대기할 Future 객체.
        timeout_sec: 최대 대기 시간(초).
        what: 로그에 표시할 작업 설명 문자열.

    Returns:
        성공 시 ``future.result()``.

    Raises:
        TimeoutError: 주어진 시간 내에 future 가 완료되지 않았을 때.
    """
    event = threading.Event()
    future.add_done_callback(lambda _: event.set())

    if not event.wait(timeout=timeout_sec):
        node.get_logger().error(f'Timeout while waiting for {what}')
        raise TimeoutError(f'Timed out waiting for {what}: timeout={timeout_sec}s')
    exception = future.exception()
    if exception is not None:
        node.get_logger().error(f'{what} failed with exception: {exception}')
        return None
    return future.result()


def check_timeout_and_get_remains(start_time: float, timeout: float) -> float:
    """경과 시간을 확인하고 남은 시간을 반환한다.

    Args:
        start_time: ``time.monotonic()`` 으로 기록한 시작 timestamp.
        timeout: 허용된 총 시간(초).

    Returns:
        남은 시간(초).

    Raises:
        TimeoutError: 이미 시간이 초과되었을 때.
    """
    remains = timeout - (time.monotonic() - start_time)
    if remains <= 0:
        raise TimeoutError(f'Operation timed out (timeout={timeout:.3f}s)')
    return remains


# 조회 서비스의 응답을 기다리다 같은 요청을 다시 보내기까지의 간격(초).
QUERY_RESEND_INTERVAL_SEC = 2.0


def call_query_with_resend(
    node: Node,
    client: Client,
    request: Any,
    timeout_sec: float,
    what: str,
    *,
    externally_spun: bool = False,
    resend_interval_sec: float = QUERY_RESEND_INTERVAL_SEC,
) -> Any:
    """상태를 바꾸지 않는 조회 서비스를 부르고, 응답이 없으면 같은 클라이언트로 다시 보낸다.

    새로 만든 클라이언트의 첫 요청은 응답을 잃을 수 있다. ``wait_for_service`` 는
    클라이언트가 서버를 찾았는지만 보고, 서버가 클라이언트의 응답 수신자를 찾았는지는 보지
    않는다. Humble 의 FastDDS 서버는 그 연결을 최대 100 ms 만 기다린 뒤 응답을 보내 버리므로,
    발견이 느린 호스트(WSL 실측: ``wait_for_service`` 250~1250 ms)에서는 응답이 받을 곳 없이
    사라지고 future 가 영영 끝나지 않는다. mock 스택의 ``/move_group/get_parameters`` 에서 새
    프로세스의 첫 요청이 3~7 % 로 그랬고, 같은 클라이언트로 다시 보낸 요청은 매번 바로 왔다.

    **상태를 바꾸는 서비스에는 쓰면 안 된다** — 다시 보낸 요청이 두 번 실행될 수 있다.

    Args:
        node: spin 및 로깅에 사용할 rclpy Node.
        client: 서비스 클라이언트. 호출 전에 ``wait_for_service`` 를 마쳐 두는 것이 좋다.
        request: 보낼 요청.
        timeout_sec: 전체 대기 한도(초).
        what: 로그에 표시할 작업 설명 문자열.
        externally_spun: 다른 스레드의 executor 가 Node 를 spin 중이면 ``True``
            (콜백만 기다린다). ``False`` 면 직접 spin 한다.
        resend_interval_sec: 응답이 없을 때 다시 보내기까지의 간격(초).

    Returns:
        응답. 서비스가 예외로 끝나면 로그를 남기고 ``None`` (``await_future_spin`` 과 같다).

    Raises:
        TimeoutError: ``timeout_sec`` 안에 어느 요청의 응답도 오지 않았을 때.
    """
    started = time.monotonic()
    deadline = started + timeout_sec
    pending: list[rclpy.Future] = []
    # 어느 요청이든 응답이 오면 끝나는 Future — 첫 요청의 응답이 늦게 와도 그것을 쓴다.
    any_done = rclpy.Future()
    arrived = threading.Event()

    def _on_done(future: rclpy.Future) -> None:
        if not any_done.done():
            any_done.set_result(future)
        arrived.set()

    try:
        while not any_done.done():
            now = time.monotonic()
            if now >= deadline:
                node.get_logger().error(
                    f'Timeout while waiting for {what} ({len(pending)} request(s) sent)')
                raise TimeoutError(f'Timed out waiting for {what}: timeout={timeout_sec}s')
            future = client.call_async(request)
            pending.append(future)
            future.add_done_callback(_on_done)
            wait = min(deadline, now + resend_interval_sec) - now
            if externally_spun:
                arrived.wait(timeout=wait)
            else:
                # spin_once 를 짧게 되풀이하면 안 된다 — 매번 준비된 콜백 하나만 처리하고 구독이
                # 늘 앞에 서므로, 고빈도 토픽을 구독하는 노드에서 응답 처리가 밀려 굶는다.
                rclpy.spin_until_future_complete(node, any_done, timeout_sec=wait)
        done = any_done.result()
        if len(pending) > 1:
            node.get_logger().warning(
                f'{what}: answered after {len(pending)} request(s) '
                f'({time.monotonic() - started:.1f}s) — an earlier response was lost')
        exception = done.exception()
        if exception is not None:
            node.get_logger().error(f'{what} failed with exception: {exception}')
            return None
        return done.result()
    finally:
        for future in pending:
            if not future.done():
                client.remove_pending_request(future)


def call_query_with_resend_async(
    node: Node,
    client: Client,
    request: Any,
    timeout_sec: float,
    what: str,
    *,
    resend_interval_sec: float = QUERY_RESEND_INTERVAL_SEC,
) -> rclpy.Future:
    """:func:`call_query_with_resend` 의 비동기 버전 — 응답(또는 예외)으로 끝나는 Future 를 돌려준다.

    Node 가 다른 곳에서 spin 중이어야 한다. 다시 보내기는 steady 시계 타이머가 하므로
    ``use_sim_time`` 노드에서 sim 시계가 멈춰 있어도 돈다. 서비스가 아직 발견되지 않았어도
    부를 수 있다 — 그때 나간 요청은 버려지고 다음 다시 보내기가 맡는다.

    **상태를 바꾸는 서비스에는 쓰면 안 된다** — 다시 보낸 요청이 두 번 실행될 수 있다.
    """
    result = rclpy.Future()
    started = time.monotonic()
    pending: list[rclpy.Future] = []
    lock = threading.Lock()
    timer = None

    def _finish(value: Any = None, exc: Optional[BaseException] = None) -> None:
        with lock:
            if result.done():
                return
            if timer is not None:
                timer.cancel()
                node.destroy_timer(timer)
            for future in pending:
                if not future.done():
                    client.remove_pending_request(future)
            if exc is not None:
                result.set_exception(exc)
            else:
                result.set_result(value)
        if len(pending) > 1 and exc is None:
            node.get_logger().warning(
                f'{what}: answered after {len(pending)} request(s) '
                f'({time.monotonic() - started:.1f}s) — an earlier response was lost')

    def _on_response(future: rclpy.Future) -> None:
        exception = future.exception()
        if exception is not None:
            _finish(exc=exception)
        else:
            _finish(value=future.result())

    def _send() -> None:
        future = client.call_async(request)
        pending.append(future)
        future.add_done_callback(_on_response)

    def _on_timer() -> None:
        if result.done():
            return
        if time.monotonic() - started >= timeout_sec:
            node.get_logger().error(
                f'Timeout while waiting for {what} ({len(pending)} request(s) sent)')
            _finish(exc=TimeoutError(f'Timed out waiting for {what}: timeout={timeout_sec}s'))
            return
        _send()

    timer = node.create_timer(resend_interval_sec, _on_timer,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
    _send()
    return result
