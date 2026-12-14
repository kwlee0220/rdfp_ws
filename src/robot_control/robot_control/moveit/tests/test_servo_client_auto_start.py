"""`ServoClient.auto_start` 가 status 로 시작을 건너뛰지 않는지 본다.

`stop_servo` 로 멈춘 servo 도 status `NO_WARNING` 을 내므로, status 가 OK 라고
`start_servo` 를 건너뛰면 멈춘 servo 가 깨어나지 않는다(2026-12-11 Isaac 에서 teleop
키가 조용히 먹지 않았다).
"""
from __future__ import annotations

from unittest.mock import MagicMock

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('std_srvs')

from robot_control.moveit.servo_client import ServoClient, ServoStatus  # noqa: E402


def _client(status: ServoStatus, services_ready: bool = True) -> ServoClient:
    """노드 없이 auto_start 가 쓰는 속성만 채운 클라이언트를 만든다."""
    client = object.__new__(ServoClient)
    client.logger = MagicMock()
    client.current_status = status
    client._status_received = status != ServoStatus.UNKNOWN
    client.start_client = MagicMock()
    client.start_client.service_is_ready.return_value = True
    client.wait_for_services_ready = MagicMock(return_value=services_ready)
    client.check_status = MagicMock(side_effect=AssertionError('auto_start must not gate on status'))
    return client


@pytest.mark.parametrize('status', [ServoStatus.NO_WARNING, ServoStatus.UNKNOWN,
                                    ServoStatus.HALT_FOR_COLLISION])
def test_start_is_requested_whatever_the_status(status):
    client = _client(status)
    assert client.auto_start() is True
    client.start_client.call_async.assert_called_once()


def test_services_not_ready_sends_nothing():
    client = _client(ServoStatus.NO_WARNING, services_ready=False)
    assert client.auto_start() is False
    client.start_client.call_async.assert_not_called()
