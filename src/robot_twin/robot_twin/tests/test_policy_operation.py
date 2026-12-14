"""`set_policy_active` — 추론 노드의 켜기 서비스를 부르는 연산 (ROS 불필요)."""

from __future__ import annotations

from typing import Any, Optional

from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_twin.backends import (
    BackendUnavailable,
    PreconditionFailed,
    _set_policy_active,
    validate_inputs,
    validate_operation_config,
)
from robot_twin.config import OperationConfig

POLICY_OP = OperationConfig(
    name='set_policy_active', kind='sync', resource='arm',
    backend={'service': '/act_inference/enable', 'service_type': 'std_srvs/srv/SetBool'})


class _Future:
    def __init__(self, response: Any) -> None:
        self._response = response

    def done(self) -> bool:
        return True

    def result(self) -> Any:
        return self._response


class _Client:
    def __init__(self, response: Any, ready: bool = True) -> None:
        self.response = response
        self.ready = ready
        self.requests: list = []
        self.srv_type = SimpleNamespace(Request=lambda: SimpleNamespace(data=None))

    def service_is_ready(self) -> bool:
        return self.ready

    def call_async(self, request: Any) -> _Future:
        self.requests.append(request.data)
        return _Future(self.response)


class _Runtime:
    def __init__(self, client: _Client) -> None:
        self.client = client
        self.asked: Optional[tuple] = None

    def service_client(self, service: str, type_name: str) -> _Client:
        self.asked = (service, type_name)
        return self.client


def _call(client: _Client, active: Any) -> dict:
    runtime = _Runtime(client)
    out = _set_policy_active(runtime, None, POLICY_OP, SimpleNamespace(inputs={'active': active}), 1.0)
    assert runtime.asked == ('/act_inference/enable', 'std_srvs/srv/SetBool')
    return out


def test_enable_sends_true_and_reports_the_node_message() -> None:
    client = _Client(SimpleNamespace(success=True, message='P3 ok'))
    assert _call(client, True) == {'active': True, 'message': 'P3 ok'}
    assert client.requests == [True]


def test_disable_sends_false() -> None:
    client = _Client(SimpleNamespace(success=True, message='disabled'))
    assert _call(client, False)['active'] is False
    assert client.requests == [False]


def test_refusal_is_a_precondition_failure_with_the_reason() -> None:
    # 카메라 주기 측정 중 · 배치 규약 불일치 — 실행된 것이 없으니 재시도가 아니라 상태를 맞춘다
    client = _Client(SimpleNamespace(success=False, message='camera rate not measured yet'))
    with pytest.raises(PreconditionFailed, match='camera rate not measured yet'):
        _call(client, True)


def test_missing_node_is_named() -> None:
    with pytest.raises(BackendUnavailable, match='inference node'):
        _call(_Client(None, ready=False), True)


def test_no_response_is_unavailable() -> None:
    with pytest.raises(BackendUnavailable, match='no response'):
        _call(_Client(None), True)


def test_active_must_be_boolean() -> None:
    validate_inputs('set_policy_active', {'active': True}, POLICY_OP)
    for bad in ({}, {'active': 1}, {'active': 'true'}):
        with pytest.raises(ValueError, match='boolean'):
            validate_inputs('set_policy_active', bad, POLICY_OP)


def test_config_without_service_is_rejected_at_startup() -> None:
    validate_operation_config(POLICY_OP)
    with pytest.raises(ValueError, match='backend.service'):
        validate_operation_config(OperationConfig(name='set_policy_active', kind='sync',
                                                  backend={}))


def test_isaac_twin_exposes_the_policy_switch_and_state() -> None:
    pytest.importorskip('robot_control.backend_profiles')
    from robot_twin.config import load_config

    cfg = load_config(Path(__file__).resolve().parents[2] / 'config' / 'twins' / 'panda01.yaml')
    ops = {op.name: op for op in cfg.operations}
    assert ops['set_policy_active'].backend == POLICY_OP.backend
    variables = {v.name: v for v in cfg.variables}
    source = variables['policy_active'].source
    # 노드가 TRANSIENT_LOCAL 로 내므로 volatile 로 구독하면 값이 영영 오지 않는다
    assert source.topic == '/act_inference/active'
    assert source.qos.durability == 'transient_local'
