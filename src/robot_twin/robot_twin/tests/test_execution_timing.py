"""실행 시작 알림으로 채우는 시간 정보 (설계서 6.3 · 6.6 · 6.7).

MoveGroup 클라이언트가 계획을 끝내고 실행을 시작하는 순간 `on_execution_start` 로 궤적 길이를 알린다.
트윈은 그것으로 결과의 `planned_duration_ms` · `actual_duration_ms`, 실행 중의 `progress` · `message`,
`409` 의 `estimated_remaining_ms` · `Retry-After` 를 만든다. ROS 없이 돈다.
"""

from __future__ import annotations

from typing import Any

from types import SimpleNamespace

import pytest

from robot_twin.backends import _move_to_joints
from robot_twin.config import OperationConfig, SettleConfig
from robot_twin.errors import TwinError
from robot_twin.session import Phase, SessionStore

GOAL = {'panda_joint1': 0.0}
OP = OperationConfig(name='move_to_joints', kind='async', resource='arm',
                     backend={'method': 'move_to_joints_async'})


# ---------- 세션 — 잔여 시간 · 진행률 -----------------------------------------

def _session(store: SessionStore, *, planned_ms: int = None, started_at: float = None) -> Any:
    session = store.create(operation='move_to_joints', resources=('arm',), inputs={})
    store.update(session.id, planned_duration_ms=planned_ms, execution_started_at=started_at)
    return session


def test_nothing_is_known_before_execution_starts() -> None:
    """계획 중에는 궤적 길이를 모른다 — 지어내지 않는다."""
    session = _session(SessionStore())
    assert session.remaining_ms(now=100.0) is None
    assert session.execution_progress(now=100.0) == (None, None)


def test_remaining_counts_from_execution_start_not_from_the_request() -> None:
    """계획에 걸린 시간을 잔여 시간에서 빼면 안 된다 — 실행 시작이 기준이다."""
    session = _session(SessionStore(), planned_ms=4000, started_at=100.0)
    session.started_at = 90.0                 # 요청은 10 초 전에 왔다
    assert session.remaining_ms(now=101.0) == 3000


def test_remaining_never_goes_negative() -> None:
    session = _session(SessionStore(), planned_ms=1000, started_at=100.0)
    assert session.remaining_ms(now=105.0) == 0


def test_progress_tracks_elapsed_and_stops_at_99_while_executing() -> None:
    """경과가 계획을 넘어도 컨트롤러가 끝을 보고하기 전에는 끝난 것이 아니다."""
    session = _session(SessionStore(), planned_ms=4000, started_at=100.0)
    assert session.execution_progress(now=101.0) == (25, 'executing trajectory (1.0s / 4.0s)')
    assert session.execution_progress(now=110.0)[0] == 99


def test_progress_is_100_while_settling() -> None:
    store = SessionStore()
    session = _session(store, planned_ms=4000, started_at=100.0)
    store.update(session.id, phase=Phase.SETTLING)
    percent, message = session.execution_progress(now=105.0)
    assert percent == 100 and 'settle' in message


def test_finished_session_reports_no_progress() -> None:
    from robot_twin.session import Status

    store = SessionStore()
    session = _session(store, planned_ms=4000, started_at=100.0)
    store.finish(session.id, Status.COMPLETED)
    assert session.execution_progress(now=101.0) == (None, None)
    assert session.remaining_ms(now=101.0) is None


def test_session_body_carries_progress_and_message() -> None:
    pytest.importorskip('fastapi')
    from robot_twin.api import session_body

    session = _session(SessionStore(), planned_ms=4000, started_at=0.0)
    body = session_body(session)
    assert body['progress'] == 99                       # time.time() 는 0 에서 한참 지났다
    assert body['message'].startswith('executing trajectory')


# ---------- 409 — 예상 잔여 시간과 Retry-After ---------------------------------

def test_busy_resource_reports_the_remaining_time() -> None:
    store = SessionStore()
    import time

    holder = _session(store, planned_ms=5000, started_at=time.time())
    with pytest.raises(TwinError) as exc:
        store.create(operation='move_linear', resources=('arm',), inputs={})

    details = exc.value.details
    assert details['occupied_by'].endswith(holder.id)
    assert 4000 < details['estimated_remaining_ms'] <= 5000
    assert 4.0 < exc.value.retry_after_sec <= 5.0


@pytest.mark.parametrize('seconds, header', [(1.0, '1'), (1.2, '2'), (4.0001, '5'), (0.3, '1')])
def test_retry_after_rounds_up(seconds: float, header: str) -> None:
    pytest.importorskip('fastapi')
    from robot_twin.api import retry_after_header

    assert retry_after_header(seconds) == header


def test_busy_resource_during_planning_has_no_estimate() -> None:
    store = SessionStore()
    _session(store)
    with pytest.raises(TwinError) as exc:
        store.create(operation='move_linear', resources=('arm',), inputs={})
    assert 'estimated_remaining_ms' not in exc.value.details
    assert exc.value.retry_after_sec is None


# ---------- 이동 핸들러 — 알림을 받아 결과에 싣는다 ----------------------------

class _Future:
    def done(self) -> bool:
        return True

    def exception(self) -> None:
        return None

    def result(self) -> None:
        return None


class _Client:
    """계획이 끝나 실행을 시작하는 순간을 흉내 낸다 — 받은 콜백을 바로 부른다."""

    def __init__(self, duration_sec: float = 2.5, *, notify: bool = True) -> None:
        self._duration = duration_sec
        self._notify = notify
        self.kwargs: dict = {}

    def move_to_joints_async(self, joints: dict, **kwargs: Any) -> _Future:
        self.kwargs = kwargs
        if self._notify:
            kwargs['on_execution_start'](SimpleNamespace(operation_id='op', duration_sec=self._duration))
        return _Future()


def _runtime() -> SimpleNamespace:
    moveit = SimpleNamespace(ee_frame=None, tip_frame='panda_link8', move_group_mode='jgpc',
                             settle=SettleConfig())
    return SimpleNamespace(config=SimpleNamespace(moveit=moveit),
                           variables=SimpleNamespace(entry=lambda name: None), sessions=SessionStore())


def _run(client: _Client) -> tuple[dict, Any]:
    runtime = _runtime()
    session = runtime.sessions.create(operation=OP.name, resources=('arm',), inputs={'joints': GOAL})
    outputs = _move_to_joints(runtime, client, OP, session, 30.0)
    return outputs, session


def test_handler_passes_the_callback_and_reports_durations() -> None:
    client = _Client(2.5)
    outputs, session = _run(client)

    assert callable(client.kwargs['on_execution_start'])
    assert session.planned_duration_ms == 2500
    assert outputs['planned_duration_ms'] == 2500
    assert 0 <= outputs['actual_duration_ms'] < 1000      # 가짜 future 는 바로 끝난다


def test_no_notification_means_no_durations() -> None:
    """실행을 시작했다는 근거가 없으면 시간을 싣지 않는다."""
    outputs, _ = _run(_Client(notify=False))
    assert 'planned_duration_ms' not in outputs and 'actual_duration_ms' not in outputs


@pytest.mark.parametrize('bad', [float('nan'), -1.0, 'x'])
def test_nonsense_duration_is_ignored(bad: Any) -> None:
    outputs, session = _run(_Client(bad))
    assert session.planned_duration_ms is None
    assert 'planned_duration_ms' not in outputs


# ---------- operation_id — 학습 레이블에서 가릴 연산을 지목한다 -----------------

class _IdClient(_Client):
    """``operation_id`` 와 궤적 길이를 마음대로 정해 알린다."""

    def __init__(self, operation_id: Any, duration_sec: Any = 2.5) -> None:
        super().__init__()
        self._operation_id = operation_id
        self._duration = duration_sec

    def move_to_joints_async(self, joints: dict, **kwargs: Any) -> _Future:
        kwargs['on_execution_start'](SimpleNamespace(operation_id=self._operation_id,
                                                     duration_sec=self._duration))
        return _Future()


def test_outputs_carry_the_operation_id_of_the_executed_trajectory() -> None:
    """R1 · R2 와 같은 값이 결과로 나가야 수집 클라이언트가 그 연산을 가릴 수 있다."""
    outputs, session = _run(_IdClient('op-123'))
    assert outputs['operation_id'] == 'op-123'
    assert session.operation_id == 'op-123'


def test_operation_id_survives_a_bad_duration() -> None:
    """길이가 비정상이라 시간 정보를 버려도 식별자는 남는다 — 같은 함수에 두면 함께 사라진다."""
    outputs, _ = _run(_IdClient('op-9', duration_sec=float('nan')))
    assert 'planned_duration_ms' not in outputs
    assert outputs['operation_id'] == 'op-9'


@pytest.mark.parametrize('operation_id', ['', None])
def test_unknown_operation_id_is_left_out(operation_id: Any) -> None:
    """R1 발행이 실패하면 빈 문자열이 온다 — 빈 값을 싣지 않아 클라이언트가 '모른다'를 알게 한다."""
    outputs, _ = _run(_IdClient(operation_id))
    assert 'operation_id' not in outputs


def test_no_notification_means_no_operation_id() -> None:
    outputs, _ = _run(_Client(notify=False))
    assert 'operation_id' not in outputs


def test_every_motion_handler_attaches_the_operation_id() -> None:
    """이동 연산 세 곳(named target · 관절 · 직선)이 모두 싣는다 — 하나라도 빠지면 그 연산은 가릴 수 없다."""
    import inspect

    from robot_twin import backends

    for handler in (backends._move_to_named_target, backends._move_to_joints, backends._move_linear):
        assert '_attach_operation_id(outputs, session)' in inspect.getsource(handler), handler.__name__
