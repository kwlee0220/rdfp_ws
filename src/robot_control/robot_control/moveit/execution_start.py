"""실행 시작 알림 — 비동기 이동이 계획을 끝내고 실행을 시작하는 순간을 호출자에게 알린다.

MoveGroup 클라이언트와 :class:`~robot_control.moveit.trajectory_streamer.TrajectoryStreamer` 가 함께
쓰므로 둘 다 import 할 수 있는 가벼운 모듈에 둔다(서로를 import 하면 순환이 된다).
"""

from __future__ import annotations

from typing import Any, Callable, Optional

import dataclasses


@dataclasses.dataclass(frozen=True)
class ExecutionStart:
    """실행이 시작됐다는 알림 — 계획이 끝나고 궤적을 컨트롤러(또는 명령 토픽)로 넘기기 직전이다.

    비동기 이동은 계획과 실행이 모두 끝나야 Future 가 풀리므로, 호출자는 그 사이에 "궤적이 몇
    초짜리인가"를 알 길이 없다. 이 알림이 그것을 준다 — 트윈이 진행률 · 예상 잔여 시간 · 실제 소요
    시간을 계산하는 근거다.

    Attributes:
        operation_id: 실행 궤적 채널(R1)에 낸 궤적과 같은 식별자. 발행이 실패했으면 빈 문자열.
        duration_sec: **실행 시간축**의 궤적 길이(초). 스트리밍은 재생 배율(`time_scaling`)까지
            반영한 값이다. 계획 시간과 실행 뒤의 정착은 들어 있지 않다.
    """

    operation_id: str
    duration_sec: float


# 실행 시작 알림 콜백. 계획이 끝난 직후 executor · 스트리밍 스레드에서 불리므로 오래 막으면 안 된다.
ExecutionStartCallback = Callable[[ExecutionStart], None]


def notify_execution_start(callback: Optional[ExecutionStartCallback], node: Any, *,
                           operation_id: str, duration_sec: float) -> None:
    """실행 시작 알림을 보낸다. **콜백의 실패가 동작을 막지 않게** 로그만 남긴다."""
    if callback is None:
        return
    try:
        callback(ExecutionStart(operation_id=operation_id or '', duration_sec=float(duration_sec)))
    except Exception as exc:  # noqa: BLE001 — 알림은 부가 기능이다
        node.get_logger().warning(f'on_execution_start callback failed: {type(exc).__name__}: {exc}')


__all__ = ['ExecutionStart', 'ExecutionStartCallback', 'notify_execution_start']
