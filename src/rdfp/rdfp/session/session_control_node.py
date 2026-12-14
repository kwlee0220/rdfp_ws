"""SessionControlNode 모듈.

세션/에피소드 생명주기를 관리하는 ROS2 노드. 외부 클라이언트는 6 개의 서비스
(`start_session`, `stop_session`, `start_episode`, `stop_episode`, `set_task_label`,
`get_session_state`)로 제어·조회하고, 본 노드는 내부 상태 머신을 갱신한 뒤 변경된
상태와 task_label 을 `session` 토픽으로 발행한다.

계약·상태 전이·클라이언트 사용법은 `docs/collect/session_control_guide.md` 에 있다.
"""

from __future__ import annotations

from typing import Optional

import json
import sys
from enum import Enum

from robot_control.ros2_utils import SYSTEM_QOS
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from rdfp_msgs.msg import SessionCommand
from rdfp_msgs.srv import GetSessionState, SetString, StopEpisode

from ..episode_metadata import merge_metadata, missing_keys, parse_object


class SessionState(Enum):
    """SessionControlNode 의 상태."""
    IDLE = 'IDLE'
    IN_SESSION = 'IN_SESSION'
    IN_EPISODE = 'IN_EPISODE'


# **절대 이름이다 — 세션은 시스템에 하나다.** 로봇별 네임스페이스를 도입해도
# 따라 붙으면 안 된다. `/clock`·`/tf` 와 같은 부류이며, 로봇이 둘 이상인 것은
# 공동 작업으로 하나의 학습 데이터를 만든다는 뜻이다
# (docs/topic_naming_contract.md §2.5).
_DEFAULT_SESSION_TOPIC = "/session"
_INVALID_COMMAND_MSG: str = 'invalid command'

# stop_episode 의 outcome 허용값. '' 는 실패가 아니라 '판정 없음'이며, DB 에는
# NULL 로 들어간다 (bool 로는 이 세 번째 상태를 표현할 수 없다).
_VALID_OUTCOMES: frozenset[str] = frozenset({'', 'success', 'failure'})


def _is_json_object(text: str) -> bool:
    """JSON object('{...}') 문자열인지 확인한다.

    최상위가 object 여야 하는 이유는 DB 의 jsonb 컬럼에 그대로 들어가기 때문이다.
    배열이나 스칼라도 jsonb 로는 유효하지만, 그러면 에피소드마다 형태가 달라져
    조회(`metadata->>'seed'`)가 성립하지 않는다.
    """
    try:
        return isinstance(json.loads(text), dict)
    except (TypeError, ValueError):
        return False


class SessionControlNode(Node):
    """세션 제어 명령을 서비스로 수신하여 상태 변경을 토픽으로 발행하는 노드.

    상태 전이 규칙과 토픽 발행 규칙은 가이드 §2 (상태 머신) 를 그대로 따른다.
    단일 스레드 executor 사용을 전제로 하므로 상태 보호용 lock 은 두지 않는다.
    """

    def __init__(self, **node_kwargs) -> None:
        # `node_kwargs` 는 `rclpy.node.Node` 로 그대로 간다 (시험의 `parameter_overrides`).
        super().__init__('session_control', **node_kwargs)

        # 내부 상태 변수 초기화 (SRS 4.2).
        self._state: SessionState = SessionState.IDLE
        self._task_label: str = ''

        # 에피소드 종료 메시지에 합칠 **시스템 기본 metadata** (열린_결정.md R4.7 1단계).
        # `rdfp_collect` 가 백엔드 프로파일에서 만들어 넘긴다. 호출자가 같은 키를 주면
        # 호출자가 이긴다. 형식이 틀리면 **기동을 멈춘다** — 종료 시점에 알면 늦다.
        self.declare_parameter('default_metadata', '')
        self._default_metadata: dict = parse_object(
            str(self.get_parameter('default_metadata').value or ''), what='default_metadata')

        # Publisher QoS: 늦게 붙은 구독자도 직전 상태를 즉시 수신하도록
        # TRANSIENT_LOCAL / RELIABLE / depth=1 조합을 사용한다 (SRS 3.3.2).
        self._pub = self.create_publisher(SessionCommand, _DEFAULT_SESSION_TOPIC, SYSTEM_QOS)

        # 6 개의 분할된 서비스. std_srvs/Trigger 를 사용하는 4 개와
        # task_label 파라미터를 받는 set_task_label 1 개, 상태 조회 1 개.
        # '~/' prefix 로 /session_control/<name> 형태로 노출한다.
        self._start_session_srv = self.create_service(
            Trigger, '~/start_session', self._handle_start_session,
        )
        self._stop_session_srv = self.create_service(
            Trigger, '~/stop_session', self._handle_stop_session,
        )
        self._start_episode_srv = self.create_service(
            Trigger, '~/start_episode', self._handle_start_episode,
        )
        # stop_episode 만 Trigger 가 아니다 — 종료 시점에만 알 수 있는 성패·부가정보를
        # 받아 SessionCommand 로 흘려야 기록에 남는다.
        self._stop_episode_srv = self.create_service(
            StopEpisode, '~/stop_episode', self._handle_stop_episode,
        )
        self._set_task_label_srv = self.create_service(
            SetString, '~/set_task_label', self._handle_set_task_label,
        )
        self._get_srv = self.create_service(
            GetSessionState,
            '~/get_session_state',
            self._handle_get_state,
        )

        # 초기 상태 발행: 늦게 붙은 구독자가 TRANSIENT_LOCAL 로 즉시 수신.
        self._publish(self._state, self._task_label)

        self.get_logger().info(
            "SessionControlNode started (state=IDLE, task_label='')"
        )
        if self._default_metadata:
            self.get_logger().info(
                f'default episode metadata: {json.dumps(self._default_metadata, ensure_ascii=False)}')
        else:
            self.get_logger().warning(
                'no default episode metadata — episodes record only what the caller sends '
                '(pass default_metadata, e.g. via rdfp_collect backend:=<name>)')

    # ------------------------------------------------------------------
    # 서비스 콜백
    # ------------------------------------------------------------------

    def _handle_start_session(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        # IDLE 에서만 허용 (SRS 4.3).
        if self._state is not SessionState.IDLE:
            return self._reject('start_session', response)

        self._publish(SessionState.IN_SESSION, self._task_label)
        self._transition(SessionState.IN_SESSION, 'start_session')
        return self._ok(response)

    def _handle_stop_session(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        # IN_SESSION 에서는 단일 발행으로 IDLE 전이.
        if self._state is SessionState.IN_SESSION:
            self._publish(SessionState.IDLE, self._task_label)
            self._transition(SessionState.IDLE, 'stop_session')
            return self._ok(response)

        # IN_EPISODE 에서는 SRS 4.3 에 따라 (IN_SESSION, <L>) -> (IDLE, <L>)
        # 순서로 2 회 발행한 뒤 IDLE 로 전이한다. 에피소드 종료와 세션 종료를
        # 구독자가 순서대로 관찰할 수 있도록 하기 위함이다.
        if self._state is SessionState.IN_EPISODE:
            # 이것도 에피소드 종료다 — 호출자 값은 없지만 시스템 기본값은 싣는다.
            # `Trigger` 라 호출자가 출처를 못 실으므로 빠진 키 경고가 여기서 더 필요하다.
            self._publish(SessionState.IN_SESSION, self._task_label,
                          metadata=self._episode_end_metadata('', 'stop_session'))
            self._publish(SessionState.IDLE, self._task_label)
            self._transition(SessionState.IDLE, 'stop_session')
            return self._ok(response)

        return self._reject('stop_session', response)

    def _handle_start_episode(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        # IN_SESSION 에서만 허용 (SRS 4.3).
        if self._state is not SessionState.IN_SESSION:
            return self._reject('start_episode', response)

        self._publish(SessionState.IN_EPISODE, self._task_label)
        self._transition(SessionState.IN_EPISODE, 'start_episode')
        return self._ok(response)

    def _handle_stop_episode(
        self,
        request: StopEpisode.Request,
        response: StopEpisode.Response,
    ) -> StopEpisode.Response:
        """에피소드를 종료하고 성패·부가정보를 함께 발행한다.

        ``outcome`` / ``metadata`` 는 여기서 검증한다. 잘못된 값을 그대로 흘리면
        rosbag 에 남은 뒤 적재 시점에야 드러나는데, 그때는 재수집 말고 고칠 방법이
        없다. 둘 다 비워 호출할 수 있으며 그 경우가 '판정 없음'이다.

        ``metadata`` 에는 ``default_metadata`` 파라미터를 `setdefault` 로 합친다 —
        호출자가 아무것도 안 넘겨도(teleop) 백엔드 · 호스트가 남는다.
        """
        # IN_EPISODE 에서만 허용 (SRS 4.3).
        if self._state is not SessionState.IN_EPISODE:
            return self._reject('stop_episode', response)

        outcome = request.outcome or ''
        if outcome not in _VALID_OUTCOMES:
            return self._fail(
                response,
                f"outcome must be one of {sorted(_VALID_OUTCOMES)}, got {outcome!r}")

        metadata = request.metadata or ''
        if metadata and not _is_json_object(metadata):
            return self._fail(response, 'metadata must be a JSON object string')
        # 기본값은 **호출자가 안 준 키만** 채운다. 빠진 키가 있어도 거부하지 않는다 —
        # 에피소드는 이미 녹화됐다(R4.5). 경고만 남겨 수집 중에 보이게 한다.
        metadata = self._episode_end_metadata(metadata, 'stop_episode')

        self._publish(SessionState.IN_SESSION, self._task_label,
                      outcome=outcome, metadata=metadata)
        self._transition(SessionState.IN_SESSION, 'stop_episode')
        return self._ok(response)

    def _handle_set_task_label(
        self,
        request: SetString.Request,
        response: SetString.Response,
    ) -> SetString.Response:
        label = request.task_label

        # set_task_label 은 IDLE / IN_SESSION 에서만 허용된다 (SRS 4.3).
        if self._state is SessionState.IN_EPISODE:
            return self._reject(f"set_task_label='{label}'", response)

        # 토픽 발행 후 내부 task_label 갱신 (SRS 4.4: 발행 -> 전이/갱신 순서).
        self._publish(self._state, label)
        self._task_label = label
        self.get_logger().info(f"task_label set to '{label}'")
        return self._ok(response)

    def _handle_get_state(
        self,
        request: GetSessionState.Request,
        response: GetSessionState.Response,
    ) -> GetSessionState.Response:
        # 내부 상태를 변경하지 않고 현재 state / task_label 을 그대로 반환.
        response.state = self._state.value
        response.task_label = self._task_label
        return response

    # ------------------------------------------------------------------
    # 내부 헬퍼
    # ------------------------------------------------------------------

    def _publish(self, state: SessionState, task_label: str, *,
                 outcome: str = '', metadata: str = '') -> None:
        """세션 상태를 발행한다.

        ``outcome`` / ``metadata`` 는 **에피소드 종료 전이에서만** 채운다. 다른
        전이는 기본값('')을 그대로 쓴다 — 그래야 후처리기가 이 값을 종료되는
        에피소드에만 귀속시킬 수 있다.
        """
        msg = SessionCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ''
        msg.state = state.value
        msg.task_label = task_label
        msg.outcome = outcome
        msg.metadata = metadata
        self._pub.publish(msg)

    def _transition(self, next_state: SessionState, command: str) -> None:
        prev = self._state
        self._state = next_state
        self.get_logger().info(
            f'state transition: {prev.value} -> {next_state.value} '
            f'(command={command})'
        )

    def _ok(self, response):
        # Trigger.Response 와 SetString.Response 는 동일한 필드 구조(success, message)를
        # 가지므로 단일 헬퍼로 처리할 수 있다.
        response.success = True
        response.message = ''
        return response

    def _episode_end_metadata(self, caller: str, command: str) -> str:
        """에피소드 종료 metadata — 호출자 값에 기본값을 채우고, 빠진 키를 경고한다.

        에피소드를 닫는 길은 둘(`stop_episode` · 에피소드 중의 `stop_session`)이고 둘 다
        여기를 지난다. 빠진 키가 있어도 거부하지 않는다 — 에피소드는 이미 녹화됐다(R4.5).
        """
        metadata = merge_metadata(caller, self._default_metadata)
        missing = missing_keys(metadata)
        if missing:
            self.get_logger().warning(
                f'episode metadata has no {", ".join(missing)} (closed by {command})'
                ' — it will read as unknown in export')
        return metadata

    def _reject(self, command: str, response):
        self.get_logger().warning(
            f"invalid command '{command}' in state {self._state.value}"
        )
        response.success = False
        response.message = _INVALID_COMMAND_MSG
        return response

    def _fail(self, response, message: str):
        """상태 전이는 가능하지만 인자가 잘못된 경우.

        `_reject` 와 달리 사유가 상태가 아니라 값이므로 메시지를 그대로 돌려준다.
        """
        self.get_logger().warning(f'stop_episode rejected: {message}')
        response.success = False
        response.message = message
        return response


def main(args: Optional[list[str]] = None) -> None:
    """Console entry point for session_control_node.

    ``rclpy.init()`` 호출 직후부터 외곽 ``try/finally`` 로 감싸 ``__init__`` 또는
    ``executor.add_node`` 단계에서 ``KeyboardInterrupt`` / 예외가 발생해도
    ``destroy_node()`` 와 ``rclpy.try_shutdown()`` 이 반드시 실행되도록 한다.
    """
    rclpy.init(args=args)

    node: Optional[SessionControlNode] = None
    try:
        try:
            node = SessionControlNode()
        except Exception as exc:
            print(
                f'[FATAL] SessionControlNode init failed: {exc}',
                file=sys.stderr,
            )
            sys.exit(1)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
