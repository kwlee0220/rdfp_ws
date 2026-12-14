"""연산 백엔드 — rdfp 자산에 실제로 연결하는 계층 (설계서 6.14, 9장).

각 백엔드는 세션을 갱신하며 실행하고 ``outputs`` 를 반환한다. 트윈은 오차를
근거로 결과를 뒤집지 않는다 — ``goal_error`` / ``fraction`` 을 그대로 보고하고
성패 판단은 클라이언트에 맡긴다 (설계서 6.7).

미구현 백엔드는 ``NotImplementedError`` 대신 명시적 예외 메시지를 남긴다. 설계서
9장에 격차로 기록된 항목이다.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Optional

import json
import math
import random
import time

from robot_twin.config import OperationConfig
from robot_twin.session import Phase, Session

if TYPE_CHECKING:
    from robot_twin.runtime import RobotTwinRuntime
    from robot_twin.settle import SettleResult

# 그리퍼 목표 이름이 어느 폭에 대응하는지, 어느 토픽으로 보내는지, 결과를 어느 변수로
# 받는지는 **설정이 정한다** (`move_gripper_to_target` 의 `backend.*`). 목표 추가가 설정
# 편집만으로 끝나야 하므로 이름도 토픽도 여기에 중복해 두지 않는다 — 두 곳에 두면
# 조용히 어긋난다.

# 목표 표(`backend.targets`) 와 명령 토픽 없이는 아무것도 할 수 없는 연산.
_TARGET_BACKED_OPERATIONS = frozenset({'move_gripper_to_target'})

# 서비스 하나를 부르는 연산 — 서비스 이름 · 타입이 설정에 없으면 아무것도 할 수 없다.
_SERVICE_BACKED_OPERATIONS = frozenset({'reset_scene', 'set_policy_active'})

# `move_linear` 가 실행을 허락하는 최소 계획 비율의 기본값. 클라이언트 라이브러리 기본
# (0.60)보다 엄격하다 — 트윈의 호출자는 `COMPLETED` 를 믿고 다음 단계로 넘어가는데,
# 0.60 이면 그 성공이 요청 거리의 40 % 를 못 간 것일 수 있다. 부분 경로를 감수할
# 동작(대략적인 이동)만 호출자가 `min_fraction` 으로 낮춘다.
DEFAULT_MIN_FRACTION = 0.95


class BackendUnavailable(RuntimeError):
    """백엔드가 아직 구현되지 않았거나 사용할 수 없을 때."""


class PreconditionFailed(RuntimeError):
    """백엔드가 **현재 상태에서 그 명령을 받을 수 없다**고 거절했을 때.

    `BackendUnavailable` 과 구분하는 이유는 오류 코드가 달라야 하기 때문이다.
    세션 상태 기계가 전이를 거부한 것은 실행이 중단된 것(`EXECUTION_ABORTED`)이
    아니라 **아무것도 실행되지 않은 것**이며, 클라이언트의 대응도 다르다 — 재시도가
    아니라 상태를 먼저 맞춰야 한다.
    """


def requires_move_group(op: OperationConfig) -> bool:
    """이 연산이 MoveGroup 클라이언트를 필요로 하는지 (설계서 6.8).

    **설정의 백엔드 선언으로 판별한다** — ``backend.method`` 는 ``MoveGroupClient`` 의
    메서드 이름이고, ``backend.topic`` 은 명령 토픽 발행이다. 코드에 연산 이름 목록을
    두면 연산을 늘릴 때마다 두 곳을 고쳐야 하고, 한쪽을 잊으면 멀쩡한 연산이 ``503``
    으로 거부된다.
    """
    return bool(op.backend.get('method'))


def requires_session_control(op: OperationConfig) -> bool:
    """이 연산이 `session_control_node` 를 필요로 하는지 (설계서 6.8).

    ``backend.session_control`` 은 그 노드의 서비스 이름이다. :func:`requires_move_group`
    과 같은 이유로 연산 이름 목록이 아니라 설정의 선언으로 판별한다.
    """
    return bool(op.backend.get('session_control'))


def validate_operation_config(op: OperationConfig) -> None:
    """연산 정의가 백엔드를 구동할 수 있는지 검사한다 — **기동 시점에** 호출한다.

    설정 스키마(pydantic)로는 표현할 수 없는 **백엔드 쪽 요구**를 본다. 어떤 연산이
    무엇을 요구하는지는 핸들러를 가진 이 모듈이 안다.

    이 검사가 없으면 목표 표가 빠진 설정으로도 트윈이 정상 기동하고 ``/health`` 도
    정상이며 카탈로그에도 연산이 보인다 — 호출해 봐야 ``EXECUTION_ABORTED`` 로
    알게 된다. 설정 오류는 기동 시점에 드러나야 한다 (설계서 2.6).

    Raises:
        ValueError: 정의가 백엔드를 구동할 수 없을 때. 호출자가 기동 실패로 바꾼다.
    """
    labels = op.backend.get('labels')

    # 레시피는 **기동 때 한 번 뽑아 본다** — 범위가 뒤집혔거나 `in:` 이 없는 물체를 가리키거나
    # `min_separation` 을 못 지키는 레시피를 첫 호출(수집 루프가 이미 돈 뒤)이 아니라 여기서 잡는다.
    for scene_name, recipe in scene_recipes(op).items():
        try:
            _sample_scene(recipe if isinstance(recipe, dict) else {}, 0)
        except (ValueError, TypeError) as exc:
            raise ValueError(f"operation '{op.name}': scene recipe {scene_name!r}: {exc}") from exc

    if op.name in _SERVICE_BACKED_OPERATIONS:
        for key in ('service', 'service_type'):
            if not op.backend.get(key):
                raise ValueError(f"operation '{op.name}' requires 'backend.{key}'")

    if op.name in _TARGET_BACKED_OPERATIONS:
        if not (isinstance(labels, list) and labels):
            raise ValueError(
                f"operation '{op.name}' requires a non-empty 'backend.labels' list, "
                f'got {labels!r}'
            )
        for key in ('topic', 'topic_type', 'result_variable'):
            if not op.backend.get(key):
                raise ValueError(f"operation '{op.name}' requires 'backend.{key}'")

    if labels is None:
        return
    if not isinstance(labels, list):
        raise ValueError(f"operation '{op.name}': backend.labels must be a list")

    for raw in labels:
        if not isinstance(raw, str) or not raw.strip():
            raise ValueError(
                f"operation '{op.name}': backend.labels entries must be non-empty strings, "
                f'got {raw!r}'
            )
        # 숫자를 여기 두면 안 된다 — 그리퍼에 종속이라 `GripperNode` 의
        # `targets` 파라미터가 갖는다 (rdfp_msgs/msg/GripperCommand.msg 참조).
        if isinstance(raw, dict):
            raise ValueError(
                f"operation '{op.name}': backend.labels takes symbols, not specs"
            )


def _require_finite_number(raw: Any, what: str) -> float:
    """유한한 실수인지 확인한다 — bool 은 숫자로 받지 않는다."""
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f'{what} must be a number, got {raw!r}')
    if not math.isfinite(float(raw)):
        raise ValueError(f'{what} is not finite: {raw!r}')
    return float(raw)


def validate_inputs(op_name: str, inputs: dict[str, Any],
                    op: Optional[OperationConfig] = None) -> None:
    """연산 인자를 로봇 도메인 규칙으로 검증한다 (설계서 6.9).

    **세션 생성 전에** 호출되어야 한다. JSON Schema 로는 표현하기 어려운 규칙
    (quaternion 정규화 등)을 여기서 본다. 검증 없이 MoveIt 까지 보내면 수 초 뒤에
    불친절한 메시지로 실패하고, 그 사이 자원이 잠긴다.

    Args:
        op_name: 연산 이름.
        inputs: 검증할 입력.
        op: 연산 정의. 설정에 의존하는 검사(그리퍼 목표 목록 등)에만 쓰이며,
            없으면 그 검사를 건너뛴다.

    Raises:
        ValueError: 인자가 규칙을 만족하지 않을 때. 호출자가 ``400`` 으로 바꾼다.
    """
    if op_name == 'move_to_named_target':
        target = inputs.get('target')
        if not isinstance(target, str) or not target:
            raise ValueError("input 'target' (SRDF group_state name) is required")

    elif op_name == 'move_to_joints':
        _require_joint_values(inputs.get('joints'))

    elif op_name == 'move_linear':
        _require_pose(inputs.get('pose'))
        _min_fraction(inputs)

    elif op_name == 'move_gripper_to_target':
        _require_gripper_target(inputs.get('target'), op)

    elif op_name == 'stop_episode':
        _require_outcome(inputs.get('outcome'))
        _require_metadata(inputs.get('metadata'))

    elif op_name == 'set_policy_active':
        if not isinstance(inputs.get('active'), bool):
            raise ValueError("input 'active' (true to enable, false to disable) must be a boolean")

    raw = inputs.get('velocity_scaling')
    if raw is not None and not isinstance(raw, (int, float)):
        raise ValueError('velocity_scaling must be a number')

    duration = inputs.get('max_duration_sec')
    if duration is not None and (not isinstance(duration, (int, float)) or duration <= 0):
        raise ValueError('max_duration_sec must be a positive number')

    settle = inputs.get('settle_timeout_sec')
    if settle is not None:
        if _require_finite_number(settle, 'settle_timeout_sec') < 0:
            raise ValueError(f'settle_timeout_sec must be zero or positive, got {settle!r}')


def dispatch(runtime: 'RobotTwinRuntime', client: Optional[Any], op: OperationConfig,
             session: Session, *, timeout: float) -> dict[str, Any]:
    """연산 이름으로 백엔드를 골라 실행한다.

    Args:
        runtime: 상태 캐시·세션 접근을 위한 런타임.
        client: ``MoveGroupClient`` 구현. 준비 전이면 ``None``.
        op: 연산 정의.
        session: 실행 중인 세션.
        timeout: 이 호출의 상한(초).

    Returns:
        ``outputs`` 로 쓸 dict.

    Raises:
        BackendUnavailable: 미구현 연산이거나 백엔드가 없을 때.
        TimeoutError: 상한을 넘겼을 때.
    """
    handler = _HANDLERS.get(op.name)
    if handler is None:
        raise BackendUnavailable(
            f"operation '{op.name}' has no backend wired; "
            'see docs/twin/로봇_트윈_설계서.md chapter 9'
        )
    return handler(runtime, client, op, session, timeout)


# ----------------------------------------------------------------------
# arm — 사용 가능한 백엔드
# ----------------------------------------------------------------------

def _move_to_named_target(runtime: 'RobotTwinRuntime', client: Optional[Any],
                          op: OperationConfig, session: Session,
                          timeout: float) -> dict[str, Any]:
    """SRDF named target 으로 이동한다 — `move_to_named_target_async` 를 쓴다."""
    if client is None:
        raise BackendUnavailable('MoveGroup client is not ready')

    target = session.inputs.get('target')
    if not isinstance(target, str) or not target:
        raise ValueError("input 'target' (SRDF group_state name) is required")

    # externally_spun=True 는 필수다 — executor 가 다른 스레드에서 spin 중임을
    # 알려야 스트리밍 구현이 자체 spin 을 시도하지 않는다 (설계서 2.3).
    future = client.move_to_named_target_async(
        target, velocity_scaling=_scaling(session, 'velocity_scaling'),
        externally_spun=True, on_execution_start=_execution_recorder(runtime, session)
    )
    _await(future, timeout=timeout, what=f"move_to_named_target('{target}')")
    executed_until = time.time()
    settle = _settle(runtime, session, timeout=timeout)
    outputs = _motion_outputs(runtime, closed_loop=_is_closed_loop(runtime), settle=settle)
    _attach_durations(outputs, session, executed_until)
    _attach_operation_id(outputs, session)
    # 목표 관절값은 방금 이동이 읽어 둔 SRDF 캐시에서 꺼낸다 — 새 조회를 하지 않는다.
    lookup = getattr(client, 'cached_named_target_values', None)
    goal = lookup(target) if callable(lookup) else None
    _attach_goal_error(outputs, joint_error=_joint_goal_error(outputs, goal))
    return outputs


def _move_to_joints(runtime: 'RobotTwinRuntime', client: Optional[Any],
                    op: OperationConfig, session: Session,
                    timeout: float) -> dict[str, Any]:
    """관절 목표값으로 이동한다 — `move_to_joints_async` 를 쓴다."""
    if client is None:
        raise BackendUnavailable('MoveGroup client is not ready')

    joints = _require_joint_values(session.inputs.get('joints'))
    future = client.move_to_joints_async(
        joints, velocity_scaling=_scaling(session, 'velocity_scaling'), externally_spun=True,
        on_execution_start=_execution_recorder(runtime, session)
    )
    _await(future, timeout=timeout, what=f'move_to_joints({len(joints)} joints)')
    executed_until = time.time()
    settle = _settle(runtime, session, timeout=timeout)
    outputs = _motion_outputs(runtime, closed_loop=_is_closed_loop(runtime), settle=settle)
    _attach_durations(outputs, session, executed_until)
    _attach_operation_id(outputs, session)
    _attach_goal_error(outputs, joint_error=_joint_goal_error(outputs, joints))
    return outputs


def _resolve_frame(runtime: 'RobotTwinRuntime', pose: dict,
                   frame: Optional[str]) -> dict:
    """`frame` 이 EE 프레임이면 **tip link 지령으로 옮긴다.**

    데카르트 목표는 MoveIt 그룹의 tip link 기준으로 해석되는데, 상태 변수 `ee_pose` 는
    EE 프레임(펑션베이는 `grasp_center`)을 가리킨다. 그 값을 그대로 목표로 넣으면
    **149 mm 어긋난 곳으로 간다** — 에러가 아니라 "왜 여기로 가지" 로 나타난다.

    `frame` 을 생략하면 **설정의 `ee_frame`** 을 쓴다. `ee_pose` 를 읽어 그대로 넣는
    것이 가장 흔한 사용이라 그쪽을 기본으로 둔다. tip 기준 좌표를 직접 아는 호출자는
    `frame` 에 tip 프레임 이름을 준다. **아는 이름이 아니면 거절한다** — 변환할 수
    없는 프레임을 조용히 통과시키면 다시 149 mm 문제가 된다.
    """
    moveit = runtime.config.moveit
    target = frame or moveit.ee_frame or moveit.tip_frame
    if target == moveit.tip_frame:
        return pose
    if target != moveit.ee_frame:
        known = [moveit.tip_frame] + ([moveit.ee_frame] if moveit.ee_frame else [])
        raise ValueError(f'unknown frame {target!r}; this twin knows {known}')

    from robot_control.moveit.utils import tip_pose_for_ee

    translation, rotation = runtime.lookup_tip_to_ee()
    position = pose['position']
    orientation = pose['orientation']
    tip_position, tip_rotation = tip_pose_for_ee(
        (position['x'], position['y'], position['z']),
        (orientation['x'], orientation['y'], orientation['z'], orientation['w']),
        translation, rotation)
    return {'position': dict(zip('xyz', tip_position)),
            'orientation': dict(zip('xyzw', tip_rotation))}


def _move_linear(runtime: 'RobotTwinRuntime', client: Optional[Any],
                 op: OperationConfig, session: Session,
                 timeout: float) -> dict[str, Any]:
    """Cartesian 직선 경로로 이동한다 — `follow_trajectory_async` 를 쓴다.

    ``fraction`` 을 ``outputs`` 에 담는다. 계획 비율이 ``min_fraction``(기본
    :data:`DEFAULT_MIN_FRACTION`)에 못 미치면 실행하지 않고 ``PLANNING_FAILED`` 로 끝난다.
    그 이상에서 ``fraction < 1.0`` 을 성공으로 볼지는 **클라이언트가 판단**한다 (설계서 6.14).
    """
    if client is None:
        raise BackendUnavailable('MoveGroup client is not ready')

    pose = _require_pose(session.inputs.get('pose'))
    pose = _resolve_frame(runtime, pose, session.inputs.get('frame'))
    waypoints = [_to_ros_pose(pose)]

    kwargs: dict[str, Any] = {'externally_spun': True,
                              'velocity_scaling': _scaling(session, 'velocity_scaling'),
                              'fraction_threshold': _min_fraction(session.inputs),
                              'on_execution_start': _execution_recorder(runtime, session)}
    for key in ('max_step', 'jump_threshold'):
        if session.inputs.get(key) is not None:
            kwargs[key] = float(session.inputs[key])

    future = client.follow_trajectory_async(waypoints, **kwargs)
    result = _await(future, timeout=timeout, what='move_linear')
    executed_until = time.time()

    settle = _settle(runtime, session, timeout=timeout)
    outputs = _motion_outputs(runtime, closed_loop=_is_closed_loop(runtime), settle=settle)
    _attach_durations(outputs, session, executed_until)
    _attach_operation_id(outputs, session)
    fraction = getattr(result, 'fraction', None)
    if fraction is not None:
        outputs['fraction'] = float(fraction)
    if _goal_error_meaningful(outputs):
        _attach_goal_error(outputs, pose_error=_tip_pose_error(runtime, client, pose))
    return outputs


# ----------------------------------------------------------------------
# gripper — 사용 가능한 백엔드
# ----------------------------------------------------------------------

def gripper_labels(op: OperationConfig) -> list:
    """설정이 허용하는 그리퍼 심볼 목록.

    **숫자는 여기 없다.** 목표 폭(m) 은 그리퍼에 종속이라 `GripperNode` 의
    `targets` 파라미터가 갖는다 — 트윈은 어떤 의도를 보낼
    수 있는지만 안다(2026-09-01 결정, `GripperCommand.msg` 참조).

    목록을 설정에 두는 이유는 `/operations` 카탈로그의 enum 이 여기서 파생되기
    때문이다. 에이전트는 그 목록을 보고 값을 고른다 — 코드에 목표 이름을 두면
    설정만 고쳐서 늘릴 수 없다.
    """
    labels = op.backend.get('labels')
    return [str(v) for v in labels] if isinstance(labels, list) else []


def _make_command(node: Any, label: str) -> Any:
    """``rdfp_msgs/GripperCommand`` 메시지를 만든다.

    ROS 의존성을 이 함수 하나에 가둔다 — 호출 흐름(예산 배분, 결과 해석)은 ROS 없이
    테스트할 수 있어야 한다.

    **심볼만 싣는다.** 숫자는 `GripperNode` 가 자기 `targets` 로 푼다.
    """
    from rdfp_msgs.msg import GripperCommand

    msg = GripperCommand()
    # **stamp 를 반드시 채운다.** 저장기가 에피소드를 timestamp로 자르므로, 비워 두면
    # 이 명령이 epoch 0 에 적재되어 어느 에피소드에도 속하지 않는다.
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.goal = str(label)
    return msg


def _send_gripper_command(runtime: 'RobotTwinRuntime', op: OperationConfig, *,
                          label: str, timeout: float) -> dict[str, Any]:
    """명령 토픽에 발행하고 **`at_goal` 이 설 때까지** 기다린다.

    액션을 직접 부르지 않는 이유는 두 가지다 (설계서 6.14).

    1. 액션 goal 전송은 서비스라 **rosbag2 가 기록하지 못한다.** 토픽으로 흘려야
       학습 데이터의 action 채널이 남는다.
    2. 그리퍼를 직접 다루는 주체를 ``GripperNode`` 하나로 모아야 상태 채널
       (``/gripper_states``)이 생성기마다 갈리지 않는다.

    결과는 ``backend.result_variable`` 이 가리키는 상태 변수(``/gripper_states``)로
    받는다. 이 변수는 기동 시점부터 구독되어 있으므로 **발행 직후의 결과를 놓치지
    않는다** — 호출 때마다 구독을 만들면 DDS 매칭 전에 결과가 지나가 버린다.

    **"갱신됨"을 완료로 삼지 않는다.** 이 채널은 주기 발행이라 명령과 무관하게 세대가
    올라간다 — 세대만 보면 다음 틱에 곧바로 성공을 돌려주고 그리퍼는 아직 움직이지도
    않았다. 대신 ``goal`` 이 이번 명령과 같고 ``at_goal`` 이 참인 스냅샷을 기다린다.
    판정식(open/close 는 목표 자세 도달, grasp 는 물림)은 ``GripperNode`` 가 이미
    적용했으므로 여기서 다시 따지지 않는다.

    Returns:
        결과 필드를 그대로 담은 dict. 오차를 근거로 성패를 뒤집지 않는다 (설계서 6.7).

    Raises:
        BackendUnavailable: 퍼블리셔나 결과 변수가 준비되지 않았을 때.
        TimeoutError: 예산 안에 결과가 오지 않았을 때.
    """
    topic = op.backend.get('topic')
    publisher = runtime.command_publisher(topic) if topic else None
    if publisher is None:
        raise BackendUnavailable(f"operation '{op.name}' has no publisher for topic {topic!r}")

    entry = runtime.variables.entry(op.backend.get('result_variable') or '')
    if entry is None:
        raise BackendUnavailable(
            f"operation '{op.name}': backend.result_variable is not a declared variable"
        )

    deadline = time.monotonic() + timeout
    _wait_for_subscriber(publisher, deadline, op.name, topic, timeout)
    # 발행 **전에** 현재 세대를 기록한다. 발행 이전 스냅샷은 이전 명령의 것이므로
    # goal 이 우연히 같아도 (같은 목표를 두 번 보내면 그렇다) 자기 것으로 삼지 않는다.
    before = _snapshot_gen(entry)
    node = runtime._node  # noqa: SLF001 — 런타임 내부 협력자다
    publisher.publish(_make_command(node, label))

    while True:
        snap = entry.snapshot
        if snap is not None and snap.gen != before:
            # `Snapshot.msg` 는 원본 ROS 메시지다 — 변환하지 않고 그대로 들고 있다
            # (설계서 2.2).
            state = snap.msg
            if str(getattr(state, 'goal', '')) == str(label) and bool(state.at_goal):
                return {'goal': str(state.goal), 'width': float(state.width),
                        'stalled': bool(state.stalled), 'at_goal': True}
        _remaining(deadline, f"{op.name} at_goal on '{topic}'", timeout)
        time.sleep(0.02)


def _wait_for_subscriber(publisher: Any, deadline: float, name: str, topic: str,
                         budget: float) -> None:
    """명령 토픽에 **구독자가 붙을 때까지** 기다린다 — 연산 예산 안에서.

    퍼블리셔를 기동 시점에 만들어 두어도 DDS 매칭에는 시간이 걸린다. 트윈이 뜨자마자
    (실측 0.28 초 뒤) 들어온 첫 그리퍼 명령이 그리퍼 노드에 **닿지 않고 사라졌고**,
    증상은 `at_goal` 시간 초과뿐이었다(2026-12-09, 노드 로그에 수신 기록 없음).
    volatile 토픽이라 매칭 전에 낸 메시지는 되살릴 길이 없으므로 **내기 전에** 기다린다.

    예산이 다 가도록 구독자가 없으면 그리퍼 노드가 없는 것이다 — `at_goal` 시간 초과로
    뭉뚱그리지 않고 그 이유로 실패한다.
    """
    while publisher.get_subscription_count() == 0:
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f"operation '{name}': nobody subscribes '{topic}' within {budget}s "
                '(is the gripper node running?)')
        time.sleep(0.02)


def _snapshot_gen(entry: Any) -> Any:
    """결과 변수의 현재 세대. 스냅샷이 없으면 ``None``."""
    snap = entry.snapshot
    return None if snap is None else snap.gen


def _remaining(deadline: float, what: str, budget: float) -> float:
    """예산의 남은 시간을 돌려준다. 이미 소진했으면 기다리지 않고 실패한다."""
    remaining = deadline - time.monotonic()
    if remaining <= 0.0:
        raise TimeoutError(f"no time left for '{what}' within {budget}s")
    return remaining


def _move_gripper_to_target(runtime: 'RobotTwinRuntime', client: Optional[Any],
                            op: OperationConfig, session: Session,
                            timeout: float) -> dict[str, Any]:
    """이름 붙은 그리퍼 목표로 이동한다 — **심볼만 보낸다.**

    숫자(목표 폭)는 `GripperNode` 의 `targets` 파라미터가 갖는다. 그리퍼가 바뀌면
    그쪽만 고치면 되고, 트윈 설정과 데이터셋은 그대로다.
    """
    del client  # MoveGroup 을 쓰지 않는다
    target = session.inputs.get('target')
    labels = gripper_labels(op)
    if not isinstance(target, str) or target not in labels:
        available = ', '.join(sorted(labels)) or '(none configured)'
        raise BackendUnavailable(
            f"unknown gripper target {target!r}; configured targets: {available}"
        )

    outputs = _send_gripper_command(runtime, op, label=target, timeout=timeout)
    return {'target': target, **outputs}


# ----------------------------------------------------------------------
# 미구현 — 설계서 9장의 격차
# ----------------------------------------------------------------------

# ----------------------------------------------------------------------
# scene — 백엔드별 scene_state_node 에 명령 토픽으로 보낸다
# ----------------------------------------------------------------------

def scene_recipes(op: OperationConfig) -> dict[str, Any]:
    """`reset_scene` 의 scene 레시피 표. 설정이 단일 출처다."""
    recipes = op.backend.get('scenes')
    return recipes if isinstance(recipes, dict) else {}


def _sample_scene(recipe: dict[str, Any], seed: int) -> list[dict[str, Any]]:
    """레시피에서 물체 배치를 뽑는다.

    **무작위 추출은 트윈이 한다.** 백엔드 노드가 뽑으면 (1) 같은 seed 로도 백엔드마다
    다른 배치가 나오고, (2) 트윈이 실제 배치를 몰라 에피소드 metadata 에 남길 수 없다.

    각 축은 숫자(고정) 또는 ``[최소, 최대]`` (균등 추출)다. `random.Random(seed)` 를
    쓰므로 같은 seed 는 같은 배치를 준다 — 다만 **재현의 근거는 seed 가 아니라 반환된
    배치 자체**다. 추출 방식이 바뀌면 같은 seed 가 다른 결과를 낸다.

    레시피에 ``min_separation``(m)이 있으면 모든 물체 쌍의 x·y 중심 거리가 그 이상이 될
    때까지 다시 뽑는다. 두 물체에 **같은 범위**를 주어 자리가 서로 바뀔 수 있게 할 때
    필요하다 — 범위가 겹치면 물체끼리 파고들 수 있기 때문이다. ``max_separation``(m)은 반대로
    모든 쌍의 중심 거리 **상한**이다 — 범위의 대각선과 별도로 물체 사이 거리를 묶어 둔다
    (펑션베이 peg 왕복의 이송 거리; 범위를 넓혀도 이 값은 그대로 지켜진다).

    ``in: <이름>`` 또는 ``in: [이름, …]`` 을 가진 물체는 좌표가 아니라 **어느 물체에 꽂혀
    시작하는가**로 놓는다(펑션베이 peg — 구멍 · 트레이 중 하나). 다른 물체를 다 뽑은 뒤 후보
    중 하나를 고르고 그 xy 를 그대로 쓴다(z 는 레시피 값, 없으면 0 — 높이는 scene 노드가
    정한다). 그 물체는 꽂힌 자리와 겹치는 것이 정상이므로 `min_separation` 에서 빠진다.
    고른 자리는 결과의 ``in`` 에 남는다. 한 자리에 둘을 꽂지 않는다.
    """
    rng = random.Random(seed)
    specs = recipe.get('objects') or []
    free_specs, hosted_specs = _split_hosted(specs)
    min_separation = recipe.get('min_separation')
    max_separation = recipe.get('max_separation')
    if min_separation is None and max_separation is None:
        free = _sample_objects(rng, free_specs)
    else:
        gap = 0.0 if min_separation is None else _require_finite_number(
            min_separation, 'min_separation')
        reach = math.inf if max_separation is None else _require_finite_number(
            max_separation, 'max_separation')
        if reach < gap:
            raise ValueError(f'max_separation {reach} m is below min_separation {gap} m')
        # 조건을 어기는 배치는 통째로 다시 뽑는다(rejection sampling). 같은 rng 를 이어 쓰므로
        # 같은 seed 는 여전히 같은 배치를 준다. 한도를 넘으면 레시피가 성립하지 않는 것이다.
        for _ in range(_MAX_PLACEMENT_ATTEMPTS):
            free = _sample_objects(rng, free_specs)
            if _separated(free, gap, reach):
                break
        else:
            raise ValueError(f'could not place objects {_MAX_PLACEMENT_ATTEMPTS} times with '
                             f'min_separation {gap} m / max_separation {reach} m; '
                             'adjust the ranges or the separations')
    if not hosted_specs:
        return free
    by_name = {o['name']: o for o in free}
    hosted = _place_hosted(rng, hosted_specs, by_name)
    # 레시피 순서를 지킨다 — 응답 · metadata 를 읽는 사람이 레시피와 맞춰 본다.
    placed = {**by_name, **{o['name']: o for o in hosted}}
    return [placed[_spec_name(spec, index)] for index, spec in enumerate(specs)]


def _spec_name(spec: dict[str, Any], index: int) -> str:
    return str(spec.get('name') or f"{spec.get('type', 'object')}_{index}")


def _split_hosted(specs: list[dict[str, Any]]) -> tuple[list, list]:
    """`in:` 이 없는 물체와 있는 물체로 나누고, `in:` 의 모양을 확인한다."""
    free, hosted = [], []
    for index, spec in enumerate(specs):
        if 'in' not in spec:
            free.append(spec)
            continue
        name = _spec_name(spec, index)
        for axis in ('x', 'y'):
            if axis in spec:
                raise ValueError(f"{name}: 'in' places it by its host; do not also give {axis}")
        hosts = spec['in'] if isinstance(spec['in'], list) else [spec['in']]
        if not hosts or not all(isinstance(h, str) and h for h in hosts):
            raise ValueError(f"{name}: 'in' must be an object name or a list of names, "
                             f"got {spec['in']!r}")
        hosted.append(spec)
    if hosted and not all(spec.get('name') for spec in specs):
        # `in:` 은 이름으로 자리를 가리킨다 — 이름 없는 물체는 가리킬 수도, 순서를 맞출 수도 없다.
        raise ValueError("a recipe that uses 'in' must name every object")
    free_names = {_spec_name(spec, i) for i, spec in enumerate(specs) if 'in' not in spec}
    for index, spec in enumerate(specs):
        if 'in' in spec:
            hosts = spec['in'] if isinstance(spec['in'], list) else [spec['in']]
            unknown = sorted(set(hosts) - free_names)
            if unknown:
                raise ValueError(f"{_spec_name(spec, index)}: 'in' names {unknown}, which are not "
                                 f'placed by coordinates in this recipe ({sorted(free_names)})')
    return free, hosted


def _place_hosted(rng: 'random.Random', specs: list[dict[str, Any]],
                  placed: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    """`in:` 물체마다 후보 중 아직 빈 자리 하나를 골라 그 xy 에 놓는다."""
    taken: set = set()
    out: list[dict[str, Any]] = []
    for spec in specs:
        name = str(spec.get('name') or spec.get('type', 'object'))
        hosts = spec['in'] if isinstance(spec['in'], list) else [spec['in']]
        free = [h for h in hosts if h not in taken]
        if not free:
            raise ValueError(f"{name}: every host in {hosts} is already taken")
        host = free[0] if len(free) == 1 else rng.choice(free)
        taken.add(host)
        position = placed[host]['position']
        out.append({
            'name': name,
            'type': str(spec.get('type', 'box')),
            'dimensions': [float(v) for v in (spec.get('size') or [])],
            'position': {'x': position['x'], 'y': position['y'],
                         'z': _sample_axis(rng, spec.get('z', 0.0), f'{name}.z')},
            **_sample_yaw(rng, spec, name),
            'in': host,
        })
    return out


# `min_separation` 을 지키는 배치를 찾을 때까지 다시 뽑는 최대 횟수.
_MAX_PLACEMENT_ATTEMPTS = 1000


def _sample_objects(rng: 'random.Random', specs: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """레시피의 물체마다 축과 yaw 를 한 번씩 뽑는다."""
    out: list[dict[str, Any]] = []
    for index, spec in enumerate(specs):
        name = spec.get('name') or f"{spec.get('type', 'object')}_{index}"
        out.append({
            'name': str(name),
            'type': str(spec.get('type', 'box')),
            'dimensions': [float(v) for v in (spec.get('size') or [])],
            'position': {axis: _sample_axis(rng, spec.get(axis, 0.0), f'{name}.{axis}')
                         for axis in ('x', 'y', 'z')},
            **_sample_yaw(rng, spec, name),
        })
    return out


def _separated(objects: list[dict[str, Any]], gap: float, reach: float = math.inf) -> bool:
    """모든 물체 쌍의 x·y 중심 거리가 `gap` 이상 `reach` 이하인가."""
    for i, a in enumerate(objects):
        for b in objects[i + 1:]:
            pa, pb = a['position'], b['position']
            distance = math.hypot(pa['x'] - pb['x'], pa['y'] - pb['y'])
            if distance < gap or distance > reach:
                return False
    return True


def _sample_yaw(rng: 'random.Random', spec: dict[str, Any], name: str) -> dict[str, Any]:
    """레시피의 `yaw`(**도**)를 뽑아 자세로 만든다. 없으면 회전 없음이다.

    위치만 흩어 놓으면 물체가 늘 같은 방향을 보므로, 파지 자세가 **한 번도 안 바뀐다** —
    학습 데이터로도 검사로도 다양성이 없다. 축은 z 하나다: 탁자 위 물체를 옆으로 눕히는
    것은 배치가 아니라 다른 작업이고, 위에서 잡는 경로가 성립하지 않는다.

    **대칭을 넘겨 뽑지 않는다.** 정육면체는 90° 마다 같은 모양이라 [0, 360) 으로 뽑으면
    같은 자세를 네 번 세는 셈이고, 실린더는 어떤 각도든 같아 뽑을 의미가 없다. 범위는
    레시피가 정한다 — 정육면체면 [0, 90] 이다.

    돌려주는 dict 에는 `orientation`(ROS xyzw)과 사람이 읽을 `yaw_deg` 가 함께 들어간다.
    호출자(`outputs.objects`)가 그대로 받아 에피소드 metadata 로 쓰므로, 재현의 근거인
    쿼터니언과 눈으로 확인할 각도를 같이 남긴다.
    """
    raw = spec.get('yaw')
    if raw is None:
        return {'yaw_deg': 0.0,
                'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}}
    degrees = _sample_axis(rng, raw, f'{name}.yaw')
    half = math.radians(degrees) / 2.0
    return {'yaw_deg': degrees,
            'orientation': {'x': 0.0, 'y': 0.0,
                            'z': math.sin(half), 'w': math.cos(half)}}


def _sample_axis(rng: 'random.Random', raw: Any, what: str) -> float:
    """숫자면 그대로, ``[최소, 최대]`` 면 그 구간에서 균등 추출한다."""
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        return float(raw)
    if isinstance(raw, (list, tuple)) and len(raw) == 2:
        low, high = (_require_finite_number(v, what) for v in raw)
        if low > high:
            raise ValueError(f'{what}: range is inverted ({low} > {high})')
        return rng.uniform(low, high)
    raise ValueError(f'{what} must be a number or a [min, max] pair, got {raw!r}')


def _reset_scene(runtime: 'RobotTwinRuntime', client: Optional[Any],
                 op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """scene 을 레시피대로 새로 만든다.

    저수준 spawn/remove 를 열지 않고 레시피 이름 하나로 받는 이유는, scene 구성 로직이
    클라이언트로 새어 나가면 **"어떤 배치였는지"가 데이터셋 밖에 남기** 때문이다.

    ``outputs.objects`` 가 실제 배치이며 **이것이 재현의 근거다.** seed 만 남기면
    추출 방식이 바뀌는 순간 재현이 깨진다 — 호출자는 이 값을 `stop_episode` 의
    metadata 로 넘겨 에피소드에 붙인다.
    """
    recipes = scene_recipes(op)
    name = session.inputs.get('scene')
    recipe = recipes.get(name) if isinstance(name, str) else None
    if recipe is None:
        raise ValueError(f"unknown scene {name!r}; declared: {sorted(recipes)}")

    seed = session.inputs.get('seed')
    seed = 0 if seed is None else int(seed)
    objects = _sample_scene(recipe, seed)

    result = _send_scene_command(runtime, op, scene=str(name), seed=seed, objects=objects,
                                 timeout=timeout)
    return {'scene': name, 'seed': seed, 'objects': objects, **result}


def _send_scene_command(runtime: 'RobotTwinRuntime', op: OperationConfig, *, scene: str,
                        seed: int, objects: list[dict[str, Any]],
                        timeout: float) -> dict[str, Any]:
    """scene 리셋 서비스를 호출하고 응답을 돌려준다.

    **예전에는 명령 토픽 + 결과 토픽 쌍이었다.** 근거는 "결과를 서비스 응답으로만
    받으면 rosbag2 에 남지 않는다" 였는데, 두 토픽 다 `recording_topics.list` 에 없어
    **애초에 기록되지 않았다.** 근거가 사라지자 남은 것은 비용뿐이었다 — 결과 변수를
    선언하고, 세대(gen)를 스냅샷하고, 20 ms 마다 폴링하는 코드.

    배치의 출처 추적은 이 함수의 호출자가 `outputs.objects` 를 에피소드 metadata 로
    넘기는 경로로 한다. 물리 시뮬레이터에서는 **명령한 배치와 실제 안착 위치가
    다르므로** 재현의 근거는 어차피 실제 위치(`/scene/objects`)여야 한다.
    """
    def fill(request: Any) -> None:
        request.scene = str(scene)
        request.seed = int(seed)
        request.objects = [_make_scene_object(o) for o in objects]

    response = _call_operation_service(
        runtime, op, fill, timeout=timeout,
        absent="scene reset service '{service}' is not available; is the scene node running?")
    if not response.success:
        raise BackendUnavailable(
            f'scene reset failed: {response.message or "unknown"}')
    return {'applied_count': int(response.applied_count)}


def _call_operation_service(runtime: 'RobotTwinRuntime', op: OperationConfig,
                            fill: Callable[[Any], None], *, timeout: float, absent: str) -> Any:
    """연산의 ``backend.service`` 를 한 번 부르고 응답을 돌려준다.

    Args:
        fill: 요청 객체를 채우는 함수.
        absent: 서버가 없을 때의 메시지. ``{service}`` 를 서비스 이름으로 바꾼다.

    Raises:
        BackendUnavailable: 설정이 비었거나 서버가 없거나 응답이 없을 때.
        TimeoutError: 상한 안에 응답이 오지 않을 때.
    """
    service = op.backend.get('service')
    type_name = op.backend.get('service_type')
    if not service or not type_name:
        raise BackendUnavailable(
            f"operation '{op.name}': backend.service / backend.service_type are required")
    try:
        client = runtime.service_client(service, type_name)
    except ValueError as exc:
        raise BackendUnavailable(f"operation '{op.name}': {exc}") from exc
    if not client.service_is_ready():
        raise BackendUnavailable(absent.format(service=service))

    request = client.srv_type.Request()
    fill(request)
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done():
        _remaining(deadline, f"{op.name} response from '{service}'", timeout)
        time.sleep(0.02)
    response = future.result()
    if response is None:
        raise BackendUnavailable(f"operation '{op.name}': '{service}' returned no response")
    return response


def _make_scene_object(spec: dict[str, Any]) -> Any:
    """레시피 추출 결과 하나를 `rdfp_msgs/SceneObject` 로 만든다."""
    from rdfp_msgs.msg import SceneObject

    obj = SceneObject()
    obj.name = spec['name']
    obj.type = spec['type']
    obj.dimensions = [float(v) for v in spec['dimensions']]
    position = spec['position']
    obj.pose.position.x = float(position['x'])
    obj.pose.position.y = float(position['y'])
    obj.pose.position.z = float(position['z'])
    # 계약은 ROS xyzw 다. 레시피에 `yaw` 가 없으면 `_sample_yaw` 가 단위 쿼터니언을 넣는다.
    quat = spec.get('orientation') or {'w': 1.0}
    obj.pose.orientation.x = float(quat.get('x', 0.0))
    obj.pose.orientation.y = float(quat.get('y', 0.0))
    obj.pose.orientation.z = float(quat.get('z', 0.0))
    obj.pose.orientation.w = float(quat.get('w', 1.0))
    return obj


# ----------------------------------------------------------------------
# 세션 / 에피소드 경계 — session_control_node 의 클라이언트로 동작한다
# ----------------------------------------------------------------------

def session_control_unavailable(runtime: 'RobotTwinRuntime') -> Optional[str]:
    """세션 연산을 지금 할 수 없는 이유. 할 수 있으면 ``None``.

    런타임의 전제 조건 검사(세션 생성 전, ``503``)와 :func:`_session_client`(호출 직전)가
    같은 판정과 같은 문장을 쓰도록 한 곳에 둔다.
    """
    try:
        client = runtime.session_control()
    except Exception as exc:  # 판정 함수가 예외를 내면 API 가 500 으로 응답한다
        return f'session_control client could not be created: {exc}'
    if client is None:
        return ('session/episode operations are not available; '
                'they are provided by the `rdfp` collection layer, which is not installed')
    if not client.is_ready():
        return ('session_control_node is not available; start the collection layer '
                '(`ros2 launch rdfp rdfp_collect.launch.py backend:=<name>`)')
    return None


def _session_client(runtime: 'RobotTwinRuntime') -> Any:
    """준비된 `SessionControlClient` 를 돌려준다.

    런타임이 세션을 만들기 전에 같은 판정으로 이미 거절하므로(``503``), 여기 걸리는 것은
    **검사와 호출 사이에 노드가 사라진** 경우뿐이다.

    Raises:
        PreconditionFailed: 수집 계층(`rdfp`)이 설치되지 않았거나 `session_control_node`
            가 없을 때. 아무것도 실행되지 않았으므로 ``EXECUTION_ABORTED`` 가 아니라
            ``PRECONDITION_FAILED`` 다.
    """
    reason = session_control_unavailable(runtime)
    if reason is not None:
        raise PreconditionFailed(reason)
    return runtime.session_control()


def _call_session(future: Any, *, timeout: float, what: str) -> None:
    """세션 서비스 호출 결과를 확인한다.

    서비스는 예외를 던지지 않고 ``(success, message)`` 를 돌려준다. 여기서 success 는
    **명령 수용 여부**이며 작업의 성패가 아니다 — 상태 기계가 전이를 거부하면
    False 가 오고, 그 사유를 그대로 올려야 클라이언트가 원인을 안다.

    Raises:
        PreconditionFailed: 서버가 거부했을 때. 런타임이 ``PRECONDITION_FAILED``
            로 바꾼다 (설계 초안 §4.2).
        BackendUnavailable: 응답 자체가 없을 때.
        TimeoutError: 상한 내에 끝나지 않았을 때.
    """
    response = _await(future, timeout=timeout, what=what)
    if response is None:
        raise BackendUnavailable(f'{what}: no response from session_control_node')
    if not response.success:
        raise PreconditionFailed(f'{what} rejected: {response.message or "invalid command"}')


def _start_session(runtime: 'RobotTwinRuntime', client: Optional[Any],
                   op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """세션을 연다. ``task_label`` 을 함께 설정한다.

    라벨을 별도 연산으로 두지 않고 여기서 받는 이유는, 빈 라벨로 시작하면 **그
    세션의 모든 에피소드 행에 빈 라벨이 박히고 기록이 끝난 뒤에는 재import 로도
    고칠 수 없기** 때문이다 (bag 안의 `/session` 메시지가 이미 비어 있다).

    순서가 중요하다 — `set_task_label` 은 `IN_EPISODE` 에서 거부되므로 `IDLE` 일 때
    먼저 부른다.
    """
    sc = _session_client(runtime)
    deadline = time.monotonic() + timeout

    task_label = session.inputs.get('task_label')
    if task_label is not None:
        remaining = _remaining(deadline, 'set_task_label', timeout)
        _call_session(sc.set_task_label_async(str(task_label)),
                      timeout=remaining, what='set_task_label')

    remaining = _remaining(deadline, 'start_session', timeout)
    _call_session(sc.start_session_async(), timeout=remaining, what='start_session')
    return {'task_label': '' if task_label is None else str(task_label)}


def _stop_session(runtime: 'RobotTwinRuntime', client: Optional[Any],
                  op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """세션을 닫는다. `IN_EPISODE` 였다면 에피소드도 함께 닫힌다.

    노드가 (IN_SESSION → IDLE) 을 2회 발행하므로 구독자가 두 전이를 순서대로
    관찰한다 — 수집 루프가 시작 전에 이것을 한 번 부르면 이전 실행이 남긴 열린
    에피소드가 정리된다 (멱등한 시작).
    """
    _call_session(_session_client(runtime).stop_session_async(),
                  timeout=timeout, what='stop_session')
    return {}


def _start_episode(runtime: 'RobotTwinRuntime', client: Optional[Any],
                   op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """에피소드를 연다. `IN_SESSION` 에서만 허용된다."""
    _call_session(_session_client(runtime).start_episode_async(),
                  timeout=timeout, what='start_episode')
    return {}


#: 에피소드 metadata 의 시연 출처 키와 트윈의 값. 정본은 수집 계층의 `rdfp.episode_metadata` 인데
#: 제어 계층은 그것을 import 할 수 없어(`test_layer_boundary`) 문자열을 그대로 적는다.
DEMONSTRATION_SOURCE_KEY = 'demonstration_source'
DEMONSTRATION_SOURCE_TWIN = 'twin'


def _stop_episode(runtime: 'RobotTwinRuntime', client: Optional[Any],
                  op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """에피소드를 닫고 성패·부가정보를 함께 남긴다.

    두 값은 `SessionCommand` 로 발행되어 rosbag2 에 기록되고, 후처리 시 `sessions`
    테이블의 `success` / `metadata` 가 된다. 서비스 응답으로만 주고받으면 기록되지
    않아 데이터셋에 남지 않는다.

    **트윈은 이 연산을 자동으로 부르지 않는다.** 작업이 끝났든 실패했든 에피소드를
    닫는 것은 클라이언트의 역할이다 — 자동 수집에서 실패는 정상 경로이므로(파지
    실패도 학습 데이터다) 트윈이 판단하면 유효한 실패 에피소드를 잘라먹는다.
    """
    outcome = session.inputs.get('outcome')
    # 시연 출처는 **트윈이 스스로** 싣는다 — 수집 스택의 기본값은 하나뿐이라 같은 스택에
    # teleop 이 함께 붙으면 구분이 안 된다. 클라이언트가 주면 그쪽이 이긴다.
    metadata = dict(session.inputs.get('metadata') or {})
    metadata.setdefault(DEMONSTRATION_SOURCE_KEY, DEMONSTRATION_SOURCE_TWIN)
    _call_session(
        _session_client(runtime).stop_episode_async(
            outcome='' if outcome is None else str(outcome),
            metadata=json.dumps(metadata)),
        timeout=timeout, what='stop_episode')
    return {'outcome': '' if outcome is None else str(outcome)}


# ----------------------------------------------------------------------
# 정책 — 학습된 정책(추론 노드)을 켜고 끈다
# ----------------------------------------------------------------------

def _set_policy_active(runtime: 'RobotTwinRuntime', client: Optional[Any],
                       op: OperationConfig, session: Session, timeout: float) -> dict[str, Any]:
    """추론 노드의 켜기 서비스(``std_srvs/SetBool``)를 부른다.

    트윈은 정책을 모른다 — 서비스 이름과 타입은 설정(``backend.service``)이 갖고, 켜는 조건
    (배치 규약 대조 · 관절 상태 수신)은 노드가 판정한다. 노드가 거절하면 그 사유를
    ``PRECONDITION_FAILED`` 로 올린다 — 실행된 것이 없고, 대개 기다렸다 다시 부르면 된다
    (카메라 주기 측정 중).

    **켜져 있는 동안 팔은 정책이 움직인다.** 트윈의 팔 연산을 함께 부르면 같은 컨트롤러 토픽을
    두고 싸운다 — 끄고 나서 부른다.
    """
    active = bool(session.inputs.get('active'))
    response = _call_operation_service(
        runtime, op, lambda request: setattr(request, 'data', active), timeout=timeout,
        absent="policy service '{service}' is not available; is the inference node running?")
    if not response.success:
        verb = 'enable' if active else 'disable'
        raise PreconditionFailed(f'policy {verb} rejected: {response.message or "no reason given"}')
    return {'active': active, 'message': str(response.message)}


_HANDLERS: dict[str, Callable[..., dict[str, Any]]] = {
    'move_to_named_target': _move_to_named_target,
    'move_to_joints': _move_to_joints,
    'move_linear': _move_linear,
    'move_gripper_to_target': _move_gripper_to_target,
    'reset_scene': _reset_scene,
    'start_session': _start_session,
    'stop_session': _stop_session,
    'start_episode': _start_episode,
    'stop_episode': _stop_episode,
    'set_policy_active': _set_policy_active
}


# ----------------------------------------------------------------------
# 공통 헬퍼
# ----------------------------------------------------------------------

def _await(future: Any, *, timeout: float, what: str) -> Any:
    """``Future`` 완료를 기다린다.

    **spin 하지 않는다** — executor 가 별도 스레드에서 이미 돌고 있으므로 여기서
    spin 하면 중복 실행이 된다 (설계서 2.3).

    Raises:
        TimeoutError: 상한 내에 끝나지 않았을 때.
    """
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= deadline:
            future.cancel()
            raise TimeoutError(f'{what} did not finish within {timeout}s')
        time.sleep(0.02)

    exc = future.exception()
    if exc is not None:
        raise exc
    return future.result()


def _scaling(session: Session, key: str) -> Optional[float]:
    """속도·가속 스케일링 인자를 안전 상한으로 clamp 한다 (설계서 6.10)."""
    raw = session.inputs.get(key)
    if raw is None:
        return None
    return max(0.01, min(1.0, float(raw)))


def _require_gripper_target(raw: Any, op: Optional[OperationConfig]) -> str:
    """그리퍼 목표 이름을 검증한다 — 설정에 정의된 목표만 받는다.

    ``inputs_schema`` 의 ``enum`` 으로도 걸리지만 ``jsonschema`` 는 선택적
    의존성이라 미설치 환경에서는 스키마 검증이 통째로 생략된다. 알 수 없는 목표가
    실행 단계까지 가서 ``EXECUTION_ABORTED`` 로 끝나지 않도록 여기서 ``400`` 으로
    끊는다.
    """
    if not isinstance(raw, str) or not raw:
        raise ValueError("input 'target' (gripper target name) is required")
    if op is None:
        return raw
    labels = gripper_labels(op)
    if labels and raw not in labels:
        available = ', '.join(sorted(labels))
        raise ValueError(f"unknown target '{raw}'; available targets: {available}")
    return raw


def _require_outcome(raw: Any) -> str:
    """`stop_episode` 의 성패 값을 검증한다.

    생략하면 '판정 없음'이며 실패가 아니다 — teleop 처럼 판정 수단이 없는 경로가
    그렇다. `bool` 을 쓰지 않는 이유는 그 세 번째 상태를 표현할 수 없기 때문이다.
    """
    if raw is None:
        return ''
    if not isinstance(raw, str) or raw not in ('', 'success', 'failure'):
        raise ValueError(
            f"'outcome' must be omitted or one of 'success' / 'failure', got {raw!r}")
    return raw


def _require_metadata(raw: Any) -> Optional[dict[str, Any]]:
    """`stop_episode` 의 부가 정보를 검증한다.

    **JSON object 여야 한다** — DB 의 jsonb 컬럼에 그대로 들어가므로 배열이나
    스칼라면 에피소드마다 형태가 달라져 조회(`metadata->>'seed'`)가 성립하지 않는다.
    HTTP 로는 객체를 그대로 받고(이중 인코딩을 요구하지 않는다), 서비스로 보낼 때
    문자열로 만든다.
    """
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError(f"'metadata' must be a JSON object, got {type(raw).__name__}")
    try:
        json.dumps(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"'metadata' is not JSON-serialisable: {exc}") from None
    return raw


def _require_joint_values(raw: Any) -> dict[str, float]:
    """관절 목표값 입력을 검증한다 — 로봇에 닿기 전에 거른다 (설계서 6.9).

    관절 **이름**이 planning group 에 속하는지는 검사하지 않는다. 트윈은 그룹의
    관절 목록을 갖고 있지 않으므로, 그룹 밖 관절이 섞이면 MoveIt 계획 단계에서
    실패한다 (예: ``panda_arm`` 목표에 ``panda_finger_joint1`` 을 섞는 경우).
    """
    if not isinstance(raw, dict) or not raw:
        raise ValueError("input 'joints' must be a non-empty {joint_name: radians} object")

    values: dict[str, float] = {}
    for name, value in raw.items():
        if not isinstance(name, str) or not name:
            raise ValueError(f'invalid joint name: {name!r}')
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"joints['{name}'] must be a number, got {value!r}")
        if not math.isfinite(float(value)):
            raise ValueError(f"joints['{name}'] is not finite: {value!r}")
        values[name] = float(value)
    return values


def _require_pose(raw: Any) -> dict[str, Any]:
    """pose 입력을 검증한다 — 로봇에 닿기 전에 거른다 (설계서 6.9)."""
    if not isinstance(raw, dict):
        raise ValueError("input 'pose' must be an object with 'position' and 'orientation'")

    pos = raw.get('position') or {}
    ori = raw.get('orientation') or {}
    for axis in ('x', 'y', 'z'):
        if not isinstance(pos.get(axis), (int, float)):
            raise ValueError(f"pose.position.{axis} must be a number")
    for axis in ('x', 'y', 'z', 'w'):
        if not isinstance(ori.get(axis), (int, float)):
            raise ValueError(f"pose.orientation.{axis} must be a number (ROS order x,y,z,w)")

    norm = math.sqrt(sum(float(ori[a]) ** 2 for a in ('x', 'y', 'z', 'w')))
    if not math.isclose(norm, 1.0, abs_tol=1e-3):
        raise ValueError(f'pose.orientation must be a unit quaternion (norm={norm:.6f})')
    return raw


def _min_fraction(inputs: dict[str, Any]) -> float:
    """`move_linear` 의 최소 계획 비율. 없으면 :data:`DEFAULT_MIN_FRACTION` 이다.

    ``0`` 은 받지 않는다 — 한 점도 계획되지 않은 경로까지 실행으로 넘겨 ``COMPLETED`` 가
    된다. ``jsonschema`` 가 없으면 스키마의 범위 검사가 통째로 생략되므로 여기서도 본다.
    """
    raw = inputs.get('min_fraction')
    if raw is None:
        return DEFAULT_MIN_FRACTION
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not 0.0 < raw <= 1.0:
        raise ValueError(f"input 'min_fraction' must be a number in (0, 1], got {raw!r}")
    return float(raw)


def _to_ros_pose(raw: dict[str, Any]) -> Any:
    """검증된 dict 를 ``geometry_msgs/Pose`` 로 바꾼다."""
    from geometry_msgs.msg import Pose

    pose = Pose()
    pos, ori = raw['position'], raw['orientation']
    pose.position.x, pose.position.y, pose.position.z = (
        float(pos['x']), float(pos['y']), float(pos['z'])
    )
    pose.orientation.x, pose.orientation.y = float(ori['x']), float(ori['y'])
    pose.orientation.z, pose.orientation.w = float(ori['z']), float(ori['w'])
    return pose


def _is_closed_loop(runtime: 'RobotTwinRuntime') -> bool:
    """JGPC 스트리밍은 open loop 다 — 정상 종료가 도달을 보장하지 않는다."""
    return runtime.config.moveit.move_group_mode == 'jtc'


def _execution_recorder(runtime: 'RobotTwinRuntime', session: Session) -> Callable[[Any], None]:
    """이동이 실행을 시작하는 순간 세션에 궤적 길이와 시작 timestamp를 적는 콜백 (설계서 6.3 · 6.6 · 6.7).

    MoveGroup 클라이언트가 계획을 끝내고 궤적을 넘기기 직전에 executor · 스트리밍 스레드에서 부른다.
    진행률 · 409 의 예상 잔여 시간 · 결과의 실제 소요 시간이 이 값에서 나온다.
    """
    def _on_start(info: Any) -> None:
        # 식별자는 궤적 길이와 따로 적는다 — 길이가 비정상이라 시간 정보를 버려도, 어느 궤적을
        # 실행했는지는 남아야 한다.
        operation_id = getattr(info, 'operation_id', None)
        if isinstance(operation_id, str) and operation_id:
            runtime.sessions.update(session.id, operation_id=operation_id)
        duration = getattr(info, 'duration_sec', None)
        if not isinstance(duration, (int, float)) or not math.isfinite(duration) or duration < 0:
            return
        runtime.sessions.update(session.id, planned_duration_ms=round(duration * 1000.0),
                                execution_started_at=time.time())
    return _on_start


def _attach_durations(outputs: dict[str, Any], session: Session, executed_until: float) -> None:
    """``planned_duration_ms`` · ``actual_duration_ms`` 를 싣는다 (설계서 6.7).

    실제 소요 시간은 실행 시작부터 실행 완료(백엔드가 끝을 보고한 timestamp)까지다 — 계획 시간과 정착
    대기는 들어 있지 않다. 실행을 시작하지 않았으면(알림이 없었으면) 둘 다 싣지 않는다.
    """
    if session.planned_duration_ms is None or session.execution_started_at is None:
        return
    outputs['planned_duration_ms'] = session.planned_duration_ms
    outputs['actual_duration_ms'] = max(0, round((executed_until - session.execution_started_at) * 1000.0))


def _attach_operation_id(outputs: dict[str, Any], session: Session) -> None:
    """실행한 궤적의 ``operation_id`` 를 싣는다 — 모르면 싣지 않는다.

    `_attach_durations` 와 나눈 이유: 그쪽은 실행 시작 알림이 없거나 궤적 길이가 비정상이면 일찍
    돌아간다. 같은 함수에 넣으면 그때 식별자도 함께 사라진다. 수집 클라이언트는 이 값이 없으면
    가릴 연산을 지목할 수 없으므로 그 에피소드를 실패로 닫는다
    (docs/learning/바로잡기_시연_수집_설계.md §3.3 · §4.2).
    """
    if session.operation_id:
        outputs['operation_id'] = session.operation_id


# 정착 대기를 워치독 시한보다 이만큼 먼저 끝낸다(초). 결과를 만들 시간을 남겨, 대기가
# 시한을 다 쓰고 연산이 `TIMEOUT` 으로 끝나는 일을 막는다.
_SETTLE_DEADLINE_MARGIN_SEC = 0.25


def _settle_timeout(runtime: 'RobotTwinRuntime', session: Session) -> float:
    """이번 호출의 정착 대기 시간(초). 입력이 없으면 설정 기본값이다."""
    raw = session.inputs.get('settle_timeout_sec')
    if raw is not None:
        return float(raw)
    settle = getattr(runtime.config.moveit, 'settle', None)
    return float(getattr(settle, 'timeout_sec', 0.0) or 0.0)


def _settle(runtime: 'RobotTwinRuntime', session: Session, *,
            timeout: float) -> Optional['SettleResult']:
    """실행 종료 뒤 팔이 멈출 때까지 기다린다 (설계서 6.7 "정착 대기").

    대기 시간이 0 이면 아무것도 하지 않고 ``None`` 을 돌려준다 — 그때 결과에는
    ``settled`` 가 실리지 않는다. 대기는 연산 시한(``timeout`` = 워치독 시한) 안에서만
    하며, 그동안 세션은 ``phase: SETTLING`` 이다. 취소나 세션 종료가 오면 바로 끝낸다.
    """
    wanted = _settle_timeout(runtime, session)
    if wanted <= 0.0:
        return None

    from robot_twin.settle import SettleResult, wait_until_settled

    entry = runtime.variables.entry('ee_pose')
    if entry is None:
        # 판정할 근거가 없다 — 정착을 주장하지 않는다.
        return SettleResult(False)

    elapsed = time.time() - session.started_at
    budget = min(wanted, timeout - elapsed - _SETTLE_DEADLINE_MARGIN_SEC)
    if budget <= 0.0:
        return SettleResult(False)

    if not session.cancel_requested:
        runtime.sessions.update(session.id, phase=Phase.SETTLING)
    cfg = runtime.config.moveit.settle
    return wait_until_settled(
        entry, timeout_sec=budget, position_tol_m=cfg.position_tol_m,
        orientation_tol_rad=cfg.orientation_tol_rad, quiet_sec=cfg.quiet_sec,
        should_stop=lambda: session.cancel_requested or session.is_terminal)


def _goal_error_meaningful(outputs: dict[str, Any]) -> bool:
    """``goal_error`` 가 도달 정도를 말하는가.

    정착을 판정했으면 스택과 무관하게 그렇다. 대기를 요청했는데 정착하지 못했으면
    JTC 여도 싣지 않는다. 대기를 요청하지 않았으면 closed loop(JTC)일 때만이다 —
    JGPC 는 반환 시점에 팔이 아직 움직이고 있을 수 있다.
    """
    settled = outputs.get('settled')
    if settled is not None:
        return bool(settled)
    return bool(outputs.get('closed_loop'))


def _motion_outputs(runtime: 'RobotTwinRuntime', *, closed_loop: bool,
                    settle: Optional['SettleResult'] = None) -> dict[str, Any]:
    """이동 연산의 공통 ``outputs`` 를 만든다 (설계서 6.7).

    측정은 상태 캐시의 최신 스냅샷을 쓴다 — 별도 조회를 하지 않으므로 추가 지연이
    없다. 다만 종료 시점과 정확히 일치하지 않으므로 ``measured_age_ms`` 로
    신선도를 함께 드러낸다. 정착 대기를 했으면 그 판정(또는 만료) 시점의 값이다.
    """
    outputs: dict[str, Any] = {'closed_loop': closed_loop}
    if settle is not None:
        outputs['settled'] = settle.settled
        if settle.settled and settle.settle_ms is not None:
            outputs['settle_ms'] = settle.settle_ms

    for name, key in (('ee_pose', 'final_pose'), ('joint_states', 'final_joints')):
        entry = runtime.variables.entry(name)
        if entry is None or entry.snapshot is None:
            continue
        try:
            outputs[key] = entry.value()
        except Exception:
            continue
        status = entry.status()
        if status.age_ms is not None:
            outputs['measured_age_ms'] = max(outputs.get('measured_age_ms', 0), status.age_ms)

    return outputs


def _attach_goal_error(outputs: dict[str, Any], *, joint_error: Optional[float] = None,
                       pose_error: Optional[tuple[float, float]] = None) -> None:
    """``goal_error`` 를 ``outputs`` 에 붙인다 (설계서 6.7).

    **closed loop(JTC)이거나 정착을 판정했을 때만 붙인다** (:func:`_goal_error_meaningful`).
    JGPC 는 명령 발행을 끝낸 시점에 결과를 만들고 그때 팔이 아직 움직이고 있을 수 있어,
    정착을 기다리지 않은 오차는 도달 정도를 나타내지 못한다. 구할 수 있는 항목만 싣고,
    하나도 없으면 키 자체를 두지 않는다. 트윈은 이 값으로 ``COMPLETED`` 를 뒤집지 않는다.
    """
    if not _goal_error_meaningful(outputs):
        return
    error: dict[str, Any] = {}
    if joint_error is not None:
        error['joint_max_rad'] = joint_error
    if pose_error is not None:
        error['position_m'], error['orientation_rad'] = pose_error
    if error:
        outputs['goal_error'] = error


def _joint_goal_error(outputs: dict[str, Any],
                      goal: Optional[dict[str, float]]) -> Optional[float]:
    """목표 관절값과 ``final_joints`` 의 차 중 최댓값(rad). 비교할 수 없으면 ``None``.

    목표에 있는 관절이 측정값에 하나라도 없거나 숫자가 아니면 ``None`` 이다 — 일부
    관절만으로 최댓값을 내면 빠진 관절의 오차가 숨는다.
    """
    if not goal:
        return None
    measured = (outputs.get('final_joints') or {}).get('position')
    if not isinstance(measured, dict):
        return None
    worst = 0.0
    for name, target in goal.items():
        value = measured.get(name)
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
        worst = max(worst, abs(float(value) - float(target)))
    return worst


def _tip_pose_error(runtime: 'RobotTwinRuntime', client: Any,
                    tip_goal: dict[str, Any]) -> Optional[tuple[float, float]]:
    """tip 지령 자세와 TF 로 읽은 현재 tip 자세의 차 `(위치 m, 회전 rad)`.

    ``ee_pose`` 변수와 비교하지 않는다 — 그 변수의 프레임은 백엔드마다 다르고(Isaac 은
    `panda_hand`, 펑션베이는 `grasp_center`) 트윈이 모르는 경우가 있어, tip 지령과 바로
    비교하면 고정 오프셋이 오차로 잡힌다. 지령이 이미 tip 기준(:func:`_resolve_frame`)이므로
    같은 프레임을 TF 에서 읽는다. 못 읽으면 ``None``.
    """
    base = getattr(client, 'frame_id', None)
    lookup = getattr(runtime, 'lookup_frame_pose', None)
    if not isinstance(base, str) or not callable(lookup):
        return None
    measured = lookup(base, runtime.config.moveit.tip_frame)
    if measured is None:
        return None
    position, rotation = measured
    goal_p, goal_q = tip_goal['position'], tip_goal['orientation']
    distance = math.dist(position, (goal_p['x'], goal_p['y'], goal_p['z']))
    return distance, _quaternion_angle(rotation, (goal_q['x'], goal_q['y'], goal_q['z'],
                                                  goal_q['w']))


def _quaternion_angle(a: tuple, b: tuple) -> float:
    """두 자세 사이의 회전각(rad, 0~π). 부호가 반대인 같은 회전은 0 이다."""
    norm_a = math.sqrt(sum(x * x for x in a))
    norm_b = math.sqrt(sum(x * x for x in b))
    dot = abs(sum(x * y for x, y in zip(a, b))) / (norm_a * norm_b)
    return 2.0 * math.acos(min(1.0, dot))


__all__ = ['BackendUnavailable', 'PreconditionFailed', 'dispatch', 'requires_move_group',
           'requires_session_control', 'session_control_unavailable', 'validate_inputs',
           'validate_operation_config']
