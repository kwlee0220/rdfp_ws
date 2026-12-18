from __future__ import annotations

from typing import Optional

from rclpy.node import Node
from rclpy.task import Future
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes, RobotTrajectory

from robot_control.errors import PlanningError
from robot_control.moveit.execution_start import ExecutionStartCallback
from robot_control.moveit.move_group_client import (
    DEFAULT_JOINT_TOLERANCE,
    DEFAULT_PLANNING_TIME,
    MOVE_GROUP_TIMEOUT_SEC,
    PLAN_TIMEOUT_SEC,
    TRAJECTORY_EXEC_TIMEOUT_SEC,
    CartesianPathResult,
    MoveGroupClient,
    planning_error,
)
from robot_control.moveit.motion_event_publisher import (
    OPERATION_CARTESIAN,
    OPERATION_JOINTS,
    OPERATION_NAMED_TARGET,
    RESULT_FAILED,
    MotionContext,
    MotionEventPublisher,
    OperationTarget,
)
from robot_control.moveit.motion_trajectory_publisher import MotionTrajectoryPublisher
from robot_control.moveit.trajectory_streamer import (
    COMMAND_FORMAT_FLOAT64_MULTI_ARRAY,
    DEFAULT_COMMAND_TOPIC,
    TrajectoryStreamer,
)


def _joint_target(trajectory, operation: str) -> OperationTarget:
    """계획된 궤적의 **마지막 경유점**을 관절 목표로 삼는다 (R2 의 해석된 목표).

    JTC 쪽은 `_complete_joint_values` 가 채운 dict 를 그대로 쓰지만, 스트리밍
    경로는 계획을 먼저 받으므로 궤적 끝점이 곧 **클라이언트가 겨냥한 관절 구성**이다.
    두 값은 계획 허용 오차 안에서 같고, 여기서는 추가 서비스 호출이 없다.
    """
    jt = trajectory.joint_trajectory if hasattr(trajectory, 'joint_trajectory') else trajectory
    last = jt.points[-1] if jt.points else None
    return OperationTarget(operation=operation, joint_names=tuple(jt.joint_names),
                           joint_values=tuple(last.positions) if last else ())


class MoveGroupJgpcClient(MoveGroupClient):
    """forward command 컨트롤러 환경용 :class:`MoveGroupClient` 구현.

    계획은 MoveIt 에 맡기고 **실행만 직접** 한다. 계획된 궤적의 각 point 를
    ``time_from_start`` 시점에 맞춰 ``std_msgs/Float64MultiArray`` 명령 토픽
    (기본 ``/panda_arm_controller/commands``)으로 발행한다. 즉
    ``JointTrajectoryController`` 가 컨트롤러 내부에서 하던 시간 보간을
    클라이언트가 대신 수행하는 구조다.

    ``position_controllers/JointGroupPositionController`` 처럼
    ``FollowJointTrajectory`` 액션을 제공하지 않는 컨트롤러
    (``panda_mock_jgpc.launch.py``) 를 위한 구현이다.

    .. warning::
        **open loop 다.** 명령을 발행할 뿐 컨트롤러의 도달 여부를 확인하지
        않으므로, 정상 반환이 목표 도달을 뜻하지 않는다. 또한 명령 배열에는
        관절 이름이 없어 **순서가 어긋나면 조용히 엉뚱한 관절이 움직인다**
        (순서는 컨트롤러의 ``joints`` 파라미터에서 자동 조회한다). 궤적의
        velocity/acceleration 필드는 사용하지 않고 position 만 발행한다.

    도달 확인이나 컨트롤러 수준 보간이 필요하면
    :class:`~robot_control.moveit.move_group_jtc_client.MoveGroupJtcClient` 를 쓴다.
    """

    def __init__(self, node: Node, *,
                 arm_command_topic: str = DEFAULT_COMMAND_TOPIC,
                 arm_command_joint_names: Optional[list[str]] = None,
                 arm_command_format: str = COMMAND_FORMAT_FLOAT64_MULTI_ARRAY,
                 gravity_compensator=None,
                 publish_rate: Optional[float] = None,
                 **kwargs) -> None:
        """JGPC 클라이언트를 초기화한다.

        Args:
            node: 서비스/액션 클라이언트를 올릴 ROS2 Node.
            arm_command_topic: ``std_msgs/Float64MultiArray`` 명령 토픽.
            arm_command_joint_names: 명령 배열의 joint 순서. ``None`` 이면 첫
                스트리밍 시 컨트롤러의 ``joints`` 파라미터에서 자동 조회한다.
            arm_command_format: 명령 메시지 형식. ``'float64_multi_array'`` (기본,
                ros2_control JGPC) 또는 ``'joint_state'`` (토픽 연동형 시뮬레이터).
                후자에서는 조회할 컨트롤러 노드가 없으므로
                ``arm_command_joint_names`` 를 함께 준다.
            publish_rate: 명령 발행 주기(Hz)의 **기본값**. 각 이동 메서드의
                ``publish_rate`` 인자가 이것보다 우선한다. ``None`` 이면 궤적의 원래
                point 시점을 그대로 따르는데, MoveIt 의 데카르트 궤적은 **10 Hz 로
                재샘플**되므로(TOTG `resample_dt=0.1`) 명령이 계단으로 나간다 —
                컨트롤러가 보간해 주는 JTC 와 달리 이 경로에는 보간할 주체가 없다.
                **접촉을 동반하는 정밀 작업에서는 그 계단이 실제로 문제가 된다**:
                여유 0.5 mm 짜리 구멍에 peg 을 넣을 때 10 Hz 로는 입구에서 튕겨
                나갔고 50 Hz 에서는 들어갔다 (2026-09-11 펑션베이 실측).
                보통 직접 주지 않고 백엔드 프로파일의 `arm_command.publish_rate` 가
                팩토리를 통해 채운다.
            gravity_compensator: :class:`robot_control.gravity.GravityCompensator` 또는
                ``None``. 주면 스트리밍하는 **모든 명령점**에 ``τ_g(q)/Kp`` 를 더해
                중력 처짐을 상쇄한다. 보통 직접 주지 않고
                :func:`robot_control.moveit.move_group_factory.create_move_group_client`
                가 백엔드 프로파일에서 채운다.
            **kwargs: :class:`MoveGroupClient` 생성자 인자.
        """
        super().__init__(node, **kwargs)
        # 스트리머는 아래(속성을 다 정한 뒤)에서 만든다.
        self._arm_command_topic = arm_command_topic
        self._arm_command_joint_names = arm_command_joint_names
        self._arm_command_format = arm_command_format
        self._gravity_compensator = gravity_compensator
        self._publish_rate = publish_rate
        self._streamer: Optional[TrajectoryStreamer] = None
        # R2 연산 이벤트. **계획 실패 전용이다** — 실행 결과는 스트리머가 낸다
        # (잘렸는지를 아는 자리가 거기뿐이다, R2 설계 §3.2).
        self._event_pub: Optional[MotionEventPublisher] = MotionEventPublisher(node)
        # 스트리머도 여기서 만든다 — 그 생성자가 R1 · R2 발행자를 만든다.
        # **처음 쓸 때 만들면 첫 메시지가 녹화에서 빠진다** (2026-12-18) — QoS 가 VOLATILE 이라
        # 막 생긴 발행자의 첫 메시지는 rosbag 구독이 아직 연결되기 전이면 그대로 사라진다. 트윈 기동 뒤
        # 첫 연산이 그렇게 bag 에서 빠져, 수집 회차의 첫 에피소드 레이블이 첫 이동 동안 시작 자세에 머물렀다.
        self._get_streamer()

    # ----- Lifecycle ------------------------------------------------------

    def _close_resources(self) -> None:
        """공통 리소스에 더해 스트리머(명령 퍼블리셔)를 정리한다."""
        if self._streamer is not None:
            try:
                self._streamer.close()
            except Exception:
                pass
        super()._close_resources()

    # ----- 실행 API 구현 (계획 → command 스트리밍) --------------------------

    def move_to_named_target(self, name: str, *,
                             velocity_scaling: Optional[float] = None,
                             planning_time: float = DEFAULT_PLANNING_TIME,
                             tolerance: float = DEFAULT_JOINT_TOLERANCE,
                             time_scaling: float = 1.0,
                             publish_rate: Optional[float] = None,
                             timeout: float = MOVE_GROUP_TIMEOUT_SEC) -> None:
        """named target 으로 이동한다 — 계획은 MoveIt, 실행은 command 스트리밍.

        발행한 point 개수가 필요하면 :meth:`move_to_named_target_streamed` 를
        직접 호출한다.
        """
        self.move_to_named_target_streamed(name, velocity_scaling=velocity_scaling,
                                           planning_time=planning_time, tolerance=tolerance,
                                           time_scaling=time_scaling, publish_rate=publish_rate,
                                           timeout=timeout)

    def move_to_named_target_async(self, name: str, *,
                                   velocity_scaling: Optional[float] = None,
                                   planning_time: float = DEFAULT_PLANNING_TIME,
                                   tolerance: float = DEFAULT_JOINT_TOLERANCE,
                                   time_scaling: float = 1.0,
                                   publish_rate: Optional[float] = None,
                                   externally_spun: bool = False,
                                   on_execution_start: Optional[ExecutionStartCallback] = None) -> Future:
        """:meth:`move_to_named_target` 의 비동기 버전.

        Returns:
            발행한 point 개수로 resolve 되는 ``Future``.
        """
        return self.move_to_named_target_streamed_async(
            name, velocity_scaling=velocity_scaling, planning_time=planning_time,
            tolerance=tolerance, time_scaling=time_scaling, publish_rate=publish_rate,
            externally_spun=externally_spun, on_execution_start=on_execution_start
        )

    def move_to_joints(self, joint_values: dict[str, float], *,
                       velocity_scaling: Optional[float] = None,
                       planning_time: float = DEFAULT_PLANNING_TIME,
                       tolerance: float = DEFAULT_JOINT_TOLERANCE,
                       time_scaling: float = 1.0,
                       publish_rate: Optional[float] = None,
                       timeout: float = MOVE_GROUP_TIMEOUT_SEC) -> None:
        """관절 목표값으로 이동한다 — 계획은 MoveIt, 실행은 command 스트리밍.

        **open loop 다.** 정상 반환은 명령을 다 발행했다는 뜻이지 목표에 도달했다는
        뜻이 아니다. 발행한 point 개수가 필요하면
        :meth:`move_to_joints_streamed` 를 직접 호출한다.
        """
        self.move_to_joints_streamed(joint_values, velocity_scaling=velocity_scaling,
                                     planning_time=planning_time, tolerance=tolerance,
                                     time_scaling=time_scaling, publish_rate=publish_rate,
                                     timeout=timeout)

    def move_to_joints_async(self, joint_values: dict[str, float], *,
                             velocity_scaling: Optional[float] = None,
                             planning_time: float = DEFAULT_PLANNING_TIME,
                             tolerance: float = DEFAULT_JOINT_TOLERANCE,
                             time_scaling: float = 1.0,
                             publish_rate: Optional[float] = None,
                             externally_spun: bool = False,
                             on_execution_start: Optional[ExecutionStartCallback] = None) -> Future:
        """:meth:`move_to_joints` 의 비동기 버전.

        Returns:
            발행한 point 개수로 resolve 되는 ``Future``.
        """
        return self.move_to_joints_streamed_async(
            joint_values, velocity_scaling=velocity_scaling, planning_time=planning_time,
            tolerance=tolerance, time_scaling=time_scaling, publish_rate=publish_rate,
            externally_spun=externally_spun, on_execution_start=on_execution_start
        )

    def move_to_joints_streamed(self, joint_values: dict[str, float], *,
                                velocity_scaling: Optional[float] = None,
                                planning_time: float = DEFAULT_PLANNING_TIME,
                                tolerance: float = DEFAULT_JOINT_TOLERANCE,
                                time_scaling: float = 1.0,
                                publish_rate: Optional[float] = None,
                                timeout: float = MOVE_GROUP_TIMEOUT_SEC,) -> int:
        """관절 목표값으로 이동하고 **발행한 point 개수**를 반환한다.

        :meth:`move_to_named_target_streamed` 의 값 지정 판이다.

        Args:
            joint_values: ``{관절이름: 라디안}``. planning group 에 속한 관절만 넣는다.
            velocity_scaling: 속도 스케일링 계수. ``None`` 이면 생성자 기본값 사용.
            planning_time: MoveGroup 계획 허용 시간(초).
            tolerance: 각 관절 목표의 허용 오차(라디안).
            time_scaling: 재생 시간 배율. ``2.0`` 이면 두 배 느리게 재생한다.
            publish_rate: 명령 발행 주기(Hz). ``None`` 이면 궤적의 원래 point 시점을
                따른다.
            timeout: 계획에 허용할 최대 시간(초). 스트리밍 시간은 궤적 길이가
                정하므로 여기에 포함되지 않는다.

        Returns:
            실제로 발행한 point 개수.
        """
        try:
            trajectory = self.plan_joints(joint_values, velocity_scaling=velocity_scaling,
                                          planning_time=planning_time, tolerance=tolerance,
                                          timeout=timeout)
        except Exception as exc:
            self._publish_failed(OperationTarget(operation=OPERATION_JOINTS),
                                 f'{type(exc).__name__}: {exc}')
            raise
        published = self.stream_trajectory(trajectory, time_scaling=time_scaling,
                                           publish_rate=publish_rate,
                                           target=_joint_target(trajectory, OPERATION_JOINTS))
        self._node.get_logger().info('Reached joint goal via command streaming')
        return published

    def move_to_joints_streamed_async(self, joint_values: dict[str, float], *,
                                      velocity_scaling: Optional[float] = None,
                                      planning_time: float = DEFAULT_PLANNING_TIME,
                                      tolerance: float = DEFAULT_JOINT_TOLERANCE,
                                      time_scaling: float = 1.0,
                                      publish_rate: Optional[float] = None,
                                      externally_spun: bool = False,
                                      on_execution_start: Optional[ExecutionStartCallback] = None) -> Future:
        """:meth:`move_to_joints_streamed` 의 비동기 버전.

        계획은 콜백 체인으로, 스트리밍은 별도 스레드에서 수행한다.

        Returns:
            발행한 point 개수로 resolve 되는 ``Future``.
        """
        self._require_open()
        result_future = Future()
        plan_future = self.plan_joints_async(joint_values, velocity_scaling=velocity_scaling,
                                             planning_time=planning_time, tolerance=tolerance,
                                             externally_spun=externally_spun)

        def _on_plan_done(future: Future) -> None:
            """계획 완료 콜백: 스트리밍 스레드로 넘긴다."""
            try:
                exc = future.exception()
                if exc is not None:
                    # 계획에서 끝났다 — `failed` 이고 짝 궤적이 없다 (R2 설계 §3.1).
                    self._publish_failed(OperationTarget(operation=OPERATION_JOINTS),
                                         f'{type(exc).__name__}: {exc}')
                    result_future.set_exception(exc)
                    return
                trajectory = future.result()
                stream_future = self._get_streamer().stream_async(
                    trajectory, time_scaling=time_scaling,
                    # R1 기록용 — 궤적에는 계획 단계에서 이미 반영돼 있다.
                    velocity_scaling=self._resolve_velocity_scaling(velocity_scaling),
                    publish_rate=self._rate(publish_rate),
                    externally_spun=externally_spun,
                    target=_joint_target(trajectory, OPERATION_JOINTS),
                    on_start=on_execution_start
                )
                stream_future.add_done_callback(_on_stream_done)
            except Exception as exc:
                result_future.set_exception(exc)

        def _on_stream_done(future: Future) -> None:
            """스트리밍 완료 콜백: 최종 결과를 result_future 에 설정."""
            try:
                exc = future.exception()
                if exc is not None:
                    result_future.set_exception(exc)
                    return
                self._node.get_logger().info('Reached joint goal via command streaming')
                result_future.set_result(future.result())
            except Exception as exc:
                result_future.set_exception(exc)

        plan_future.add_done_callback(_on_plan_done)
        return result_future

    def follow_trajectory(self, waypoints: list[Pose], *,
                          velocity_scaling: Optional[float] = None,
                          fraction_threshold: Optional[float] = None,
                          max_step: Optional[float] = None,
                          jump_threshold: Optional[float] = None,
                          time_scaling: float = 1.0,
                          publish_rate: Optional[float] = None,
                          timeout: float = PLAN_TIMEOUT_SEC + TRAJECTORY_EXEC_TIMEOUT_SEC) -> None:
        """카테시안 경로를 계획하고 command 스트리밍으로 실행한다.

        발행한 point 개수가 필요하면 :meth:`follow_trajectory_streamed` 를
        직접 호출한다.
        """
        self.follow_trajectory_streamed(waypoints, velocity_scaling=velocity_scaling,
                                        fraction_threshold=fraction_threshold, max_step=max_step,
                                        jump_threshold=jump_threshold, time_scaling=time_scaling,
                                        publish_rate=publish_rate, timeout=timeout)

    def follow_trajectory_streamed(self, waypoints: list[Pose], *,
                                   velocity_scaling: Optional[float] = None,
                                   fraction_threshold: Optional[float] = None,
                                   max_step: Optional[float] = None,
                                   jump_threshold: Optional[float] = None,
                                   time_scaling: float = 1.0,
                                   publish_rate: Optional[float] = None,
                                   timeout: float = PLAN_TIMEOUT_SEC + TRAJECTORY_EXEC_TIMEOUT_SEC
                                   ) -> int:
        """카테시안 경로를 계획하고 스트리밍 실행한 뒤 발행한 point 수를 반환한다.

        :meth:`MoveGroupJtcClient.follow_trajectory` 의 JGPC 판이다. 계획은
        ``GetCartesianPath`` 서비스로 동일하게 수행하고, 실행만
        ``ExecuteTrajectory`` 액션 대신 command 스트리밍으로 바꾼다.

        Args:
            waypoints: 통과할 카테시안 pose 목록.
            velocity_scaling: 속도 스케일링 계수. ``None`` 이면 생성자 기본값 사용.
            fraction_threshold: 계획된 경로의 최소 허용 비율. ``None`` 이면 기본값.
            max_step: 카테시안 보간 최대 단계 간격(미터). ``None`` 이면 기본값.
            jump_threshold: 관절 공간 점프 임계값. ``None`` 이면 기본값.
            time_scaling: 재생 시간 배율. ``2.0`` 이면 두 배 느리게 재생한다.
            timeout: 계획에 허용할 최대 시간(초). 스트리밍 시간은 궤적 길이가
                결정하므로 여기에 포함되지 않는다.

        Returns:
            실제로 발행한 point 개수.

        Raises:
            ValueError: waypoint 가 유효하지 않을 때.
            TimeoutError: 계획이 시간 초과될 때.
            PlanningError: 계획 비율이 임계값에 못 미칠 때 (`RuntimeError` 하위).
            RuntimeError: 클라이언트가 close() 되었을 때.
        """
        self._node.get_logger().info(
            f'Moving through {len(waypoints)} cartesian waypoints via command streaming...'
        )
        goal = OperationTarget(operation=OPERATION_CARTESIAN,
                               pose=waypoints[-1] if waypoints else None,
                               frame=self._tip_frame if waypoints else '')
        try:
            trajectory = self.plan_trajectory(waypoints, velocity_scaling=velocity_scaling,
                                              fraction_threshold=fraction_threshold,
                                              max_step=max_step,
                                              jump_threshold=jump_threshold, timeout=timeout)
        except Exception as exc:
            self._publish_failed(goal, f'{type(exc).__name__}: {exc}')
            raise
        published = self.stream_trajectory(trajectory, time_scaling=time_scaling,
                                           publish_rate=publish_rate, target=goal)
        self._node.get_logger().info(
            f'Cartesian path streaming done: {published} command(s)'
        )
        return published

    def follow_trajectory_async(self, waypoints: list[Pose], *,
                                velocity_scaling: Optional[float] = None,
                                fraction_threshold: Optional[float] = None,
                                max_step: Optional[float] = None,
                                jump_threshold: Optional[float] = None,
                                time_scaling: float = 1.0,
                                publish_rate: Optional[float] = None,
                                externally_spun: bool = False,
                                on_execution_start: Optional[ExecutionStartCallback] = None
                                ) -> Future:
        """:meth:`follow_trajectory` 의 비동기 버전.

        ``plan_trajectory_async`` → 계획 완료 콜백(검증/스케일링) → 스트리밍
        스레드 순으로 체인을 구성한다.

        Returns:
            :class:`CartesianPathResult` 로 resolve 되는 ``Future``. ``published`` 에
            발행한 point 개수가 실린다. **스트리밍은 open loop 라** ``fraction`` 은
            명령한 범위이지 도달한 범위가 아니다.
        """
        self._require_open()
        vs = self._resolve_velocity_scaling(velocity_scaling)
        ft = self._resolve_fraction_threshold(fraction_threshold)

        self._node.get_logger().info(
            f'Moving through {len(waypoints)} cartesian waypoints via streaming (async)...'
        )

        result_future = Future()
        goal = OperationTarget(operation=OPERATION_CARTESIAN,
                               pose=waypoints[-1] if waypoints else None,
                               frame=self._tip_frame if waypoints else '')
        # 계획 응답의 경로 비율. 스트리밍 결과에 실어 호출자가 부분 경로를 알게 한다.
        planned_fraction = 0.0
        plan_future = self.plan_trajectory_async(waypoints, max_step=max_step,
                                                 jump_threshold=jump_threshold)

        def _on_plan_done(future: Future) -> None:
            """계획 서비스 응답 콜백: 결과 검증 후 스트리밍 스레드로 넘긴다."""
            nonlocal planned_fraction
            try:
                exc = future.exception()
                if exc is not None:
                    # 계획에서 끝났다 — `failed` 이고 짝 궤적이 없다 (R2 설계 §3.1).
                    self._publish_failed(goal, f'{type(exc).__name__}: {exc}')
                    result_future.set_exception(exc)
                    return

                response = future.result()
                if response.error_code.val != MoveItErrorCodes.SUCCESS:
                    self._node.get_logger().error(
                        f'Path planning returned error code: {response.error_code.val}'
                    )
                    self._publish_failed(goal, f'error_code={response.error_code.val}')
                    result_future.set_exception(planning_error(
                        f'Path planning failed with error code: {response.error_code.val}',
                        response.error_code.val
                    ))
                    return

                if response.fraction < ft:
                    self._node.get_logger().error(
                        f'Path planning failed (fraction: {response.fraction})'
                    )
                    self._publish_failed(goal, f'fraction {response.fraction:.3f} < {ft:.3f}')
                    result_future.set_exception(PlanningError(
                        f'Path planning failed: only '
                        f'{response.fraction * 100:.1f}% of the path was planned'
                    ))
                    return

                self._node.get_logger().info(
                    f'Path planning successful (fraction: {response.fraction})'
                )
                planned_fraction = float(response.fraction)
                trajectory = response.solution
                if vs != 1.0:
                    trajectory = self.scale_trajectory_velocity(trajectory, vs)

                stream_future = self._get_streamer().stream_async(
                    trajectory, time_scaling=time_scaling,
                    velocity_scaling=vs,        # R1 기록용
                    publish_rate=self._rate(publish_rate),
                    externally_spun=externally_spun,
                    target=goal,
                    on_start=on_execution_start
                )
                stream_future.add_done_callback(_on_stream_done)
            except Exception as exc:
                result_future.set_exception(exc)

        def _on_stream_done(future: Future) -> None:
            """스트리밍 완료 콜백: 최종 결과를 result_future 에 설정."""
            try:
                exc = future.exception()
                if exc is not None:
                    result_future.set_exception(exc)
                    return
                published = future.result()
                self._node.get_logger().info(
                    f'Cartesian path streaming done: {published} point(s)'
                )
                result_future.set_result(CartesianPathResult(fraction=planned_fraction,
                                                             published=published))
            except Exception as exc:
                result_future.set_exception(exc)

        plan_future.add_done_callback(_on_plan_done)
        return result_future

    # ----- 스트리밍 기본기 --------------------------------------------------

    def _rate(self, publish_rate: Optional[float]) -> Optional[float]:
        """발행 주기를 정한다 — **호출 인자가 생성자 기본값을 이긴다.**

        ⚠️ **스트리밍 진입점이 넷이고 그중 셋은 비동기다.** 동기 경로
        (`stream_trajectory`)에만 기본값을 넣었다가 **비동기 경로 셋이 그대로 10 Hz 로
        나갔다** (2026-09-11). 트윈의 `move_linear` 가 그 비동기 경로라 "설정했는데 안
        먹는다" 가 됐고, `/health` 는 50 Hz 라고 보고하는데 팔은 뚝뚝 끊겨 움직였다 —
        **사람이 눈으로 보고 알려 줘서 찾았다.** 새 진입점을 만들면 여기를 거친다.
        """
        return self._publish_rate if publish_rate is None else publish_rate

    def stream_trajectory(self, trajectory: RobotTrajectory, *, time_scaling: float = 1.0,
                          velocity_scaling: float = 1.0,
                          publish_rate: Optional[float] = None,
                          externally_spun: bool = False,
                          target: Optional[OperationTarget] = None) -> int:
        """계획된 궤적을 컨트롤러의 Float64MultiArray 명령 토픽으로 발행한다(블로킹).

        ``JointTrajectoryController`` 가 컨트롤러 내부에서 하던 궤적 시간 보간을
        클라이언트가 대신 수행한다. 각 point 를 ``time_from_start`` 시점에 맞춰
        발행하므로 호출은 궤적 길이만큼 블로킹된다.

        Args:
            trajectory: :meth:`plan_named_target` / :meth:`plan_trajectory` 가
                반환한 궤적.
            time_scaling: 재생 시간 배율. ``2.0`` 이면 두 배 느리게 재생한다.
            externally_spun: Node 가 이미 다른 스레드에서 spin 중이면 ``True``.
                명령 배열 joint 순서를 컨트롤러에서 자동 조회할 때만 영향을 준다.

        Returns:
            실제로 발행한 point 개수.

        Raises:
            ValueError: 궤적이 비었거나 컨트롤러가 요구하는 joint 이 궤적에 없을 때.
            TimeoutError: joint 순서 자동 조회가 시간 초과될 때.
            RuntimeError: 클라이언트가 이미 close() 되었을 때.
        """
        self._require_open()
        return self._get_streamer().stream(trajectory, time_scaling=time_scaling,
                                           velocity_scaling=velocity_scaling,  # R1 기록용
                                           publish_rate=self._rate(publish_rate),
                                           externally_spun=externally_spun,
                                           target=target)

    def move_to_named_target_streamed(self, name: str, *,
                                      velocity_scaling: Optional[float] = None,
                                      planning_time: float = DEFAULT_PLANNING_TIME,
                                      tolerance: float = DEFAULT_JOINT_TOLERANCE,
                                      time_scaling: float = 1.0,
                                      publish_rate: Optional[float] = None,
                                      timeout: float = MOVE_GROUP_TIMEOUT_SEC,) -> int:
        """named target 으로 이동한다 — 계획은 MoveIt, 실행은 직접 스트리밍.

        :meth:`move_to_named_target` 의 JGPC 판이다. ``FollowJointTrajectory``
        액션을 쓰지 않으므로 ``position_controllers/JointGroupPositionController``
        같은 forward command 컨트롤러 환경에서 동작한다.

        Args:
            name: SRDF의 group_state 이름.
            velocity_scaling: 속도 스케일링 계수. ``None`` 이면 생성자 기본값 사용.
            planning_time: MoveGroup 계획 허용 시간(초).
            tolerance: 각 관절 목표의 허용 오차(라디안).
            time_scaling: 재생 시간 배율. ``2.0`` 이면 두 배 느리게 재생한다.
            timeout: SRDF 조회 + 계획에 허용할 최대 시간(초). 스트리밍 시간은
                궤적 길이에 의해 결정되므로 여기에 포함되지 않는다.

        Returns:
            실제로 발행한 point 개수.

        Raises:
            ValueError: ``name`` 이 유효하지 않거나 SRDF에 존재하지 않을 때.
            TimeoutError: SRDF 조회 또는 계획이 시간 초과될 때.
            PlanningError: 계획이 실패했을 때 (`RuntimeError` 하위).
            RuntimeError: 클라이언트가 close() 되었을 때.
        """
        try:
            trajectory = self.plan_named_target(name, velocity_scaling=velocity_scaling,
                                                planning_time=planning_time, tolerance=tolerance,
                                                timeout=timeout)
        except Exception as exc:
            self._publish_failed(OperationTarget(operation=OPERATION_NAMED_TARGET),
                                 f'{type(exc).__name__}: {exc}')
            raise
        published = self.stream_trajectory(
            trajectory, time_scaling=time_scaling, publish_rate=publish_rate,
            target=_joint_target(trajectory, OPERATION_NAMED_TARGET))
        self._node.get_logger().info(f'Reached named target "{name}" via command streaming')
        return published

    def move_to_named_target_streamed_async(self, name: str, *,
                                            velocity_scaling: Optional[float] = None,
                                            planning_time: float = DEFAULT_PLANNING_TIME,
                                            tolerance: float = DEFAULT_JOINT_TOLERANCE,
                                            time_scaling: float = 1.0,
                                            publish_rate: Optional[float] = None,
                                            externally_spun: bool = False,
                                            on_execution_start: Optional[ExecutionStartCallback] = None) -> Future:
        """:meth:`move_to_named_target_streamed` 의 비동기 버전.

        계획은 콜백 체인으로, 스트리밍은 별도 스레드에서 수행한다. Tk GUI 처럼
        호출 스레드를 블로킹할 수 없는 환경에서 사용한다.

        Args:
            name: SRDF의 group_state 이름.
            velocity_scaling: 속도 스케일링 계수. ``None`` 이면 생성자 기본값 사용.
            planning_time: MoveGroup 계획 허용 시간(초).
            tolerance: 각 관절 목표의 허용 오차(라디안).
            time_scaling: 재생 시간 배율.
            externally_spun: executor 가 다른 스레드에서 Node 를 spin 중이면 ``True``.

        Returns:
            발행한 point 개수로 resolve 되는 ``Future``.

        Raises:
            ValueError: ``name`` 이 유효하지 않을 때(즉시 발생).
            RuntimeError: 클라이언트가 이미 close() 되었을 때(즉시 발생).
        """
        self._require_open()
        result_future = Future()
        plan_future = self.plan_named_target_async(name, velocity_scaling=velocity_scaling,
                                                   planning_time=planning_time, tolerance=tolerance)

        def _on_plan_done(future: Future) -> None:
            """계획 완료 콜백: 스트리밍 스레드로 넘긴다."""
            try:
                exc = future.exception()
                if exc is not None:
                    # 계획에서 끝났다 — `failed` 이고 짝 궤적이 없다 (R2 설계 §3.1).
                    self._publish_failed(OperationTarget(operation=OPERATION_NAMED_TARGET),
                                         f'{type(exc).__name__}: {exc}')
                    result_future.set_exception(exc)
                    return
                trajectory = future.result()
                stream_future = self._get_streamer().stream_async(
                    trajectory, time_scaling=time_scaling,
                    # R1 기록용 — 궤적에는 계획 단계에서 이미 반영돼 있다.
                    velocity_scaling=self._resolve_velocity_scaling(velocity_scaling),
                    publish_rate=self._rate(publish_rate),
                    externally_spun=externally_spun,
                    target=_joint_target(trajectory, OPERATION_NAMED_TARGET),
                    on_start=on_execution_start
                )
                stream_future.add_done_callback(_on_stream_done)
            except Exception as exc:
                result_future.set_exception(exc)

        def _on_stream_done(future: Future) -> None:
            """스트리밍 완료 콜백: 최종 결과를 result_future 에 설정."""
            try:
                exc = future.exception()
                if exc is not None:
                    result_future.set_exception(exc)
                    return
                self._node.get_logger().info(f'Reached named target "{name}" via command streaming')
                result_future.set_result(future.result())
            except Exception as exc:
                result_future.set_exception(exc)

        plan_future.add_done_callback(_on_plan_done)
        return result_future

    def stop_streaming(self) -> None:
        """진행 중인 궤적 스트리밍을 중단시킨다. 스트리밍 중이 아니면 무시된다."""
        if self._streamer is not None:
            self._streamer.stop()

    def cancel(self) -> bool:
        """진행 중인 동작을 중단한다 (:meth:`MoveGroupClient.cancel` 구현).

        JGPC 는 명령 토픽 스트리밍으로 실행하므로 스트리밍을 멈추는 것이 곧 중단이다.
        계획 단계에서 MoveGroup 액션을 쓰는 경로도 있어 base 의 goal 취소도 함께
        수행한다.

        **주의**: 스트리밍을 멈추면 마지막으로 보낸 명령 위치에서 정지한다. 컨트롤러가
        그 목표를 유지하므로 감속 프로파일 없이 멈추는 셈이다.

        Returns:
            스트리밍이나 goal 중 하나라도 중단 대상이 있었으면 ``True``.
        """
        streaming = self._streamer is not None and self._streamer.is_streaming
        self.stop_streaming()
        # 계획 단계의 MoveGroup goal 도 취소한다.
        cancelled_goal = super().cancel()
        return streaming or cancelled_goal

    def _publish_failed(self, target: OperationTarget, reason: str) -> None:
        """궤적을 **넘기지도 못한** 연산을 `failed` 로 남긴다 (R2).

        계획에서 끝났으므로 `stream` 이 아예 안 불렸고, 따라서 R1 도 없다 —
        **짝 궤적이 없는 것이 정상이고** 그것이 `failed` 의 정의다(R2 설계 §3.1).
        이 자리가 없으면 펑션베이의 계획 실패가 어느 채널에도 안 남는다(§2 의 4).
        """
        if self._event_pub is None:
            self._event_pub = MotionEventPublisher(self._node)
        self._event_pub.publish_context(
            MotionContext.from_target(
                target, operation_id=MotionTrajectoryPublisher.new_operation_id(),
                stamp=self._node.get_clock().now().to_msg()),
            result=RESULT_FAILED, reason=reason)

    def _get_streamer(self) -> TrajectoryStreamer:
        """궤적 스트리머. 생성자가 만들어 둔다(없으면 지금 만든다)."""
        if self._streamer is None:
            self._streamer = TrajectoryStreamer(self._node, command_topic=self._arm_command_topic,
                                                joint_names=self._arm_command_joint_names,
                                                command_format=self._arm_command_format,
                                                gravity_compensator=self._gravity_compensator)
        return self._streamer
