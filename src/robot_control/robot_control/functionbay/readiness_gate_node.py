"""시뮬레이터 기동 완료를 기다렸다가 종료하는 게이트 노드.

mock / Isaac 백엔드는 `panda_hand_controller` spawner 가 종료되는 것을 "백엔드가
준비됨" 신호로 쓰고, launch 가 `OnProcessExit` 로 상위 노드를 spawn 한다
(`launch_helpers/controller_startup.py`). 펑션베이는 ros2_control 을 쓰지 않아
spawner 자체가 없으므로 그 신호를 만들 주체가 필요하다.

이 노드는 **지정한 토픽의 첫 메시지를 받으면 즉시 종료**한다. 그래서 launch 에서
기존 spawner 와 똑같이 `OnProcessExit` 로 엮을 수 있다 — 백엔드가 달라도 기동
orchestration 코드는 그대로다.

타임아웃 안에 메시지가 오지 않으면 **0 이 아닌 코드로 종료**한다. 시뮬레이터가
떠 있지 않은데 상위 스택이 올라가 조용히 멈춘 것처럼 보이는 상황을 막는다.

**씬 대조** — `expected_gripper_axes` 를 주면 그리퍼 보고도 하나 받아 **축 수를 프로파일의
씬과 맞춰 본다**(펑션베이 `r2` 2축 · `t1` 6축). 다르면 종료 코드 2 로 끝나 launch 가 내려간다.
시뮬레이터를 다른 씬(`-Model`)으로 띄우고 프로파일 `sim_scene` 을 안 바꾸면 예전에는 스택이
멀쩡히 올라왔다가 **그리퍼 명령이 거부될 때에야** 드러났다(2026-10-20).

**중력 보상 대조** — `gravity_backend` 를 주면 기동하자마자 그 프로파일의 보상 블록과 시뮬레이터 씬의
`Gravity_Compensation.Use` 를 맞춰 본다(`gravity_owner`). **둘 다 켜졌거나(이중 보상) 둘 다 꺼졌으면**
종료 코드 2 로 끝난다 — 어느 쪽도 에러 없이 "팔이 몇 mm 어긋난 곳에 선다"로만 나타나기 때문이다
(2026-12-14, 배포본 그대로 + 기존 프로파일이 이중 보상이었다). 설정 DB 를 못 읽으면(드라이브 미장착 등)
경고만 하고 계속한다 — 모름을 실패로 바꾸면 고정물 · 씬 노드와 무관한 기동까지 막는다.

파라미터
--------
============= ====================== ==========================================
이름           기본값                  설명
============= ====================== ==========================================
topic         /output/panda_joint    기다릴 토픽 (`sensor_msgs/JointState`)
timeout_sec   60.0                   이 시간 안에 안 오면 실패 종료
gripper_topic ""                     씬 대조에 쓸 그리퍼 보고 토픽. 비우면 안 본다
expected_gripper_axes 0              프로파일 씬의 그리퍼 축 수. 0 이면 안 본다
sim_scene     ""                     프로파일의 씬 이름 (오류 메시지용)
gravity_backend ""                   중력 보상 주체를 대조할 백엔드. 비우면 안 본다
============= ====================== ==========================================
"""

from __future__ import annotations

from typing import Optional

import time

import sys

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

from robot_control.functionbay import gravity_owner
from robot_control.ros2_utils import get_parameter, parse_float, parse_int, parse_str

_DEFAULT_TOPIC = '/output/panda_joint'
_DEFAULT_TIMEOUT_SEC = 60.0
_DEFAULT_QUEUE_SIZE = 1
# 대기 중 진행 상황을 알리는 간격(초).
_PROGRESS_INTERVAL_SEC = 5.0


class ReadinessGateNode(Node):
    """지정 토픽의 첫 메시지를 받을 때까지 대기한다."""

    def __init__(self, **kwargs) -> None:
        # `kwargs` 는 `Node` 로 그대로 넘긴다 — 시험이 `parameter_overrides` 를 준다.
        super().__init__('readiness_gate', **kwargs)

        self.declare_parameter('topic', _DEFAULT_TOPIC)
        self.declare_parameter('timeout_sec', _DEFAULT_TIMEOUT_SEC)
        self.declare_parameter('gripper_topic', '')
        self.declare_parameter('expected_gripper_axes', 0)
        self.declare_parameter('sim_scene', '')
        self.declare_parameter('gravity_backend', '')

        self._topic = get_parameter(self, 'topic', parse_str)
        self._timeout_sec = get_parameter(self, 'timeout_sec', parse_float)
        if self._timeout_sec <= 0.0:
            raise ValueError(f"'timeout_sec' must be > 0, got {self._timeout_sec}")
        self._gripper_topic = get_parameter(self, 'gripper_topic', parse_str).strip()
        self._expected_axes = get_parameter(self, 'expected_gripper_axes', parse_int)
        self._sim_scene = get_parameter(self, 'sim_scene', parse_str).strip()
        self._check_scene = bool(self._gripper_topic) and self._expected_axes > 0
        self._gravity_problem = self._check_gravity(get_parameter(self, 'gravity_backend', parse_str).strip())

        self._received = False
        self._gripper_axes: Optional[int] = None
        self._elapsed = 0.0
        self._subscription = self.create_subscription(
            JointState, self._topic, self._on_message, _DEFAULT_QUEUE_SIZE)
        if self._check_scene:
            self._gripper_subscription = self.create_subscription(
                JointState, self._gripper_topic, self._on_gripper, _DEFAULT_QUEUE_SIZE)
        self.create_timer(_PROGRESS_INTERVAL_SEC, self._on_progress)

        self.get_logger().info(
            f"Waiting for the simulator: first message on '{self._topic}' "
            f'(timeout {self._timeout_sec:.0f}s)')
        if self._check_scene:
            self.get_logger().info(
                f"Scene check: expecting {self._expected_axes} gripper axes on "
                f"'{self._gripper_topic}' (profile sim_scene {self._sim_scene or '?'!r})")

    def _check_gravity(self, backend: str) -> Optional[str]:
        """중력 보상 주체를 판정한다. 문제가 있으면 그 설명, 없거나 모르면 `None`."""
        if not backend:
            return None
        try:
            result = gravity_owner.inspect(backend)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f'Gravity compensation check skipped: {exc}')
            return None
        if result.ok:
            self.get_logger().info(result.message)
            return None
        return result.message

    @property
    def gravity_problem(self) -> Optional[str]:
        """중력 보상 짝이 어긋났으면 그 설명(이중 · 없음), 아니면 `None`."""
        return self._gravity_problem

    @property
    def received(self) -> bool:
        """첫 메시지를 받았는지 여부."""
        return self._received

    @property
    def topic(self) -> str:
        """기다리는 토픽 이름."""
        return self._topic

    @property
    def ready(self) -> bool:
        """기동 완료 — 관절 보고를 받았고, 씬 대조를 켰으면 그리퍼 보고도 받았다."""
        return self._received and (not self._check_scene or self._gripper_axes is not None)

    @property
    def scene_mismatch(self) -> bool:
        """그리퍼 축 수가 프로파일의 씬과 다르다."""
        return (self._check_scene and self._gripper_axes is not None
                and self._gripper_axes != self._expected_axes)

    def mismatch_message(self) -> str:
        """씬 불일치 설명 — 무엇을 고치면 되는지까지 말한다."""
        return (f"Scene mismatch: the simulator reports {self._gripper_axes} gripper axes on "
                f"'{self._gripper_topic}', but the profile's sim_scene "
                f"{self._sim_scene or '?'!r} expects {self._expected_axes}. Set `sim_scene` in "
                'config/backends/panda_functionbay.yaml to the scene the simulator was started with '
                '(-Model <scene>_ms), rebuild robot_control and relaunch')

    def waiting_for(self) -> str:
        """아직 안 온 토픽."""
        return self._topic if not self._received else self._gripper_topic

    @property
    def timeout_sec(self) -> float:
        """대기 한도(초)."""
        return self._timeout_sec

    def _on_message(self, msg: JointState) -> None:
        """첫 메시지만 처리한다. 이후 spin 은 호출자가 멈춘다."""
        if self._received:
            return
        self._received = True
        self.get_logger().info(
            f"Simulator is ready: got {len(msg.position)} joint position(s) on "
            f"'{self._topic}'")

    def _on_gripper(self, msg: JointState) -> None:
        """그리퍼 보고의 축 수를 한 번만 기록한다."""
        if self._gripper_axes is not None:
            return
        self._gripper_axes = len(msg.position)
        if self._gripper_axes == self._expected_axes:
            self.get_logger().info(
                f"Scene check passed: {self._gripper_axes} gripper axes "
                f"(sim_scene {self._sim_scene or '?'!r})")

    def _on_progress(self) -> None:
        """대기 중임을 주기적으로 알린다 (조용히 멈춘 것처럼 보이지 않게)."""
        if self.ready:
            return
        self._elapsed += _PROGRESS_INTERVAL_SEC
        self.get_logger().warning(
            f"Still waiting for '{self.waiting_for()}' ({self._elapsed:.0f}/"
            f'{self._timeout_sec:.0f}s) — is the simulator running?')


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = ReadinessGateNode()
        if node.gravity_problem:
            node.get_logger().error(node.gravity_problem)
            return 2
        # **벽시계(monotonic)로 잰다. ROS 클럭을 쓰면 안 된다.**
        #
        # `use_sim_time` 이 켜진 백엔드(Isaac)에서는 첫 `/clock` 을 받기 전까지
        # `now()` 가 0 이다. 그 상태로 deadline 을 잡으면 "0 + timeout" 이 되는데,
        # 시뮬레이터가 이미 오래 돌아 sim time 이 그보다 크면 **첫 /clock 이 도착하는
        # 순간 곧바로 타임아웃**한다 — 실제로 60초 한도가 113 ms 만에 터졌다.
        # 반대로 `/clock` 이 영영 오지 않으면 시간이 0 에 멈춰 **영원히 대기**한다.
        # 기동 게이트가 재려는 것은 시뮬레이션 시간이 아니라 사람이 기다리는
        # 실제 시간이므로 monotonic 이 맞다.
        deadline = time.monotonic() + node.timeout_sec
        while rclpy.ok() and not node.ready:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.scene_mismatch:
                node.get_logger().error(node.mismatch_message())
                return 2
            if time.monotonic() >= deadline:
                node.get_logger().error(
                    f"Timed out after {node.timeout_sec:.0f}s waiting for "
                    f"'{node.waiting_for()}'; the simulator did not publish")
                return 1
        if node.scene_mismatch:
            node.get_logger().error(node.mismatch_message())
            return 2
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
