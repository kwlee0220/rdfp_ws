#!/usr/bin/env python3
"""servo 가 **명령 없이도** 팔을 끌고 가는지 잰다.

``docs/teleop/servo_vs_planned_motion.md`` §6 을 재현한다 — `start_servo` 만 하고
twist·JointJog 를 한 건도 보내지 않는다. 절차 전체는
``docs/teleop/servo_vs_planned_motion.md`` 부록 A 이고, teleop 레이블 통일 P5(servo 를 켜 둔 채
수집할 때 유휴 구간이 기록되는가)는 ``docs/learning/teleop_P1a_검증_절차.md`` §3.5 다.

    ./is_servo_idle.py                 # 10 초 관찰, stop_servo 뒤 5 초 더
    ./is_servo_idle.py --seconds 30
    ./is_servo_idle.py --prime         # 0 twist 를 **한 번** 준 뒤 쉰다
    ./is_servo_idle.py --prime 0.3     # +z 0.3 으로 1 초 민 뒤 0 을 한 번 주고 쉰다
                                       #   (teleop 에서 키를 눌렀다 뗀 상황)
    ./is_servo_idle.py --observe-only --seconds 60
                                       # servo 를 건드리지 않고 지켜보기만 한다 —
                                       #   teleop_keyboard 를 띄운 채 키를 안 누르는 상황

세는 토픽은 셋이다 (P1a 이후 — servo 가 전용 토픽으로 내고 기록 노드가 JTC 로 relay 한다).

    /servo_node/joint_trajectory            servo 출력
    /panda_arm_controller/joint_trajectory  JTC 입력 (relay 출력 + 다른 발행자)
    /servo_setpoints                        기록 — **유휴 구간에 여기 무엇이 남으면 데이터에 들어간다**

`--prime` 이 없으면 start_servo 뒤 아무것도 보내지 않는다. 유휴 구간에는 twist 토픽의
**다른 발행자 수**를 함께 찍는다 — 0 이 아니면 "명령 0 건" 조건이 아니다 (보통
`teleop_keyboard` 가 떠 있는 것이다). `--observe-only` 에서는 그것이 정상이다.

순서:

    0. /joint_states 스냅샷
    1. start_servo
    2. --settle 초를 세지 않고 흘려보낸 뒤 --seconds 동안 아무것도 보내지 않고
         - 위 세 토픽의 건수 (2026-09-06 기록: 10 초에 293 건 · 09-07 재현: 0 건)
         - 관절 변화 (문서: 초당 약 3 mrad, 중력 처짐 방향)
         - /panda_arm_controller/controller_state 의 추종 오차 최댓값
           (문서: 0 — 목표 자체가 걸어가므로 컨트롤러로는 안 보인다)
    3. stop_servo → --after 초 동안 다시 센다 (0 건 / 0 mrad 여야 한다 — 이 구간의 관절
       변화가 시뮬레이터의 정지 잡음 기준선이다)

`--observe-only` 는 1·3 을 건너뛴다 (servo 상태를 바꾸지 않는다).

**팔은 `ready` 에 두고 시작한다.** 자세마다 처짐 방향과 크기가 다르므로, 문서의 수치와
비교하려면 같은 자세여야 한다.

**`--observe-only` 가 아니면 `teleop_keyboard` 가 떠 있으면 안 된다** — 기동 시 servo 를 자동
시작하므로 이 측정의 "명령 0 건" 조건이 깨지고, 끝의 stop_servo 가 teleop 의 servo 를 끈다.

판정 (servo 활성 유휴 구간): servo 출력 · 기록이 **0 건**이고 최대 관절 변화가
``--max-drift-mrad``(기본 0.5) 이하. 관절 변화가 넘으면 같은 회차의 stop_servo 뒤 값(기준선)과
견준다 — 기준선도 비슷하면 servo 가 아니라 시뮬레이터 잡음이다.

종료 코드: 판정 통과 0, 위반 1, 토픽·서비스가 없어 측정하지 못하면 2.
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

ARM_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
SERVO_TOPIC = '/servo_node/joint_trajectory'
COMMAND_TOPIC = '/panda_arm_controller/joint_trajectory'
SETPOINT_TOPIC = '/servo_setpoints'
TWIST_TOPIC = '/servo_node/delta_twist_cmds'
STATE_TOPIC = '/panda_arm_controller/controller_state'


class Probe(Node):
    def __init__(self) -> None:
        super().__init__('is_servo_idle',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.joints: dict = {}
        self.counts = {'servo': 0, 'jtc': 0, 'setpoints': 0}
        self.max_error = 0.0
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(JointTrajectory, SERVO_TOPIC,
                                 lambda _m: self._count('servo'), 50)
        self.create_subscription(JointTrajectory, COMMAND_TOPIC,
                                 lambda _m: self._count('jtc'), 50)
        self.create_subscription(JointState, SETPOINT_TOPIC,
                                 lambda _m: self._count('setpoints'), 50)
        self.create_subscription(JointTrajectoryControllerState, STATE_TOPIC,
                                 self._on_state, 10)
        self.start_cli = self.create_client(Trigger, '/servo_node/start_servo')
        self.stop_cli = self.create_client(Trigger, '/servo_node/stop_servo')
        self.twist_pub = self.create_publisher(TwistStamped, TWIST_TOPIC, 10)

    stamp_mode = 'sim'

    def publish_twist(self, z: float) -> None:
        msg = TwistStamped()
        if self.stamp_mode == 'sim':
            msg.header.stamp = self.get_clock().now().to_msg()
        elif self.stamp_mode == 'wall':
            ns = time.time_ns()
            msg.header.stamp.sec, msg.header.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000
        msg.header.frame_id = 'panda_link0'
        msg.twist.linear.z = float(z)
        self.twist_pub.publish(msg)

    def prime(self, z: float, seconds: float) -> None:
        """z 가 0 이면 0 twist 를 **한 번**, 아니면 z 로 seconds 초 밀고 0 을 한 번 —
        teleop 에서 키를 눌렀다 떼는 것과 같은 순서다."""
        if z != 0.0:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                self.publish_twist(z)
                self.spin_for(1.0 / 30.0)
        self.publish_twist(0.0)

    def other_twist_publishers(self) -> int:
        """유휴 조건 검증 — 이 노드 말고 twist 토픽에 발행자가 있는가."""
        return max(0, self.count_publishers(TWIST_TOPIC) - 1)

    def _on_joints(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self.joints[name] = pos

    def _count(self, key: str) -> None:
        self.counts[key] += 1

    def _on_state(self, msg: JointTrajectoryControllerState) -> None:
        if msg.error.positions:
            self.max_error = max(self.max_error, max(abs(e) for e in msg.error.positions))

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_joints(self, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(j in self.joints for j in ARM_JOINTS):
                return True
        return False

    def call(self, client, timeout: float = 5.0) -> tuple:
        if not client.wait_for_service(timeout_sec=timeout):
            return False, f'{client.srv_name} not available'
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            return False, 'no response'
        return future.result().success, future.result().message

    def snapshot(self) -> dict:
        return {j: self.joints[j] for j in ARM_JOINTS}

    def observe(self, seconds: float) -> dict:
        """건수·오차를 0 에서 다시 세며 seconds 동안 지켜본다."""
        self.counts = dict.fromkeys(self.counts, 0)
        self.max_error = 0.0
        before = self.snapshot()
        self.spin_for(seconds)
        after = self.snapshot()
        deltas = {j: (after[j] - before[j]) * 1000.0 for j in ARM_JOINTS}   # mrad
        worst = max(deltas, key=lambda j: abs(deltas[j]))
        return {'counts': dict(self.counts), 'deltas': deltas, 'worst': worst,
                'max_error': self.max_error, 'seconds': seconds,
                'others': self.other_twist_publishers()}


def _print(title: str, obs: dict) -> None:
    sec = obs['seconds']
    print(f'{title} — {sec:.1f} s')
    c = obs['counts']
    print(f'  servo 출력        {c["servo"]} 건 ({c["servo"] / sec:.1f} Hz)')
    print(f'  JTC 입력          {c["jtc"]} 건  (servo 가 아닌 발행자 포함)')
    print(f'  기록 /servo_setpoints {c["setpoints"]} 건')
    print('  관절 변화(mrad)   ' + '  '.join(
        f'{j[-1]}:{d:+.1f}' for j, d in obs['deltas'].items()))
    worst = obs['worst']
    print(f'  최대 |Δ|          {abs(obs["deltas"][worst]):.1f} mrad ({worst}) '
          f'≈ {abs(obs["deltas"][worst]) / sec:.2f} mrad/s')
    print(f'  컨트롤러 추종 오차 최대 {obs["max_error"] * 1000:.2f} mrad')
    others = obs['others']
    print(f'  twist 토픽의 다른 발행자 {others} 개'
          + ('' if others == 0 or obs.get('observe_only') else
             '  ← 명령 0 건 조건이 아니다 (teleop_keyboard?)'))


def _verdict(obs: dict, max_drift: float) -> bool:
    c = obs['counts']
    drift = abs(obs['deltas'][obs['worst']])
    ok = c['servo'] == 0 and c['setpoints'] == 0 and drift <= max_drift
    print(f'판정: {"통과" if ok else "위반"} — servo 출력 {c["servo"]} · 기록 {c["setpoints"]} 건 '
          f'(0 이어야 한다), 최대 |Δ| {drift:.2f} mrad (≤ {max_drift} 이어야 한다)')
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description='servo 무명령 흐름 측정')
    parser.add_argument('--seconds', type=float, default=10.0, help='start_servo 뒤 관찰 시간')
    parser.add_argument('--after', type=float, default=5.0, help='stop_servo 뒤 관찰 시간')
    parser.add_argument('--prime', nargs='?', type=float, const=0.0, default=None,
                        metavar='Z', help='start_servo 뒤 twist 를 준 뒤 쉰다 — 값이 없으면 0 을 '
                                          '한 번, Z 면 +z Z 로 --prime-seconds 밀고 0 을 한 번')
    parser.add_argument('--prime-seconds', type=float, default=1.0)
    parser.add_argument('--settle', type=float, default=0.5,
                        help='관찰 전에 세지 않고 흘려보내는 시간(초) — 키를 뗀 뒤 servo 의 정지 메시지')
    parser.add_argument('--observe-only', action='store_true',
                        help='start/stop_servo · twist 없이 지켜보기만 한다 (teleop 을 띄운 채)')
    parser.add_argument('--stamp', choices=('sim', 'wall', 'zero'), default='sim',
                        help='--prime twist 의 header.stamp — sim(기본, servo 와 같은 시계) · wall '
                             '(teleop_keyboard 처럼 벽시계) · zero(0)')
    parser.add_argument('--max-drift-mrad', type=float, default=0.5,
                        help='유휴 구간 최대 관절 변화 허용치(mrad)')
    args = parser.parse_args()
    if args.observe_only and args.prime is not None:
        parser.error('--observe-only 와 --prime 은 함께 쓸 수 없다')

    rclpy.init()
    node = Probe()
    node.stamp_mode = args.stamp
    try:
        if not node.wait_joints(10.0):
            print('ERROR: /joint_states 가 오지 않는다 — 스택이 떠 있나', file=sys.stderr)
            return 2
        if args.observe_only:
            node.spin_for(args.settle)
            obs = node.observe(args.seconds)
            obs['observe_only'] = True
            _print('지켜보기만 (servo 상태 그대로, 키 입력 없음)', obs)
            return 0 if _verdict(obs, args.max_drift_mrad) else 1
        ok, message = node.call(node.start_cli)
        if not ok:
            print(f'ERROR: start_servo 실패: {message}', file=sys.stderr)
            return 2
        # servo 가 첫 발행을 시작할 시간을 조금 준다. 이 구간은 세지 않는다.
        node.spin_for(0.5)
        if args.prime is not None:
            end = time.monotonic() + 5.0
            while node.twist_pub.get_subscription_count() == 0 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            node.prime(args.prime, args.prime_seconds)
        node.spin_for(args.settle)

        if args.prime is None:
            title = 'servo 활성, 명령 0 건'
        elif args.prime == 0.0:
            title = 'servo 활성, 0 twist 한 번 뒤 무명령'
        else:
            title = f'servo 활성, +z {args.prime} 로 {args.prime_seconds}s 민 뒤 0 한 번, 이후 무명령'
        running = node.observe(args.seconds)
        _print(title, running)
        print('  (2026-09-06 기록: 10 초에 293 건, 초당 ~3 mrad · 09-07 재현: 0 건 / 0 mrad)')
        passed = _verdict(running, args.max_drift_mrad)

        ok, message = node.call(node.stop_cli)
        if not ok:
            print(f'WARNING: stop_servo 실패: {message}', file=sys.stderr)
        node.spin_for(0.3)
        stopped = node.observe(args.after)
        _print('stop_servo 뒤', stopped)
        print('  (0 건 / 0 mrad 이어야 한다 — 이 구간의 관절 변화가 정지 잡음 기준선이다)')
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
