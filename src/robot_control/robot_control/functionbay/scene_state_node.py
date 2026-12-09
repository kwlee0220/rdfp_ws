"""펑션베이의 물체 TF → ``rdfp_msgs/SceneObjects`` 변환 노드.

시뮬레이터가 조작 대상 body 의 pose 를 **`/tf` 로** 내보내고(2026-09-08 새 빌드,
벤더 요청 B-12), 이 노드가 그것을 `/scene/objects` 계약으로 바꾼다.
`isaac_scene_state_node` 가 같은 자리에 있고 읽기 경로가 사실상 동일하다.

**TF 를 경유하는 것이 이 설계의 핵심이다.** `SceneObjects` 는 pose 를 로봇 베이스
(``panda_link0``) 기준으로 요구하는데 시뮬레이터는 ``world`` 기준이다. TF 를 타면
``lookup_transform`` 한 번으로 좌표 변환이 해결되고, 쿼터니언 성분 순서를 손으로
뒤집을 자리가 사라진다. 실측(2026-09-08)으로 시뮬레이터가 **ROS 규약 xyzw** 로 준다는
것까지 확인했으므로(XML 의 ``rpy="0 0 0"`` 이 항등으로 나온다) 변환 코드를 두지 않는다.

물체의 **이름·종류·크기는 TF 에 없다.** 그래서 ``config/functionbay_scene.json`` 을
읽는다. **그 파일은 Isaac 쪽 JSON 과 성격이 다르다** — Isaac 은 같은 파일로 씬을
만들지만, 여기서는 시뮬레이터가 씬을 소유하고 우리는 pose 만 받으므로 **읽기 전용
메타데이터**다. 씬을 바꾸려면 시뮬레이터 씬 설정(``t1_ms.json`` 의 floating 조인트)을 고친다 — 보통은 ``/scene/reset``.

**고정물(구멍 · 트레이)은 `/scene/fixtures` 로 따로 낸다.** 벤더가 ``static`` body 를 TF 로
내보내지 않으므로 위치를 시뮬레이터 설정 DB(씬 json · 옛 빌드는 vm.xml)에서 읽는다
(:func:`robot_control.scene.fixtures.simulator_poses`). 같은 ``SceneObjects`` 타입이지만
`/scene/objects` 와 섞지 않는다 — 그 채널은 조작 대상 전용이다. **주기 발행이다**: 리셋 때
한 번만 내면 stamp 가 에피소드 시작 전이라 적재가 창 밖으로 버린다. 파일은 읽는 데 약 24 ms
(drvfs) 라 ``fixtures_reload_sec`` 마다만 다시 읽고, **읽기에 실패하면 아무것도 내지 않는다**
— 옛 위치를 계속 내면 트윈이 그 자리로 팔을 보낸다(2026-12-06 실제로 그랬다). 설계:
``docs/backends/functionbay/펑션베이_고정물_배치_설계.md`` §2.2.

**쓰기 경로(``/scene/reset``)는 설정 파일을 고치고 씬을 다시 시작하는 것이다.** 시뮬레이터에
런타임으로 body pose 를 설정하는 수단이 없지만, 씬 설정의 floating 조인트 ``origin``
(``<씬>_ms.json`` · 옛 빌드는 ``<씬>__floating_*_vm.xml``)을 고친 뒤 ``/scene/stop`` → ``/scene/start``
를 하면 물리와 화면에 함께 반영된다(2026-12-06 vm.xml · 12-08 json 실측, 앱 재시작 불필요). 그래서 리셋은 ① 배치 검증(:mod:`robot_control.functionbay.scene_layout`)
② 설정 파일 쓰기(:func:`sim_db.write_floating_origin`) ③ stop → start(``/scene/state`` 로 수신 확인, 1 s 마다 다시 보낸다) ④ 시작 차트
종료 대기(:mod:`robot_control.functionbay.chart_wait`) ⑤ peg TF 가 요청 자리에 앉았는지 확인
이다. **시작 차트가 팔을 ``ready`` 로 데려가고 그리퍼를 연다** — 에피소드 중에 부르면 데이터가
망가지지만, 제어 계층은 세션을 모르므로(`test_layer_boundary`) 그 거부는 호출자 몫이다.
한 번에 10~15 s 걸린다. 설계: ``docs/backends/functionbay/펑션베이_고정물_배치_설계.md`` §3.

주의 — **`w` 가 음수로 오는 경우가 있다** (실측: 항등이 ``(0,0,0,-1)``). ``q`` 와 ``-q``
는 같은 회전이라 tf2 는 정상 처리하지만, ``w >= 0`` 을 가정하거나 성분을 그대로 비교해
항등을 판정하는 코드는 오판한다. 이 노드는 tf2 결과를 그대로 싣는다.
"""
from __future__ import annotations

from typing import Any, Callable, Optional

import datetime
import json
import os
import shutil
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from ament_index_python.packages import get_package_share_directory
from rdfp_msgs.msg import SceneObject, SceneObjects
from rdfp_msgs.srv import ResetScene
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from robot_control.ros2_utils import get_parameter, parse_stripped_str
from robot_control.scene.pose_math import quat_from_rpy

_DEFAULT_SCENE_TOPIC = '/scene/objects'
_DEFAULT_FIXTURES_TOPIC = '/scene/fixtures'
_DEFAULT_FIXTURES_BACKEND = 'panda_functionbay'
# 고정물은 형상이 따로 있으므로(정의 json) 메시지의 type 은 '모양을 여기 안 싣는다'는 뜻이다.
_FIXTURE_TYPE = 'mesh'
_DEFAULT_RESET_SERVICE = '/scene/reset'
# 시뮬레이터(Unity)의 씬 제어 채널. 상태는 JSON 문자열이다(`{"state": "running", "run_id": …}`).
_SCENE_STATE_TOPIC = '/scene/state'
_SCENE_START_TOPIC = '/scene/start'
_SCENE_STOP_TOPIC = '/scene/stop'
_ARM_REPORT_TOPIC = '/output/panda_joint'
_GRIPPER_REPORT_TOPIC = '/output/gripper_joint'
# 이보다 오래된 `/scene/state` 는 "시뮬레이터가 안 붙어 있다"로 본다 (실측 약 5 Hz).
_STATE_FRESH_SEC = 2.0
_DEFAULT_BASE_FRAME = 'panda_link0'
_DEFAULT_CONFIG_RELPATH = os.path.join('config', 'functionbay_scene.json')

# 늦게 붙은 트윈·recorder 가 현재 scene 을 즉시 보게 한다. **구독 측도 durability 를
# 맞춰야 한다** — volatile 로 구독하면 매칭 자체가 되지 않아 값이 영영 오지 않는다.
_SCENE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1)

# 이 간격으로만 '몇 개를 풀었는지' 를 남긴다. 2 Hz 타이머라 매 회 찍으면 로그가 묻힌다.
_HEARTBEAT_SEC = 30.0


class FunctionbaySceneStateNode(Node):
    """펑션베이 물체 TF 를 읽어 `/scene/objects` 로 발행한다."""

    def __init__(self, **kwargs) -> None:
        # ``**kwargs`` 는 테스트가 ``parameter_overrides`` 로 설정 파일을 갈아끼우기
        # 위한 통로다 — 그것이 없으면 생성자가 share 의 기본 설정을 읽어버린다.
        super().__init__('functionbay_scene_state', **kwargs)

        self.declare_parameter('scene_topic', _DEFAULT_SCENE_TOPIC)
        self.declare_parameter('base_frame', _DEFAULT_BASE_FRAME)
        self.declare_parameter('config_file', '')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('warn_interval_sec', 5.0)
        self.declare_parameter('fixtures_topic', _DEFAULT_FIXTURES_TOPIC)
        # 빈 값이면 고정물을 내지 않는다(시험 · 고정물 없는 씬).
        self.declare_parameter('fixtures_backend', _DEFAULT_FIXTURES_BACKEND)
        self.declare_parameter('fixtures_reload_sec', 1.0)
        self.declare_parameter('reset_service', _DEFAULT_RESET_SERVICE)
        # 노드가 받는 배치 상한(설계서 §4 — 닿는 범위; y 상한은 2026-12-07 새 카메라에 맞춰 0.40).
        self.declare_parameter('workspace_x', [0.35, 0.60])
        self.declare_parameter('workspace_y', [-0.25, 0.40])
        self.declare_parameter('fixture_gap', 0.02)
        # stop · start 를 다시 보내는 횟수(1 s 간격). 한 번 보낸 것이 사라진 적이 있다(설계서 부록 A F6).
        self.declare_parameter('reset_send_attempts', 5)
        self.declare_parameter('reset_chart_timeout_sec', 60.0)
        # peg 가 요청 자리에 이 시간 동안 머물러야 앉았다고 본다.
        self.declare_parameter('reset_settle_sec', 2.0)
        self.declare_parameter('reset_settle_timeout_sec', 15.0)
        self.declare_parameter('peg_tolerance_xy', 0.002)
        self.declare_parameter('peg_tolerance_z', 0.0015)

        scene_topic = get_parameter(self, 'scene_topic', parse_stripped_str)
        self._base_frame = get_parameter(self, 'base_frame', parse_stripped_str)
        publish_rate = float(self.get_parameter('publish_rate').value)
        self._warn_interval = float(self.get_parameter('warn_interval_sec').value)

        self._objects = self._load_objects()

        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._publisher = self.create_publisher(SceneObjects, scene_topic, _SCENE_QOS)

        fixtures_topic = get_parameter(self, 'fixtures_topic', parse_stripped_str)
        self._fixtures_backend = str(self.get_parameter('fixtures_backend').value or '').strip()
        self._fixtures_reload_sec = float(self.get_parameter('fixtures_reload_sec').value)
        self._fixture_poses: Optional[dict] = None
        self._fixtures_read_at = float('-inf')
        self._fixtures_error: Optional[str] = None
        self._fixtures_error_logged = float('-inf')
        self._fixtures_publisher = (
            self.create_publisher(SceneObjects, fixtures_topic, _SCENE_QOS)
            if self._fixtures_backend else None)

        # 리셋은 10~15 s 동안 기다리므로 **콜백 그룹을 나누고** `main` 이 MultiThreadedExecutor
        # 를 쓴다 — 같은 그룹이면 그동안 `/scene/objects` 발행과 `/scene/state` 수신이 멈춘다.
        self._state_lock = threading.Lock()
        self._scene_state: dict = {}
        self._scene_state_at = float('-inf')
        self._watcher = None
        self._backed_up = False
        self._reset_srv = None
        if self._fixtures_backend:
            reset_service = get_parameter(self, 'reset_service', parse_stripped_str)
            self.create_subscription(String, _SCENE_STATE_TOPIC, self._on_scene_state, 10)
            self._start_pub = self.create_publisher(String, _SCENE_START_TOPIC, 10)
            self._stop_pub = self.create_publisher(String, _SCENE_STOP_TOPIC, 10)
            self._reset_srv = self.create_service(
                ResetScene, reset_service, self._on_reset,
                callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / max(publish_rate, 0.1), self._on_timer)

        self._missing_logged: dict[str, float] = {}
        self._last_heartbeat = 0.0
        # 직전에 몇 개를 풀었는지. None 은 '아직 한 번도 안 찍었다' 라 첫 회는 반드시 남는다.
        self._last_resolved: Optional[int] = None

        self.get_logger().info(
            f'FunctionbaySceneStateNode started: {len(self._objects)} object(s) -> {scene_topic}')
        self.get_logger().info(f'  base frame: {self._base_frame}')
        self.get_logger().info(
            f'  objects: {[obj["name"] for obj in self._objects]} (dynamic only)')
        if self._fixtures_publisher is not None:
            self.get_logger().info(
                f'  fixtures -> {fixtures_topic} (positions from the {self._fixtures_backend} '
                f'simulator database, re-read every {self._fixtures_reload_sec:g} s)')
        else:
            self.get_logger().info('  fixtures: disabled (fixtures_backend is empty)')
        if self._reset_srv is not None:
            self.get_logger().info(f'  reset: {self._reset_srv.srv_name} -> simulator database + '
                                   f'{_SCENE_STOP_TOPIC} / {_SCENE_START_TOPIC}')
        else:
            self.get_logger().info('  reset: disabled (fixtures_backend is empty)')

    def _config_path(self) -> str:
        """물체 정의 JSON 경로. 지정이 없으면 패키지 share 에서 찾는다."""
        # `parse_stripped_str` 을 쓰지 않는다 — 그 검증기는 빈 문자열을 거부하는데,
        # 여기서는 **빈 값이 "지정 안 함"이라는 유효한 뜻**이다.
        explicit = str(self.get_parameter('config_file').value or '').strip()
        if explicit:
            return explicit
        return os.path.join(get_package_share_directory('robot_control'),
                            _DEFAULT_CONFIG_RELPATH)

    def _load_objects(self) -> list[dict[str, Any]]:
        """`dynamic: true` 인 물체만 싣는다 — `/scene/objects` 는 조작 대상 채널이다.

        펑션베이에서는 이 필터가 사실상 이중 안전장치다. 시뮬레이터가 이미
        `static="false"` 인 body 만 TF 로 내보내므로 고정 물체는 조회할 프레임 자체가
        없다. 그래도 같은 플래그를 두는 이유는 mock·Isaac 과 **설정 형식을 맞춰** 두면
        백엔드를 옮길 때 읽는 사람이 헤매지 않기 때문이다.
        """
        path = self._config_path()
        with open(path, encoding='utf-8') as f:
            config = json.load(f)
        self.get_logger().info(f'  scene config: {path}')
        return [o for o in config['objects'] if o.get('dynamic', False)]

    def _lookup(self, frame: str) -> Optional[Any]:
        """물체 프레임을 베이스 프레임 기준으로 조회한다."""
        try:
            return self._buffer.lookup_transform(
                self._base_frame, frame, rclpy.time.Time(),
                timeout=Duration(seconds=0.0))
        except Exception as exc:  # tf2 예외 계열이 여럿이라 통째로 잡는다
            now = self.get_clock().now().nanoseconds * 1e-9
            # `-inf` 기본값이라야 첫 번째는 반드시 남는다.
            last = self._missing_logged.get(frame, float('-inf'))
            if now - last >= self._warn_interval:
                self._missing_logged[frame] = now
                self.get_logger().warning(
                    f"no transform '{self._base_frame}' -> '{frame}': "
                    f'{type(exc).__name__}. Is the simulator publishing object TF? '
                    "The 'world -> panda_link0' static TF must also be up.")
            return None

    def _on_timer(self) -> None:
        msg = SceneObjects()
        # stamp 를 비우면 적재 시 epoch 0 으로 들어가 **어느 에피소드에도 속하지
        # 못한다** (SceneObjects.msg 의 경고).
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame

        for spec in self._objects:
            transform = self._lookup(spec.get('frame', spec['name']))
            if transform is None:
                continue  # 물체 하나가 실패하면 그것만 건너뛴다 (guide §6.1)
            obj = SceneObject()
            obj.name = spec['name']
            obj.type = spec['type']
            obj.dimensions = [float(v) for v in spec.get('dimensions', [])]
            obj.pose.position.x = transform.transform.translation.x
            obj.pose.position.y = transform.transform.translation.y
            obj.pose.position.z = transform.transform.translation.z
            # tf2 가 이미 ROS 규약(xyzw)으로 준다. 여기서 뒤집지 않는다.
            obj.pose.orientation = transform.transform.rotation
            msg.objects.append(obj)

        self._publisher.publish(msg)
        self._heartbeat(len(msg.objects))
        self._publish_fixtures(msg.header.stamp)

    def _publish_fixtures(self, stamp) -> None:
        """고정물 위치를 낸다. 읽기에 실패한 동안은 **아무것도 내지 않는다**."""
        if self._fixtures_publisher is None:
            return
        now = time.monotonic()
        if now - self._fixtures_read_at >= self._fixtures_reload_sec:
            self._fixtures_read_at = now
            self._reload_fixtures()
        if self._fixture_poses is None:
            return
        self._fixtures_publisher.publish(
            fixtures_message(self._fixture_poses, self._base_frame, stamp))

    def _reload_fixtures(self) -> None:
        from robot_control.scene.fixtures import fixtures_path, simulator_poses

        backend = self._fixtures_backend
        try:
            poses = simulator_poses(backend, fixtures_path(backend))
        except Exception as exc:  # 파일 · 마운트 · 형식 오류가 여럿이라 통째로 잡는다
            # 옛 위치를 남기지 않는다 — 계속 내면 트윈이 옛 자리를 믿는다.
            self._fixture_poses = None
            error = f'{type(exc).__name__}: {exc}'
            now = time.monotonic()
            if error != self._fixtures_error or now - self._fixtures_error_logged >= _HEARTBEAT_SEC:
                self._fixtures_error_logged = now
                self.get_logger().error(f'fixtures not published — cannot read positions: {error}')
            self._fixtures_error = error
            return
        if poses != self._fixture_poses:
            self.get_logger().info('fixtures: ' + ', '.join(
                f'{name} at ({xyz[0]:+.4f}, {xyz[1]:+.4f}, {xyz[2]:+.4f})'
                for name, (xyz, _) in sorted(poses.items())))
        self._fixture_poses = poses
        self._fixtures_error = None

    # ------------------------------------------------------------------
    # /scene/reset — 설정 파일을 고치고 씬을 다시 시작한다 (설계서 §3)
    # ------------------------------------------------------------------

    def _on_scene_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(state, dict):
            with self._state_lock:
                self._scene_state = state
                self._scene_state_at = time.monotonic()

    def _state(self) -> tuple:
        with self._state_lock:
            return dict(self._scene_state), time.monotonic() - self._scene_state_at

    def _on_reset(self, request: ResetScene.Request,
                  response: ResetScene.Response) -> ResetScene.Response:
        began = time.monotonic()
        try:
            applied = self._reset(request)
        except _ResetFailed as exc:
            response.success = False
            response.message = str(exc)
            response.applied_count = 0
            self.get_logger().error(f'scene reset failed: {exc}')
            return response
        except Exception as exc:  # 예상 못 한 예외도 응답은 보낸다 — 새면 호출자가 한도까지 기다린다
            response.success = False
            response.message = f'unexpected error: {type(exc).__name__}: {exc}'
            response.applied_count = 0
            self.get_logger().error(f'scene reset failed unexpectedly: {exc!r}')
            return response
        response.success = True
        response.message = ''
        response.applied_count = applied
        self.get_logger().info(f'scene reset applied: {applied} object(s) in '
                               f'{time.monotonic() - began:.1f} s (scene={request.scene!r}, '
                               f'seed={request.seed})')
        return response

    def _reset(self, request: ResetScene.Request) -> int:
        from robot_control.backend_profiles import BACKEND_PROFILES
        from robot_control.functionbay import chart_wait, sim_db
        from robot_control.functionbay.scene_layout import (
            LayoutError, Limits, Requested, host_of, plan_layout)
        from robot_control.scene.fixtures import load_fixtures

        backend = self._fixtures_backend
        peg = self._peg_spec()
        try:
            fixtures = load_fixtures(backend)
            limits = Limits(x=tuple(self.get_parameter('workspace_x').value),
                            y=tuple(self.get_parameter('workspace_y').value),
                            fixture_gap=float(self.get_parameter('fixture_gap').value))
            requested = [Requested(o.name, (o.pose.position.x, o.pose.position.y, o.pose.position.z),
                                   (o.pose.orientation.x, o.pose.orientation.y,
                                    o.pose.orientation.z, o.pose.orientation.w))
                         for o in request.objects]
            plan = plan_layout(requested, fixtures, peg['name'], float(peg['dimensions'][0]), limits)
        except (LayoutError, OSError, ValueError, KeyError, ET.ParseError) as exc:
            raise _ResetFailed(str(exc)) from exc

        state, age = self._state()
        if age > _STATE_FRESH_SEC:
            raise _ResetFailed(f'no {_SCENE_STATE_TOPIC} for {age:.1f} s — is the simulator running '
                               'and connected to the endpoint?')

        scene = BACKEND_PROFILES[backend].get('sim_scene')
        try:
            database = sim_db.database_root(backend)
            joints = sim_db.read_floating_joints(database, scene)
            _, chart_sec, final = chart_wait.chart_of(database, scene)
        # 씬 설정 · 차트가 XML 이면 깨진 파일은 `ParseError`(`SyntaxError` 계열)로 온다.
        except (OSError, ValueError, ET.ParseError) as exc:
            raise _ResetFailed(f'cannot read the simulator database: {exc}') from exc
        links = {name: fixtures[name].source_body for name in fixtures}
        links[peg['name']] = peg.get('frame', peg['name'])
        missing = sorted(link for link in links.values() if link not in joints)
        if missing:
            raise _ResetFailed(f'scene {scene!r} has no floating joint for {missing}')

        self._backup(database, [joints[link].path for link in links.values()])
        written = []
        for name, xyz in sorted(plan.items()):
            joint = joints[links[name]]
            if any(abs(a - b) > 1e-9 for a, b in zip(joint.xyz, xyz)) or any(joint.rpy):
                # 조인트마다 따로 교체하므로 중간에 실패하면 앞서 쓴 것은 새 값으로 남는다 —
                # 서비스 콜백 밖으로 예외를 흘리면 응답이 안 가므로 실패 응답으로 바꾼다.
                try:
                    sim_db.write_floating_origin(joint, xyz, (0.0, 0.0, 0.0))
                except (OSError, ValueError) as exc:
                    raise _ResetFailed(f'cannot write {name} to {joint.path}: {exc} '
                                       f'(already written: {written or "none"}; the scene was '
                                       'not restarted)') from exc
                written.append(name)
        self.get_logger().info('scene reset: wrote ' + ', '.join(
            f'{n} ({x:+.4f}, {y:+.4f}, {z:+.4f})' for n, (x, y, z) in sorted(plan.items()))
            + f' — peg in {host_of(plan, peg["name"])}')
        # 바뀐 고정물 위치를 다음 틱에 바로 낸다.
        self._fixtures_read_at = float('-inf')

        self._restart_scene()
        self._wait_chart(chart_sec, final)
        self._wait_peg(peg.get('frame', peg['name']), plan[peg['name']])
        return len(plan)

    def _peg_spec(self) -> dict:
        if len(self._objects) != 1:
            raise _ResetFailed(f'reset expects exactly one manipulated object in the scene config, '
                               f'got {[o["name"] for o in self._objects]}')
        return self._objects[0]

    def _backup(self, database: str, paths: list) -> None:
        """처음 쓰기 전에 원본을 한 번 복사한다 — 노드 하나당 한 벌."""
        if self._backed_up:
            return
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        folder = os.path.join(database, f'rdfp_backup_{stamp}')
        try:
            os.makedirs(folder, exist_ok=True)
            for path in paths:
                shutil.copy2(path, folder)
        except OSError as exc:
            raise _ResetFailed(f'cannot back up the layout files to {folder}: {exc}') from exc
        self._backed_up = True
        self.get_logger().info(f'scene reset: original layout files backed up to {folder}')

    def _send_until(self, publisher, done: Callable[[dict], bool], what: str) -> None:
        """`done(state)` 가 설 때까지 1 s 마다 다시 보낸다. 중복 수신은 무해했다(설계서 부록 A F6)."""
        attempts = int(self.get_parameter('reset_send_attempts').value)
        sent = 0
        next_send = 0.0
        deadline = time.monotonic() + attempts + 2.0
        while time.monotonic() < deadline:
            state, _ = self._state()
            if done(state):
                self.get_logger().info(f'scene reset: {what} confirmed after {sent} send(s) '
                                       f'(state {state.get("state")!r}, run_id {state.get("run_id")})')
                return
            if time.monotonic() >= next_send and sent < attempts:
                publisher.publish(String())
                sent += 1
                next_send = time.monotonic() + 1.0
            time.sleep(0.05)
        state, _ = self._state()
        raise _ResetFailed(f'{what} was not confirmed after {sent} send(s) — {_SCENE_STATE_TOPIC} '
                           f'is {state.get("state")!r}. The layout files are written; the layout '
                           'applies at the next start')

    def _restart_scene(self) -> None:
        self._send_until(self._stop_pub, lambda s: s.get('state') != 'running', 'stop')
        self._send_until(self._start_pub, lambda s: s.get('state') == 'running', 'start')
        # 시작하면 시뮬레이터의 TF stamp 가 되감길 수 있다 — 버퍼에 남은 옛 peg 자리가 더 새것으로
        # 보이면 아래 확인이 옛 자리를 읽는다.
        self._buffer.clear()

    def _wait_chart(self, chart_sec: float, final: list) -> None:
        from robot_control.functionbay.chart_wait import ChartWatcher

        watcher = ChartWatcher(chart_sec, final, time.monotonic())
        group = MutuallyExclusiveCallbackGroup()
        subs = [self.create_subscription(
                    JointState, _ARM_REPORT_TOPIC,
                    lambda m: watcher.add_arm(time.monotonic(), m.position), 50, callback_group=group),
                self.create_subscription(
                    JointState, _GRIPPER_REPORT_TOPIC,
                    lambda m: watcher.add_gripper(time.monotonic(), m.position), 50,
                    callback_group=group)]
        timeout = float(self.get_parameter('reset_chart_timeout_sec').value)
        why = 'no arm report yet'
        try:
            while time.monotonic() - watcher.began < timeout:
                finished, why = watcher.done(time.monotonic())
                if finished:
                    self.get_logger().info(f'scene reset: start chart finished — {why}')
                    return
                time.sleep(0.1)
            raise _ResetFailed(f'the start chart did not finish in {timeout:g} s — {why}')
        finally:
            for sub in subs:
                self.destroy_subscription(sub)

    def _wait_peg(self, frame: str, wanted: tuple) -> None:
        """peg 가 요청 자리에 `reset_settle_sec` 동안 머무는지 본다. 다시 시도하지 않는다."""
        settle = float(self.get_parameter('reset_settle_sec').value)
        timeout = float(self.get_parameter('reset_settle_timeout_sec').value)
        tol_xy = float(self.get_parameter('peg_tolerance_xy').value)
        tol_z = float(self.get_parameter('peg_tolerance_z').value)
        began = time.monotonic()
        inside_since = None
        last = None
        while time.monotonic() - began < timeout:
            try:
                t = self._buffer.lookup_transform(self._base_frame, frame, rclpy.time.Time(),
                                                  timeout=Duration(seconds=0.0)).transform.translation
                last = (t.x, t.y, t.z)
            except Exception:  # tf2 예외 계열이 여럿이라 통째로 잡는다
                last = None
            ok = (last is not None and abs(last[0] - wanted[0]) <= tol_xy
                  and abs(last[1] - wanted[1]) <= tol_xy and abs(last[2] - wanted[2]) <= tol_z)
            now = time.monotonic()
            if not ok:
                inside_since = None
            elif inside_since is None:
                inside_since = now
            elif now - inside_since >= settle:
                self.get_logger().info(f'scene reset: peg settled at ({last[0]:+.4f}, {last[1]:+.4f}, '
                                       f'{last[2]:+.4f})')
                return
            time.sleep(0.1)
        where = ('no transform' if last is None
                 else f'({last[0]:+.4f}, {last[1]:+.4f}, {last[2]:+.4f})')
        raise _ResetFailed(f'peg did not settle at ({wanted[0]:+.4f}, {wanted[1]:+.4f}, '
                           f'{wanted[2]:+.4f}) within {timeout:g} s — last seen {where}')

    def _heartbeat(self, resolved: int) -> None:
        """풀린 물체 수가 바뀌거나 일정 시간이 지나면 한 줄 남긴다.

        발행은 2 Hz 주기이므로 매 회 찍으면 로그가 묻힌다. 반대로 아무것도 안 찍으면
        **'조용히 0개 발행' 과 정상을 구분할 수 없다.**
        """
        now = time.time()
        changed = resolved != self._last_resolved
        if not changed and now - self._last_heartbeat < _HEARTBEAT_SEC:
            return
        self._last_heartbeat = now
        self._last_resolved = resolved
        if resolved:
            self.get_logger().info(f'scene: {resolved}/{len(self._objects)} object(s) resolved')
        else:
            self.get_logger().warning(
                f'scene: 0/{len(self._objects)} object(s) resolved — publishing an empty '
                'SceneObjects. Check the simulator object TF and the world->base static TF.')


class _ResetFailed(Exception):
    """리셋을 멈추는 실패. 메시지가 그대로 서비스 응답이 된다."""


def fixtures_message(poses: dict, frame: str, stamp) -> SceneObjects:
    """`이름 → (xyz, rpy)` 를 `SceneObjects` 로. 형상은 싣지 않는다(정의 json 에 있다).

    rpy 는 URDF 규약(시뮬레이터 설정 파일)이라 :func:`quat_from_rpy` 로 바꾼다.
    """
    msg = SceneObjects()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    for name in sorted(poses):
        xyz, rpy = poses[name]
        obj = SceneObject()
        obj.name = name
        obj.type = _FIXTURE_TYPE
        obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = (float(v) for v in xyz)
        q = quat_from_rpy(*rpy)
        obj.pose.orientation.x, obj.pose.orientation.y = q[0], q[1]
        obj.pose.orientation.z, obj.pose.orientation.w = q[2], q[3]
        msg.objects.append(obj)
    return msg


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = FunctionbaySceneStateNode()
        # `/scene/reset` 콜백이 10~15 s 기다리는 동안에도 발행 · 수신이 돌아야 한다.
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    main()
