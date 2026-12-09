"""`FunctionbaySceneStateNode` 의 설정 해석과 `SceneObject` 변환 테스트.

TF 를 실제로 받는 부분은 시뮬레이터가 필요하므로 여기서 다루지 않는다. 대신 **우리가
채우는 쪽**(설정 파일 해석)과 **변환 규약**(단위·쿼터니언 순서·계약 필드)을 고정한다 —
조용히 틀릴 수 있는 것이 그쪽이기 때문이다.
"""

from __future__ import annotations

import json
import os

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('rdfp_msgs')
pytest.importorskip('tf2_ros')

import rclpy                                                          # noqa: E402
from geometry_msgs.msg import TransformStamped                        # noqa: E402
from std_msgs.msg import String                                       # noqa: E402

from robot_control.functionbay import sim_db                          # noqa: E402
from robot_control.functionbay.scene_state_node import (              # noqa: E402
    FunctionbaySceneStateNode, fixtures_message,
)
from robot_control.functionbay.tests.fake_sim_db import make_database  # noqa: E402


@pytest.fixture(scope='module', autouse=True)
def _ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _write_config(tmp_path, objects):
    path = tmp_path / 'scene.json'
    path.write_text(json.dumps({'objects': objects}), encoding='utf-8')
    return str(path)


@pytest.fixture
def node_factory(tmp_path):
    """`config_file` 은 **생성자에서 읽히므로** `parameter_overrides` 로 미리 넣는다.

    그냥 만들고 `set_parameters` 로 바꾸면 이미 share 의 기본 설정을 읽은 뒤다.
    """
    created = []

    def make(objects):
        path = _write_config(tmp_path, objects)
        node = FunctionbaySceneStateNode(
            parameter_overrides=[rclpy.parameter.Parameter(
                'config_file', rclpy.Parameter.Type.STRING, path)])
        created.append(node)
        return node

    yield make
    for n in created:
        n.destroy_node()


def test_dynamic_filter_keeps_only_targets(node_factory):
    """`dynamic: true` 인 물체만 싣는다 — `/scene/objects` 는 조작 대상 채널이다."""
    node = node_factory([
        {'name': 'peg', 'frame': 'peg_round_16', 'type': 'cylinder',
         'dimensions': [0.05, 0.008], 'dynamic': True},
        {'name': 'peg_hole', 'frame': 'peg_hole_round_16', 'type': 'cylinder',
         'dimensions': [0.01, 0.009], 'dynamic': False},
        {'name': 'tray', 'frame': 'peg_tray_round_16', 'type': 'box'},
    ])
    objects = node._load_objects()
    assert [o['name'] for o in objects] == ['peg']


def test_frame_defaults_to_name(node_factory):
    """`frame` 이 없으면 `name` 을 프레임 이름으로 쓴다."""
    node = node_factory([{'name': 'peg_round_16', 'type': 'cylinder', 'dynamic': True}])
    spec = node._load_objects()[0]
    assert spec.get('frame', spec['name']) == 'peg_round_16'


def test_explicit_config_file_wins(node_factory, tmp_path):
    """`config_file` 을 주면 패키지 share 대신 그것을 읽는다."""
    node = node_factory([{'name': 'peg', 'type': 'cylinder', 'dynamic': True}])
    assert node._config_path() == str(tmp_path / 'scene.json')


def test_empty_config_file_means_unset(node_factory):
    """빈 문자열은 '지정 안 함' 이라는 유효한 뜻이다 — share 경로로 떨어져야 한다."""
    node = node_factory([{'name': 'peg', 'type': 'cylinder', 'dynamic': True}])
    node.set_parameters([rclpy.parameter.Parameter(
        'config_file', rclpy.Parameter.Type.STRING, '   ')])
    assert node._config_path().endswith('functionbay_scene.json')


def _transform(x, y, z, quat):
    t = TransformStamped()
    t.transform.translation.x = x
    t.transform.translation.y = y
    t.transform.translation.z = z
    (t.transform.rotation.x, t.transform.rotation.y,
     t.transform.rotation.z, t.transform.rotation.w) = quat
    return t


def test_quaternion_is_copied_verbatim():
    """**tf2 결과를 뒤집지 않는다.** 시뮬레이터가 ROS 규약 xyzw 로 주기 때문이다.

    순서를 틀려도 노름이 1 이라 어떤 검사도 통과하고 결과가 '그럴듯하게 틀린 자세'로
    나오므로, 변환 코드를 두지 않는 것 자체가 계약이다 (`SceneObject.msg` 의 경고).
    """
    from rdfp_msgs.msg import SceneObject
    tf = _transform(0.5, -0.1, 0.028, (0.1, 0.2, 0.3, 0.927))
    obj = SceneObject()
    obj.pose.orientation = tf.transform.rotation
    assert (obj.pose.orientation.x, obj.pose.orientation.y,
            obj.pose.orientation.z, obj.pose.orientation.w) == (0.1, 0.2, 0.3, 0.927)


def test_negative_w_is_a_valid_identity():
    """실측에서 항등이 `(0,0,0,-1)` 로 왔다 — `w >= 0` 을 가정하면 오판한다.

    `q` 와 `-q` 는 같은 회전이다. 이 테스트는 값을 검증하는 것이 아니라 **그 전제를
    코드에 남기는 것**이 목적이다.
    """
    import math
    q = (0.0, 0.0, 0.0, -1.0)
    assert math.isclose(math.sqrt(sum(c * c for c in q)), 1.0)
    # 회전각은 부호와 무관하게 0 이다.
    assert math.isclose(2 * math.degrees(math.acos(min(1.0, abs(q[3])))), 0.0, abs_tol=1e-9)


def test_shipped_config_matches_measured_peg():
    """패키지에 넣은 설정이 실측 치수와 맞는지 고정한다.

    `peg_round_16mm.obj` 경계 상자에서 산출한 값이다 — 지름 16.0 mm · 높이 50.0 mm.
    `dimensions` 는 `SolidPrimitive` 순서라 cylinder 는 **[높이, 반지름]** 이다.
    """
    from ament_index_python.packages import get_package_share_directory
    import os
    path = os.path.join(get_package_share_directory('robot_control'),
                        'config', 'functionbay_scene.json')
    with open(path, encoding='utf-8') as f:
        config = json.load(f)
    targets = [o for o in config['objects'] if o.get('dynamic', False)]
    assert len(targets) == 1, '조작 대상은 peg 하나다'
    peg = targets[0]
    assert peg['name'] == 'peg'
    assert peg['frame'] == 'peg_round_16', '시뮬레이터가 내보내는 TF 프레임 이름이다'
    assert peg['type'] == 'cylinder'
    assert peg['dimensions'] == [0.05, 0.008], '[높이, 반지름] 순서'


# ----- /scene/fixtures — 고정물 위치 (설계서 §2.2) ------------------------------------


def test_fixtures_message_carries_positions_without_geometry():
    """위치만 싣는다 — 형상은 정의 json 에 있고, 받는 쪽이 합친다."""
    from builtin_interfaces.msg import Time
    msg = fixtures_message({'peg_tray': ((0.4, -0.2, 0.003), (0.0, 0.0, 0.0)),
                            'peg_hole': ((0.5, 0.0, 0.003), (0.0, 0.0, 0.0))},
                           'panda_link0', Time(sec=12, nanosec=5))

    assert msg.header.frame_id == 'panda_link0'
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 5)
    assert [o.name for o in msg.objects] == ['peg_hole', 'peg_tray']
    tray = msg.objects[1]
    assert (tray.pose.position.x, tray.pose.position.y, tray.pose.position.z) == (0.4, -0.2, 0.003)
    assert tray.pose.orientation.w == 1.0 and list(tray.dimensions) == []


def test_fixtures_message_turns_urdf_yaw_into_a_quaternion():
    import math
    from builtin_interfaces.msg import Time
    msg = fixtures_message({'peg_hole': ((0.5, 0.0, 0.003), (0.0, 0.0, math.pi / 2))},
                           'panda_link0', Time())
    q = msg.objects[0].pose.orientation
    assert math.isclose(q.z, math.sin(math.pi / 4)) and math.isclose(q.w, math.cos(math.pi / 4))


@pytest.fixture
def fixtures_node(tmp_path, monkeypatch, node_factory):
    """고정물을 가짜 설정 DB 에서 읽는 노드."""
    database = make_database(str(tmp_path / 'MMR_Database'))
    monkeypatch.setenv(sim_db.DATABASE_ENV, database)
    node = node_factory([{'name': 'peg', 'type': 'cylinder', 'dynamic': True}])
    return node, database


def test_node_reads_fixture_positions_from_the_simulator_database(fixtures_node):
    node, _ = fixtures_node

    node._reload_fixtures()

    assert node._fixture_poses['peg_hole'][0] == (0.5, 0.0, 0.003)
    assert node._fixture_poses['peg_tray'][0] == (0.5, -0.1, 0.003)


def test_node_picks_up_a_moved_fixture_on_the_next_read(fixtures_node):
    """F8 회귀 — 배치를 바꾸면 다음 읽기가 새 자리를 낸다."""
    node, database = fixtures_node
    node._reload_fixtures()

    tray = sim_db.read_floating_joints(database, 't1')['peg_tray_round_16']
    sim_db.write_floating_origin(tray, (0.4, -0.2, 0.003))
    node._reload_fixtures()

    assert node._fixture_poses['peg_tray'][0] == (0.4, -0.2, 0.003)


def test_node_stops_publishing_when_the_positions_cannot_be_read(fixtures_node, monkeypatch, tmp_path):
    """**읽기에 실패하면 옛 위치를 계속 내지 않는다** — 트윈이 옛 자리를 믿게 된다."""
    node, _ = fixtures_node
    node._reload_fixtures()
    assert node._fixture_poses is not None

    published = []
    node._fixtures_publisher = type('P', (), {'publish': lambda self, m: published.append(m)})()
    monkeypatch.setenv(sim_db.DATABASE_ENV, str(tmp_path / 'unmounted'))
    node._fixtures_read_at = float('-inf')
    node._publish_fixtures(node.get_clock().now().to_msg())

    assert node._fixture_poses is None
    assert published == []


def test_empty_fixtures_backend_disables_the_topic(tmp_path):
    path = _write_config(tmp_path, [{'name': 'peg', 'type': 'cylinder', 'dynamic': True}])
    node = FunctionbaySceneStateNode(parameter_overrides=[
        rclpy.parameter.Parameter('config_file', rclpy.Parameter.Type.STRING, path),
        rclpy.parameter.Parameter('fixtures_backend', rclpy.Parameter.Type.STRING, '')])
    try:
        assert node._fixtures_publisher is None
        node._publish_fixtures(node.get_clock().now().to_msg())   # 아무 일도 없어야 한다
    finally:
        node.destroy_node()


# ----- /scene/reset — 설정 파일을 고치고 씬을 다시 시작한다 (설계서 §3) ---------------

PEG = {'name': 'peg', 'frame': 'peg_round_16', 'type': 'cylinder', 'dimensions': [0.05, 0.008],
       'dynamic': True}


def _request(hole=(0.5, 0.0), tray=(0.5, -0.1), peg=(0.5, -0.1)):
    from rdfp_msgs.msg import SceneObject
    from rdfp_msgs.srv import ResetScene
    request = ResetScene.Request()
    for name, (x, y) in (('peg_hole', hole), ('peg_tray', tray), ('peg', peg)):
        obj = SceneObject()
        obj.name = name
        obj.pose.position.x, obj.pose.position.y = x, y
        request.objects.append(obj)
    return request


@pytest.fixture
def reset_node(tmp_path, monkeypatch, node_factory):
    """가짜 설정 DB 위의 노드. 씬 재시작 · 차트 · peg 확인은 기록만 하는 가짜로 바꾼다."""
    from robot_control.functionbay import chart_wait
    database = make_database(str(tmp_path / 'MMR_Database'))
    monkeypatch.setenv(sim_db.DATABASE_ENV, database)
    monkeypatch.setattr(chart_wait, 'chart_of', lambda db, scene: ('rdfp_ready_t1', 4.0, [0.0] * 7))
    node = node_factory([PEG])
    calls = []
    node._restart_scene = lambda: calls.append('restart')
    node._wait_chart = lambda sec, final: calls.append(('chart', sec))
    node._wait_peg = lambda frame, wanted: calls.append(('peg', frame, wanted))
    node._on_scene_state(String(data='{"state": "running", "run_id": 1}'))
    return node, database, calls


def _files(database):
    folder = os.path.join(database, 'Database', 'VariableModel')
    return {n: open(os.path.join(folder, n), 'rb').read() for n in sorted(os.listdir(folder))}


def _call(node, request):
    from rdfp_msgs.srv import ResetScene
    return node._on_reset(request, ResetScene.Response())


def test_reset_writes_the_layout_and_restarts_the_scene(reset_node):
    node, database, calls = reset_node

    response = _call(node, _request(hole=(0.45, 0.1), tray=(0.4, -0.2), peg=(0.45, 0.1)))

    assert response.success, response.message
    assert response.applied_count == 3
    joints = sim_db.read_floating_joints(database, 't1')
    assert joints['peg_hole_round_16'].xyz == (0.45, 0.1, 0.003)
    assert joints['peg_tray_round_16'].xyz == (0.4, -0.2, 0.003)
    assert joints['peg_round_16'].xyz == pytest.approx((0.45, 0.1, 0.028001))
    assert calls[0] == 'restart' and calls[1] == ('chart', 4.0)
    assert calls[2][:2] == ('peg', 'peg_round_16')
    backups = [n for n in os.listdir(database) if n.startswith('rdfp_backup_')]
    assert len(backups) == 1, '처음 쓰기 전에 원본을 한 벌 남긴다'


def test_a_bad_layout_touches_nothing(reset_node):
    """검증에서 걸리면 파일도 씬도 그대로다 — 반쯤 바뀐 배치를 남기지 않는다."""
    node, database, calls = reset_node
    before = _files(database)

    response = _call(node, _request(hole=(0.5, -0.05)))        # 트레이와 겹친다

    assert not response.success and 'too close' in response.message
    assert _files(database) == before and calls == []


def test_reset_refuses_without_a_live_scene_state(reset_node):
    """시뮬레이터가 안 붙어 있으면 파일을 쓰지 않는다 — 쓰고 나서 재시작에 실패하면 다음
    시작 때 아무도 모르는 배치가 적용된다."""
    node, database, calls = reset_node
    before = _files(database)
    node._scene_state_at = float('-inf')

    response = _call(node, _request())

    assert not response.success and '/scene/state' in response.message
    assert _files(database) == before and calls == []


def test_a_failed_restart_is_reported(reset_node):
    from robot_control.functionbay.scene_state_node import _ResetFailed
    node, _, _ = reset_node

    def fail():
        raise _ResetFailed('start was not confirmed')
    node._restart_scene = fail

    response = _call(node, _request())

    assert not response.success and 'start was not confirmed' in response.message


def test_a_failed_write_is_reported_with_what_was_already_written(reset_node, monkeypatch):
    """쓰기는 조인트마다 따로라 중간에 실패하면 앞서 쓴 것은 새 값으로 남는다 — 예외가
    서비스 콜백 밖으로 새면 응답이 안 가므로 실패 응답으로 돌아와야 하고, 무엇이 이미
    바뀌었는지 알려야 한다. 씬은 재시작하지 않는다."""
    node, database, calls = reset_node
    real_write = sim_db.write_floating_origin
    written = []

    def flaky_write(joint, xyz, rpy):
        if written:
            raise OSError('disk full')
        real_write(joint, xyz, rpy)
        written.append(joint.name)
    monkeypatch.setattr(sim_db, 'write_floating_origin', flaky_write)
    request = _request(hole=(0.45, 0.1), tray=(0.4, -0.2), peg=(0.45, 0.1))

    response = _call(node, request)

    assert not response.success and response.applied_count == 0
    assert 'disk full' in response.message and 'not restarted' in response.message
    # 계획은 이름순(peg → peg_hole → peg_tray)으로 쓰므로 peg 만 써졌다.
    assert "already written: ['peg']" in response.message
    assert calls == [], '쓰기에 실패하면 씬을 다시 시작하지 않는다'
    joints = sim_db.read_floating_joints(database, 't1')
    assert joints['peg_round_16'].xyz == pytest.approx((0.45, 0.1, 0.028001))
    assert joints['peg_hole_round_16'].xyz != (0.45, 0.1, 0.003)

    # 같은 배치를 다시 부르면 파일을 다시 읽어 값이 다른 조인트만 쓴다.
    rewritten = []

    def counting_write(joint, xyz, rpy):
        real_write(joint, xyz, rpy)
        rewritten.append(joint.name)
    monkeypatch.setattr(sim_db, 'write_floating_origin', counting_write)

    response = _call(node, request)

    assert response.success, response.message
    by_joint = {j.name: body for body, j in sim_db.read_floating_joints(database, 't1').items()}
    assert sorted(by_joint[name] for name in rewritten) == ['peg_hole_round_16', 'peg_tray_round_16']


def test_a_broken_chart_file_is_reported_before_anything_is_written(reset_node, monkeypatch):
    """깨진 차트 XML 은 `ParseError`(`SyntaxError` 계열)로 오므로 `OSError` · `ValueError` 만
    잡으면 서비스 콜백 밖으로 샌다. 차트는 쓰기 전에 읽으므로 파일도 그대로여야 한다."""
    import xml.etree.ElementTree as ET
    from robot_control.functionbay import chart_wait
    node, database, calls = reset_node
    before = _files(database)
    monkeypatch.setattr(chart_wait, 'chart_of', lambda db, scene: ET.fromstring('<Chart><Arm>'))

    response = _call(node, _request(hole=(0.45, 0.1), tray=(0.4, -0.2), peg=(0.45, 0.1)))

    assert not response.success and 'cannot read the simulator database' in response.message
    assert _files(database) == before and calls == []


def test_an_unexpected_error_still_gets_a_failure_response(reset_node):
    """예상 못 한 예외도 `success=false` 로 돌아온다 — 응답이 안 가면 호출자(트윈)는 자기
    한도(30 s)까지 기다린 뒤 원인 없는 TIMEOUT 만 본다."""
    node, _, _ = reset_node

    def boom():
        raise RuntimeError('boom')
    node._restart_scene = boom

    response = _call(node, _request(hole=(0.45, 0.1), tray=(0.4, -0.2), peg=(0.45, 0.1)))

    assert not response.success and response.applied_count == 0
    assert 'RuntimeError: boom' in response.message
