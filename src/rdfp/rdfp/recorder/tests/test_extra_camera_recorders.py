"""추가 카메라 레코더 배선 — 손목 카메라에 레코더가 하나 더 붙는가 (Isaac 2026-12-15 · 펑션베이 12-17).

Isaac 의 `isaac_scene.json` 은 주 카메라(`camera`) 말고 `wrist_camera` 를 선언한다. 주 레코더는
`camera` 만 보므로, 추가 블록마다 레코더를 하나씩 더 띄우지 않으면 **손목 영상은 발행만 되고
아무 데도 안 남는다** — 오류 없이.
"""

from __future__ import annotations

import importlib.util
import json
import pathlib

import pytest

pytest.importorskip('launch')
pytest.importorskip('robot_control')

from ament_index_python.packages import get_package_share_directory  # noqa: E402

_LAUNCH_FILE = (pathlib.Path(get_package_share_directory('rdfp'))
                / 'launch' / 'rdfp_collect.launch.py')
_SCENE_JSON = (pathlib.Path(get_package_share_directory('robot_control'))
               / 'config' / 'isaac_scene.json')


@pytest.fixture(scope='module')
def collect():
    if not _LAUNCH_FILE.is_file():
        pytest.skip(f'{_LAUNCH_FILE} 없음 (colcon build 를 먼저 돌린다)')
    spec = importlib.util.spec_from_file_location('rdfp_collect_launch_extra', _LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_isaac_records_the_wrist_camera(collect):
    """토픽 · 해상도 · fps 가 씬 파일의 `wrist_camera` 블록과 같아야 한다 — 레코더는 CFR 이다."""
    wrist = json.loads(_SCENE_JSON.read_text(encoding='utf-8'))['wrist_camera']

    cameras = collect._backend_defaults('panda_isaac')['extra_cameras']

    assert cameras == [{
        'name': wrist['name'],
        'image_topic': wrist['image_topic'],
        'resolution': f"{wrist['resolution'][0]}x{wrist['resolution'][1]}",
        'fps': wrist['fps'],
        'input_format': 'rawvideo',
    }]


def test_functionbay_records_the_wrist_camera_from_the_profile(collect):
    """펑션베이 손목 카메라는 프로파일 `camera.wrist_*` 가 정본이고, 재stamp 중계 출력을 JPEG 그대로 받는다.

    시뮬레이터 원본(`simulator.wrist_camera_compressed_topic`)을 받으면 stamp 가 관절과 다른 축이고
    `frame_id` 도 고정 카메라와 같아 데이터에서 둘을 가를 수 없다.
    """
    from robot_control.backends import get_backend
    backend = get_backend('panda_functionbay')

    cameras = collect._backend_defaults('panda_functionbay')['extra_cameras']

    assert cameras == [{
        'name': 'wrist_camera',
        'image_topic': backend.value('camera', 'wrist_compressed_topic'),
        'resolution': backend.value('camera', 'wrist_resolution'),
        'fps': backend.value('camera', 'wrist_fps'),
        'input_format': 'mjpeg',
    }]
    assert cameras[0]['image_topic'] != backend.value('simulator', 'wrist_camera_compressed_topic')


def test_wrist_camera_name_is_the_same_on_isaac_and_functionbay(collect):
    """파일 접두사 · 레코더 노드 이름이 백엔드마다 다르면 export · 학습 쪽이 카메라를 따로 불러야 한다."""
    names = {b: [c['name'] for c in collect._backend_defaults(b)['extra_cameras']]
             for b in ('panda_isaac', 'panda_functionbay')}
    assert names == {'panda_isaac': ['wrist_camera'], 'panda_functionbay': ['wrist_camera']}


def test_extra_camera_prefix_differs_from_the_main_recorder(collect):
    """주 레코더의 파일 접두사(`session`)와 같으면 같은 자리에서 이름이 겹칠 수 있다."""
    for camera in collect._backend_defaults('panda_isaac')['extra_cameras']:
        assert camera['name'] != 'session'


def test_backends_without_a_wrist_camera_add_nothing(collect):
    """mock 에는 추가 카메라가 없다 — 빈 레코더를 띄우면 0 프레임 영상만 쌓인다."""
    for name in ('panda_mock', 'panda_mock_jgpc'):
        assert collect._backend_defaults(name)['extra_cameras'] == [], name
