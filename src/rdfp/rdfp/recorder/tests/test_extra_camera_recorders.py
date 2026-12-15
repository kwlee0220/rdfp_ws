"""추가 카메라 레코더 배선 — 씬 정의 파일의 손목 카메라에 레코더가 하나 더 붙는가 (2026-12-15).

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
    }]


def test_extra_camera_prefix_differs_from_the_main_recorder(collect):
    """주 레코더의 파일 접두사(`session`)와 같으면 같은 자리에서 이름이 겹칠 수 있다."""
    for camera in collect._backend_defaults('panda_isaac')['extra_cameras']:
        assert camera['name'] != 'session'


def test_backends_without_a_scene_camera_block_add_nothing(collect):
    """펑션베이 · mock 에는 추가 카메라가 없다 — 빈 레코더를 띄우면 0 프레임 영상만 쌓인다."""
    for name in ('panda_functionbay', 'panda_mock'):
        assert collect._backend_defaults(name)['extra_cameras'] == [], name
