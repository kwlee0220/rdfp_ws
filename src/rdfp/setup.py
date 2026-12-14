import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rdfp'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*'))),
        (os.path.join('share', package_name, 'dataset', 'sql'),
            glob(os.path.join('rdfp', 'dataset', 'sql', '*.sql'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kwlee',
    maintainer_email='kwlee@todo.todo',
    description='Learning-data collection layer — session lifecycle, recording, dataset ingest/replay, teleop',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # teleop
            'teleop_keyboard = rdfp.teleop.teleop_keyboard:main',
            'session_teleop = rdfp.teleop.session_teleop:main',
            'teleop_retarget = rdfp.teleop.teleop_retarget_node:main',
            'clutch_pedal = rdfp.teleop.clutch_pedal_node:main',
            # camera (세션 상태를 인지하는 카메라 어댑터)
            'rdfp_camera_node = rdfp.camera.rdfp_camera_node:main',
            'rdfp_image_viewer_node = rdfp.camera.rdfp_image_viewer_node:main',
            # session
            'session_control_node = rdfp.session.session_control_node:main',
            # recorder
            'image_recorder_node = rdfp.recorder.image_recorder_node:main',
            'rdfp_image_recorder = rdfp.recorder.rdfp_image_recorder_node:main',
            # inference (P1 — torch · lerobot 은 학습 venv 에서; scripts/run_act_inference.sh)
            'act_inference_node = rdfp.inference.act_inference_node:main',
            # dataset / rosbag
            'rosbag = rdfp.rosbag.cli:main',
            'import = rdfp.dataset.import_cmd:main',
            'replay = rdfp.dataset.replay_cmd:main',
            'stats = rdfp.dataset.stats_cmd:main',
            'export = rdfp.dataset.export_cmd:main',
            'list = rdfp.dataset.list_cmd:main',
            'init-db = rdfp.dataset.init_db_cmd:main',
            'replay-gui = rdfp.dataset.replay_gui_cmd:main',
            # 옛 이름 — 새 이름을 알린 뒤 같은 일을 한다 (docs/rdfpctl_사용자_가이드.md 9.2절)
            'replay_gui = rdfp.dataset.replay_gui_cmd:main_legacy_name',
            'episode-delete = rdfp.dataset.episode_delete_cmd:main',
            'recordings-prune = rdfp.dataset.recordings_prune_cmd:main',
            'coverage-check = rdfp.dataset.coverage_cmd:main',
            'mapping = rdfp.dataset.mapping_cmd:main',
        ],
        # robot twin 의 세션/에피소드 백엔드를 등록한다. robot_twin 은 세션 제어가
        # 필요할 때 이 팩토리를 불러오므로(ep.load()) 코드에서 rdfp 를 직접 import
        # 하지 않아도 된다 — 계층 역행 의존을 없애는 seam 이다.
        'robot_twin.backends': [
            'session_control = rdfp.session.twin_backend:create_session_control_client',
        ],
    },
)
