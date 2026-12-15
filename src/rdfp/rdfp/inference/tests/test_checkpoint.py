"""checkpoint — rdfp_spec.json 읽기와 P3 대조 (ROS · torch 없음)."""
from __future__ import annotations

import json

import pytest

from rdfp.inference.checkpoint import MetadataError, build_deploy_spec, check_deploy, load_checkpoint_info

SPEC = {'label': 'joint_plan', 'delta_sec': 0.1, 'step_sec': 0.1, 'chunk_len': 20,
        'arm_joints': [f'panda_joint{i}' for i in range(1, 8)], 'gripper_symbols': ['open', 'close', 'grasp'],
        'camera_topic': '/isaac/camera/image_raw', 'camera_hz': 10.0, 'backend': None,
        'kinematic_model_hash': None}


def _checkpoint(tmp_path, files=('config.json', 'policy_preprocessor.json', 'policy_postprocessor.json')):
    for name in files:
        (tmp_path / name).write_text('{}')
    (tmp_path / 'rdfp_spec.json').write_text(json.dumps(
        {'export_spec': SPEC, 'step': 40, 'camera_name': 'top', 'chunk_len_used': 20}))
    return tmp_path


def test_load_checkpoint_info(tmp_path):
    info = load_checkpoint_info(str(_checkpoint(tmp_path)))
    assert info.camera_name == 'top'
    assert info.chunk_len_used == 20
    assert info.spec.arm_joints[0] == 'panda_joint1'


def test_checkpoint_without_postprocessor_is_rejected(tmp_path):
    with pytest.raises(FileNotFoundError, match='postprocessor'):
        load_checkpoint_info(str(_checkpoint(tmp_path, files=('config.json', 'policy_preprocessor.json'))))


def _deploy(info, **kw):
    args = dict(delta_sec=0.1, step_sec=0.1, camera_topic='/isaac/camera/image_raw', camera_hz=9.9,
                backend='panda_isaac')
    args.update(kw)
    return build_deploy_spec(info.spec, **args)


def test_deploy_check_passes_and_warns_about_unknown_backend(tmp_path):
    info = load_checkpoint_info(str(_checkpoint(tmp_path)))
    warnings = check_deploy(info.spec, _deploy(info))
    assert any('backend not compared' in w for w in warnings)


def test_deploy_check_rejects_camera_rate_and_delta(tmp_path):
    info = load_checkpoint_info(str(_checkpoint(tmp_path)))
    with pytest.raises(MetadataError, match='camera_hz'):
        check_deploy(info.spec, _deploy(info, camera_hz=5.0))
    with pytest.raises(MetadataError, match='delta_sec'):
        check_deploy(info.spec, _deploy(info, delta_sec=0.2))


def test_deploy_check_warns_on_other_camera_topic(tmp_path):
    info = load_checkpoint_info(str(_checkpoint(tmp_path)))
    warnings = check_deploy(info.spec, _deploy(info, camera_topic='/camera/image_raw'))
    assert any('camera_topic differs' in w for w in warnings)


# ── 추가 카메라 (손목, 2026-12-15) ─────────────────────────────────────────────

WRIST = '/isaac/wrist_camera/image_raw'


def _wrist_checkpoint(tmp_path, extra_cameras):
    _checkpoint(tmp_path)
    spec = dict(SPEC, extra_camera_topics=[WRIST])
    raw = {'export_spec': spec, 'step': 40, 'camera_name': 'top', 'chunk_len_used': 20}
    if extra_cameras is not None:
        raw['extra_cameras'] = extra_cameras
    (tmp_path / 'rdfp_spec.json').write_text(json.dumps(raw))
    return tmp_path


def test_extra_cameras_are_read(tmp_path):
    info = load_checkpoint_info(str(_wrist_checkpoint(tmp_path, [{'name': 'wrist', 'topic': WRIST}])))
    assert info.extra_cameras == (('wrist', WRIST),)
    assert info.spec.extra_camera_topics == (WRIST,)


def test_spec_follows_the_cameras_the_policy_used(tmp_path):
    """export 에 손목이 있어도 `--no-extra-cameras` 로 학습했으면 단일 카메라 정책이다."""
    info = load_checkpoint_info(str(_wrist_checkpoint(tmp_path, [])))
    assert info.extra_cameras == ()
    assert info.spec.extra_camera_topics == ()
    # 옛 체크포인트(키 없음)도 같다
    info = load_checkpoint_info(str(_wrist_checkpoint(tmp_path, None)))
    assert info.spec.extra_camera_topics == ()


def test_extra_camera_not_in_export_is_rejected(tmp_path):
    with pytest.raises(MetadataError, match='not in the export spec'):
        load_checkpoint_info(str(_wrist_checkpoint(tmp_path, [{'name': 'side', 'topic': '/side/image_raw'}])))


def test_deploy_check_compares_extra_camera_count_and_warns_on_topic(tmp_path):
    info = load_checkpoint_info(str(_wrist_checkpoint(tmp_path, [{'name': 'wrist', 'topic': WRIST}])))
    assert not any('extra camera' in w for w in check_deploy(info.spec, _deploy(info)))
    with pytest.raises(MetadataError, match='extra_camera_topics'):
        check_deploy(info.spec, _deploy(info, extra_camera_topics=()))
    warnings = check_deploy(info.spec, _deploy(info, extra_camera_topics=('/other/image_raw',)))
    assert any('extra camera 0 topic differs' in w for w in warnings)
