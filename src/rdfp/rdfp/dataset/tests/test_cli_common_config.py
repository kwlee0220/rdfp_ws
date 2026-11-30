"""`--config` 를 생략했을 때 설정을 고르는 규칙과, 회차 설정과의 차이 판정."""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

import pytest

from rdfp.dataset import cli_common

TOPICS = '/joint_states\n/ee_pose\n'


def _write(path: Path, *, rosbag: str, recordings: str, topics: Path, dsn_env: str = 'RDFP_DB_DSN') -> Path:
    path.write_text(f'rosbag_dir: {rosbag}\noutput_mp4_dir: /v\nrecordings_dir: {recordings}\n'
                    f'topics_file: {topics}\ndb:\n  dsn_env: {dsn_env}\n  schema: public\n', encoding='utf-8')
    return path


@pytest.fixture
def ws(tmp_path, monkeypatch):
    """기본 설정 하나와 녹화 목록 — `DEFAULT_CONFIG_FILE_PATH` 를 그것으로 바꿔 끼운다."""
    topics = tmp_path / 'topics.list'
    topics.write_text(TOPICS, encoding='utf-8')
    default = _write(tmp_path / 'dataset_config.yaml', rosbag='/r', recordings='/rec', topics=topics)
    monkeypatch.setattr(cli_common, 'DEFAULT_CONFIG_FILE_PATH', default)
    return tmp_path, default, topics


def _args(config=None):
    return argparse.Namespace(config=config)


def test_explicit_config_wins_and_is_logged(ws, monkeypatch, caplog) -> None:
    tmp, _default, _topics = ws
    monkeypatch.setenv(cli_common.DATASET_CONFIG_ENV, str(tmp / 'other.yaml'))
    with caplog.at_level(logging.INFO):
        assert cli_common.resolve_config_path(_args('x.yaml')) == 'x.yaml'
    assert 'using config: x.yaml (--config)' in caplog.text


def test_env_var_beats_the_workspace_default(ws, monkeypatch, caplog) -> None:
    tmp, _default, topics = ws
    run = _write(tmp / 'run.yaml', rosbag='/r', recordings='/rec', topics=topics)
    monkeypatch.setenv(cli_common.DATASET_CONFIG_ENV, str(run))
    with caplog.at_level(logging.INFO):
        assert cli_common.resolve_config_path(_args()) == str(run)
    assert f'({cli_common.DATASET_CONFIG_ENV})' in caplog.text


def test_missing_env_target_does_not_fall_back_to_default(ws, monkeypatch, caplog) -> None:
    """사람이 고른 설정이 없다고 기본 설정으로 조용히 적재하면 안 된다."""
    tmp, _default, _topics = ws
    monkeypatch.setenv(cli_common.DATASET_CONFIG_ENV, str(tmp / 'gone.yaml'))
    assert cli_common.resolve_config_path(_args()) is None
    assert 'points to a missing file' in caplog.text


def test_default_is_used_and_named(ws, caplog) -> None:
    _tmp, default, _topics = ws
    with caplog.at_level(logging.INFO):
        assert cli_common.resolve_config_path(_args()) == str(default)
    assert '(default)' in caplog.text


def test_no_default_explains_both_ways_out(tmp_path, monkeypatch, caplog) -> None:
    monkeypatch.setattr(cli_common, 'DEFAULT_CONFIG_FILE_PATH', tmp_path / 'nope.yaml')
    assert cli_common.resolve_config_path(_args()) is None
    assert '--config' in caplog.text and cli_common.DATASET_CONFIG_ENV in caplog.text


def test_same_paths_mean_no_difference(ws) -> None:
    tmp, _default, topics = ws
    run = _write(tmp / 'run.yaml', rosbag='/r', recordings='/rec', topics=topics)
    assert cli_common.default_config_differences(str(run)) == []


def test_the_default_file_itself_has_no_difference(ws) -> None:
    _tmp, default, _topics = ws
    assert cli_common.default_config_differences(str(default)) == []


def test_moved_recordings_are_reported(ws) -> None:
    tmp, _default, topics = ws
    run = _write(tmp / 'run.yaml', rosbag='/r', recordings='/elsewhere', topics=topics)
    (diff,) = cli_common.default_config_differences(str(run))
    assert diff.startswith('recordings_dir: /elsewhere (this run) vs /rec')


def test_topics_and_db_differences_are_reported(ws) -> None:
    tmp, _default, _topics = ws
    other = tmp / 'other.list'
    other.write_text('/joint_states\n/gripper_states\n', encoding='utf-8')
    run = _write(tmp / 'run.yaml', rosbag='/r', recordings='/rec', topics=other, dsn_env='OTHER_DSN')
    diffs = cli_common.default_config_differences(str(run))
    assert any(d.startswith('topics differ') and '/gripper_states' in d and '/ee_pose' in d for d in diffs)
    assert any(d.startswith('db.dsn_env: OTHER_DSN') for d in diffs)


def test_symlinked_paths_count_as_the_same(ws) -> None:
    tmp, _default, topics = ws
    real = tmp / 'real'
    real.mkdir()
    (tmp / 'link').symlink_to(real)
    a = _write(tmp / 'a.yaml', rosbag=str(real), recordings='/rec', topics=topics)
    _write(tmp / 'dataset_config.yaml', rosbag=str(tmp / 'link'), recordings='/rec', topics=topics)
    assert cli_common.default_config_differences(str(a)) == []


def test_unreadable_default_is_a_difference(ws) -> None:
    """기본 설정을 못 읽으면 '같다'고 할 수 없다 — 낡은 회차 파일을 기본으로 골랐을 때가 그렇다."""
    tmp, default, topics = ws
    run = _write(tmp / 'run.yaml', rosbag='/r', recordings='/rec', topics=topics)
    _write(default, rosbag='/r', recordings='/rec', topics=tmp / 'gone.list')
    (diff,) = cli_common.default_config_differences(str(run))
    assert 'cannot be read' in diff
