"""자동 완성 후보와 doctor 의 순수 부분."""
from __future__ import annotations

import shutil
import subprocess

import pytest

from rdfpctl.completion import bash_script, candidates
from rdfpctl.doctor import (FAIL, OK, WARN, check_dataset_config, check_env, check_installed_only, check_shadowing,
                            dsn_env_name, mask)


def test_candidates():
    top = candidates([])
    assert 'collect' in top and 'doctor' in top and '--dry-run' in top
    assert candidates(['--dry-run']) == top
    assert candidates(['stack']) == ['up', 'down', 'nodes', 'topics', '--help']
    assert candidates(['stack', 'up']) == ['panda_isaac', 'panda_functionbay']
    assert candidates(['stack', 'up', 'panda_isaac']) == []
    assert candidates(['twin', 'up']) == ['panda01', 'rdfp01']
    assert candidates(['import']) == ['check', '--help']
    assert candidates(['import', '--start-ns']) == []
    assert candidates(['db', 'mapping']) == ['list', 'register', 'unregister', 'drop']
    assert candidates(['help']) and candidates(['completion']) == ['bash']
    assert candidates(['nope']) == []


@pytest.mark.skipif(shutil.which('bash') is None, reason='bash missing')
def test_bash_script_is_valid_bash(tmp_path):
    script = tmp_path / 'c.bash'
    script.write_text(bash_script())
    assert subprocess.run(['bash', '-n', str(script)]).returncode == 0
    assert 'rdfpctl __complete' in bash_script()


def test_mask_hides_credentials():
    assert mask('connection to postgresql://rdfp:pw123@127.0.0.1:5432/rdfp failed') == \
        'connection to postgresql://rdfp:***@127.0.0.1:5432/rdfp failed'
    assert 'secret' not in mask('host=x password=secret user=y')


def test_dsn_env_name(tmp_path):
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config' / 'dataset_config.yaml').write_text('db:\n  dsn_env: MY_DSN  # c\n')
    assert dsn_env_name(tmp_path) == 'MY_DSN'
    assert dsn_env_name(tmp_path / 'none') == 'RDFP_DB_DSN'


def test_shadowing_and_installed_only(tmp_path):
    (tmp_path / 'src' / 'pkg' / 'build').mkdir(parents=True)
    assert check_shadowing(tmp_path).status == FAIL
    src = tmp_path / 'src' / 'robot_control' / 'config' / 'backends'
    inst = tmp_path / 'install' / 'robot_control' / 'share' / 'robot_control' / 'config' / 'backends'
    src.mkdir(parents=True)
    inst.mkdir(parents=True)
    (src / 'panda_isaac.yaml').write_text('')
    (inst / 'panda_isaac.yaml').write_text('')
    assert check_installed_only(tmp_path).status == OK
    (inst / 'isaac.yaml').write_text('')
    check = check_installed_only(tmp_path)
    assert check.status == WARN and 'isaac.yaml' in check.detail


def test_missing_required_modules_fail():
    """psycopg · jsonschema 는 없으면 적재 · 트윈이 안 돌므로 FAIL, 나머지는 WARN 이다."""
    info = {'modules': {'av': False, 'PySide6': False, 'psycopg': False, 'jsonschema': False}}
    status = {c.name: c.status for c in check_env(info, 'RDFP_DB_DSN')}
    assert status['jsonschema'] == FAIL and status['psycopg'] == FAIL
    assert status['av'] == WARN and status['PySide6'] == WARN


def test_dataset_config_check():
    """`--config` 없이 쓰일 설정 — 근거를 보이고, 없거나 못 읽으면 FAIL 이다(낡은 회차 파일이 그렇다)."""
    ok = check_dataset_config({'path': '/ws/config/dataset_config.yaml', 'source': 'default',
                               'exists': True, 'error': None})
    assert ok.status == OK and '(default)' in ok.detail
    gone = check_dataset_config({'path': '/d/dataset.yaml', 'source': 'RDFP_DATASET_CONFIG',
                                 'exists': False, 'error': None})
    assert gone.status == FAIL and 'RDFP_DATASET_CONFIG' in gone.fix
    stale = check_dataset_config({'path': '/d/dataset.yaml', 'source': 'RDFP_DATASET_CONFIG',
                                  'exists': True, 'error': 'topics_file not found: /x.list'})
    assert stale.status == FAIL and 'topics_file' in stale.detail
    broken = check_dataset_config({'path': None, 'source': None, 'exists': False,
                                   'error': 'cannot import rdfp: postgresql://u:pw@h/db'})
    assert broken.status == FAIL and 'pw' not in broken.detail
