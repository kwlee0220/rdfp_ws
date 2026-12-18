"""디스패처 — 인자 해석 · exec 형태 · `--dry-run` 이 비밀 값을 안 내는지 (rdfpctl 가이드 10.3절)."""
from __future__ import annotations

import ast
import os
import subprocess
import sys
from pathlib import Path

import pytest

from rdfpctl import cli
from rdfpctl.cli import WS_EXEC_SCRIPT, UsageError, exec_argv, resolve, select
from rdfpctl.commands import ENV_NONE, ENV_WS, find_target

PKG_DIR = Path(cli.__file__).resolve().parent


@pytest.fixture
def ws(tmp_path):
    (tmp_path / 'src').mkdir()
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'scripts' / 'rosbag.sh').write_text('#!/bin/bash\n')
    (tmp_path / '.rdfprc').write_text('export RDFPCTL_TEST_RC=1\n')
    return tmp_path


def _resolve(ws, *words):
    target = find_target(words[0])
    action, rest = select(target, list(words[1:]))
    return resolve(target, action, rest, ws)


def test_default_action_and_reserved_names(ws):
    inv = _resolve(ws, 'import', '--start-ns', '5')
    assert inv.action.name is None
    assert inv.argv == [f'{ws}/scripts/rosbag.sh', 'import', '--start-ns', '5']
    inv = _resolve(ws, 'import', 'check', '--episode', '3')
    assert inv.argv == ['python3', f'{ws}/scripts/check_import.py', '--episode', '3']


def test_bag_import_forwards_to_rosbag_export(ws):
    inv = _resolve(ws, 'bag', 'import', '--episodes', '1-3', '--dry-run')
    # 동작 뒤의 --dry-run 은 하위 명령의 것이다 (rdfpctl 가이드 6.5절).
    assert inv.argv == [f'{ws}/scripts/rosbag.sh', 'export', '--episodes', '1-3', '--dry-run']


def test_backend_positional_selects_script(ws):
    assert _resolve(ws, 'collect', 'start', 'panda_functionbay').argv == [f'{ws}/scripts/run_collect_functionbay.sh']
    assert _resolve(ws, 'stack', 'up', 'panda_isaac').argv == [f'{ws}/scripts/run_panda_isaac.sh']
    inv = _resolve(ws, 'teleop', 'keyboard', 'panda_isaac')
    assert inv.environ == {'TELEOP_BACKEND': 'panda_isaac', 'ROS2_DOMAIN_PROFILE': ''}
    assert _resolve(ws, 'collect', 'layer', 'panda_isaac', 'enable_image_viewer:=false').argv[-2:] == [
        'backend:=panda_isaac', 'enable_image_viewer:=false']


def test_functionbay_runs_on_its_own_domain_profile(ws):
    # 펑션베이는 전용 도메인(41)이다 — 같은 LAN 의 31 번 스택과 섞이지 않게 (2026-12-17).
    # Isaac 쪽은 빈 값을 명시해, 사용자 셸에 남은 functionbay 프로파일을 물려받지 않게 한다.
    for args in (('stack', 'up'), ('collect', 'start'), ('collect', 'layer')):
        assert _resolve(ws, *args, 'panda_functionbay').environ['ROS2_DOMAIN_PROFILE'] == 'functionbay'
        assert _resolve(ws, *args, 'panda_isaac').environ['ROS2_DOMAIN_PROFILE'] == ''
    assert _resolve(ws, 'twin', 'up', 'rdfp01').environ['ROS2_DOMAIN_PROFILE'] == 'functionbay'
    assert _resolve(ws, 'twin', 'up', 'panda01').environ['ROS2_DOMAIN_PROFILE'] == ''
    assert _resolve(ws, 'teleop', 'keyboard', 'panda_functionbay').environ['ROS2_DOMAIN_PROFILE'] == 'functionbay'


def test_rejects_unknown_or_missing_positional(ws):
    with pytest.raises(UsageError, match='choices: panda_isaac, panda_functionbay'):
        _resolve(ws, 'stack', 'up', 'panda_mock')
    with pytest.raises(UsageError, match='missing <backend>'):
        _resolve(ws, 'collect', 'start')
    with pytest.raises(UsageError, match='missing <id>'):
        _resolve(ws, 'twin', 'up', '--port', '1')


def test_free_positional_and_double_dash(ws):
    assert _resolve(ws, 'replay', '42', '--rate', '2').argv[-3:] == ['42', '--rate', '2']
    assert _resolve(ws, 'export', '--', '--help').argv == ['ros2', 'run', 'rdfp', 'export', '--help']
    # 첫 자리가 아닌 -- 는 하위 명령의 것이라 남긴다.
    assert _resolve(ws, 'export', '--out', 'x', '--', 'y').argv[-3:] == ['x', '--', 'y']


def test_unknown_action(ws):
    with pytest.raises(UsageError, match="unknown action 'start'"):
        _resolve(ws, 'stack', 'start')


def test_exec_argv_shape(ws):
    inv = _resolve(ws, 'bag', 'record')
    argv = exec_argv(inv, ws)
    assert argv[:2] == ['bash', '-c']
    assert argv[2].endswith('exec "${args[@]}"')
    assert argv[3:5] == ['rdfpctl', str(ws / '.rdfprc')]
    assert argv[5:] == inv.argv
    down = _resolve(ws, 'stack', 'down', '--ros')
    assert down.env == ENV_NONE and exec_argv(down, ws) == down.argv
    assert inv.env == ENV_WS


def test_ws_exec_replaces_the_process_and_keeps_args(tmp_path):
    """exec 사슬 끝의 프로세스가 같은 PID 여야 그 PID 로 보낸 SIGINT 가 녹화에 닿는다 (rdfpctl 가이드 8.2절). rc 에는 인자가 안 넘어가야 한다."""
    rc = tmp_path / 'rc'
    rc.write_text(f'echo "$#" > {tmp_path}/rc_argc\nexport RDFPCTL_TEST_RC=sourced\n')
    proc = subprocess.Popen(['bash', '-c', WS_EXEC_SCRIPT, 'rdfpctl', str(rc),
                             sys.executable, '-c',
                             'import os, sys; print(os.getpid(), os.environ["RDFPCTL_TEST_RC"], sys.argv[1:])',
                             'a b', '--x'], stdout=subprocess.PIPE, text=True)
    out, _ = proc.communicate(timeout=30)
    pid, value, args = out.strip().split(' ', 2)
    assert int(pid) == proc.pid
    assert value == 'sourced'
    assert args == "['a b', '--x']"
    assert (tmp_path / 'rc_argc').read_text().strip() == '0'


def test_ws_exec_stops_when_rc_fails(tmp_path):
    rc = tmp_path / 'rc'
    rc.write_text('return 7\n')
    proc = subprocess.run(['bash', '-c', WS_EXEC_SCRIPT, 'rdfpctl', str(rc), 'echo', 'ran'],
                          capture_output=True, text=True, timeout=30)
    assert proc.returncode == 7 and 'ran' not in proc.stdout


def test_dry_run_prints_no_secrets(ws, monkeypatch, capsys):
    monkeypatch.setenv('RDFPCTL_WS', str(ws))
    monkeypatch.setenv('RDFP_DB_DSN', 'postgresql://u:topsecret@h/db')
    for words in (['import'], ['db', 'stats'], ['teleop', 'keyboard', 'panda_isaac'], ['stack', 'down']):
        assert cli.main(['--dry-run'] + words) == 0
    out = capsys.readouterr().out
    assert 'topsecret' not in out and 'RDFP_DB_DSN' not in out
    assert f'cwd     : {os.getcwd()}' in out


def test_help_and_errors(ws, monkeypatch, capsys):
    monkeypatch.setenv('RDFPCTL_WS', str(ws))
    assert cli.main(['help']) == 0
    assert cli.main(['stack', '--help']) == 0
    assert 'run_<backend>.sh' in capsys.readouterr().out
    assert cli.main(['stack', 'up', '--help']) == 0
    assert cli.main(['nope']) == 2
    assert cli.main(['stack']) == 2
    assert cli.main([]) == 2
    assert "unknown target 'nope'" in capsys.readouterr().err


def test_missing_rc_refuses_ws_commands(ws, monkeypatch, capsys):
    (ws / '.rdfprc').unlink()
    monkeypatch.setenv('RDFPCTL_WS', str(ws))
    assert cli.main(['db', 'stats']) == 1
    assert '.rdfprc not found' in capsys.readouterr().err


def test_shim_runs_without_ros(tmp_path):
    """빌드 · ROS 없이 셸 진입점이 뜬다 (rdfpctl 가이드 9.4절)."""
    shim = PKG_DIR.parents[2] / 'scripts' / 'rdfpctl'
    if not shim.is_file():
        pytest.skip('scripts/rdfpctl not found (installed copy only)')
    env = {'PATH': '/usr/bin:/bin', 'HOME': os.environ.get('HOME', '/tmp')}
    proc = subprocess.run([str(shim), '--dry-run', 'db', 'init'], capture_output=True, text=True,
                          env=env, cwd=tmp_path, timeout=30)
    assert proc.returncode == 0, proc.stderr
    assert 'ros2 run rdfp init-db' in proc.stdout
    assert f'cwd     : {tmp_path}' in proc.stdout


def test_stdlib_only():
    """ROS · 서드파티를 import 하면 rdfp_env 를 켜기 전 셸에서 안 뜬다 (rdfpctl 가이드 9.4절)."""
    allowed = set(sys.stdlib_module_names) | {'rdfpctl'}
    bad = []
    for path in PKG_DIR.glob('*.py'):
        for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
            if isinstance(node, ast.Import):
                roots = [alias.name.split('.')[0] for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0:
                roots = [node.module.split('.')[0]]
            else:
                continue
            bad += [f'{path.name}: {r}' for r in roots if r not in allowed]
    assert not bad, bad
