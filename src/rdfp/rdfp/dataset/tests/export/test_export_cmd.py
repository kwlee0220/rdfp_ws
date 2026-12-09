"""`export` CLI — 작업 판정(`--result`)으로 에피소드를 고른다.

DB 는 가짜 커넥션으로 바꿔 끼운다 — SQL 의 조건과 순서 유지만 본다.
"""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from rdfp.dataset import export_cmd

SUCCESS = {1: True, 2: False, 3: None, 4: True}


class _Cursor:
    def __init__(self, log):
        self._log = log
        self._rows = []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def execute(self, sql, params=()):
        self._log.append(sql)
        ids = params[0]
        if 'IS TRUE' in sql:
            self._rows = [(i,) for i in ids if SUCCESS.get(i) is True]
        elif 'IS FALSE' in sql:
            self._rows = [(i,) for i in ids if SUCCESS.get(i) is False]
        else:
            self._rows = [(i,) for i in ids if SUCCESS.get(i) is None]

    def fetchall(self):
        return self._rows


class _Conn:
    def __init__(self):
        self.sql = []

    def cursor(self):
        return _Cursor(self.sql)

    def rollback(self):
        pass


@pytest.mark.parametrize('result, expected', [('success', [4, 1]), ('failure', [2]), ('none', [3])])
def test_filter_by_result_keeps_order(result, expected) -> None:
    assert export_cmd.filter_by_result(_Conn(), [4, 3, 2, 1], result) == expected


def test_no_result_means_no_filter_and_no_query() -> None:
    conn = _Conn()
    assert export_cmd.filter_by_result(conn, [3, 1], None) == [3, 1]
    assert conn.sql == []


def test_parser_accepts_only_known_results() -> None:
    assert export_cmd.build_parser().parse_args(['--out', 'x', '--result', 'success']).result == 'success'
    with pytest.raises(SystemExit):
        export_cmd.build_parser().parse_args(['--out', 'x', '--result', 'ok'])


@pytest.fixture
def run(monkeypatch):
    """`cmd_export` 를 DB 없이 돌리고 `export_dataset` 에 넘어간 id 를 돌려준다."""
    seen = {}
    conn = _Conn()

    class _Ctx:
        def __enter__(self):
            return conn

        def __exit__(self, *exc):
            return False

    cfg = SimpleNamespace(db=None, recordings_dir='/r', mp4_roots=lambda: ['/r'])
    monkeypatch.setattr(export_cmd, 'load_dataset_or_fail', lambda _p: cfg)
    monkeypatch.setattr(export_cmd, 'open_connection', lambda _db: _Ctx())
    monkeypatch.setattr(export_cmd, '_all_episodes', lambda _c: [1, 2, 3, 4])

    def fake_export(_conn, ids, **kw):
        seen['ids'] = list(ids)
        seen['media_filter'] = kw.get('media_filter')
        meta = SimpleNamespace(episodes=ids, samples=0, notes=[],
                               spec=SimpleNamespace(camera_hz=10.0, chunk_len=20, label='joint_plan'))
        return meta, []
    monkeypatch.setattr(export_cmd, 'export_dataset', fake_export)

    def _run(*argv):
        args = export_cmd.build_parser().parse_args(['--out', '/tmp/x', *argv])
        return export_cmd.cmd_export(args, 'x.yaml'), seen.get('ids')
    _run.seen = seen
    return _run


def test_result_applies_to_the_default_selection(run, capsys) -> None:
    rc, ids = run('--result', 'success')
    assert (rc, ids) == (0, [1, 4])
    assert '--result success: 2 of 4 episode(s) kept' in capsys.readouterr().out


def test_result_applies_to_explicit_episodes(run) -> None:
    assert run('--episodes', '1-3', '--result', 'failure') == (0, [2])


def test_no_match_is_an_error(run) -> None:
    rc, ids = run('--episodes', '1', '--result', 'failure')
    assert rc == 1 and ids is None


def test_without_result_everything_goes(run) -> None:
    assert run() == (0, [1, 2, 3, 4])


# --- Sim2Real 바닥 보정 (--floor-*) -------------------------------------------------


def test_without_floor_ref_no_filter_is_passed(run) -> None:
    assert run()[0] == 0
    assert run.seen['media_filter'] is None


@pytest.mark.parametrize('extra', [['--floor-seed', '3'], ['--floor-config', 'f.json'],
                                   ['--floor-grain-mode', 'fixed'], ['--floor-codec', 'h264'],
                                   ['--floor-jobs', '2']])
def test_floor_options_without_a_reference_are_refused(run, extra, caplog, monkeypatch) -> None:
    monkeypatch.setattr(export_cmd.LOG, 'propagate', True)   # launch_testing 로거 함정 (CLAUDE.md)
    rc, ids = run(*extra)
    assert (rc, ids) == (2, None)          # DB 를 열기 전에 멈춘다
    assert 'needs --floor-ref' in caplog.text


def test_floor_ref_builds_the_filter_and_passes_it(run, monkeypatch) -> None:
    built = []

    class _Media:
        seed = 42

        def __init__(self, options):
            built.append(options)

    monkeypatch.setattr(export_cmd, 'FloorMedia', _Media)
    rc, _ids = run('--floor-ref', 'real.png', '--floor-seed', '5', '--floor-codec', 'h264')
    assert rc == 0
    assert built[0] == export_cmd.FloorOptions(reference='real.png', seed=5, codec='h264')
    assert isinstance(run.seen['media_filter'], _Media)


def test_a_bad_floor_setup_stops_before_the_db(run, monkeypatch, caplog) -> None:
    monkeypatch.setattr(export_cmd.LOG, 'propagate', True)

    def _fail(_options):
        raise export_cmd.ExportError('RDFP_SIM2REAL_TRANSFER is not set')
    monkeypatch.setattr(export_cmd, 'FloorMedia', _fail)
    assert run('--floor-ref', 'real.png') == (2, None)
    assert 'RDFP_SIM2REAL_TRANSFER' in caplog.text


# --- LeRobot v3: lerobot 이 없으면 RDFP_LEROBOT_PYTHON 으로 다시 실행한다 ------------

@pytest.fixture
def no_lerobot(monkeypatch):
    real = export_cmd.importlib.util.find_spec
    monkeypatch.setattr(export_cmd.importlib.util, 'find_spec',
                        lambda name, *a: None if name == 'lerobot' else real(name, *a))
    monkeypatch.delenv(export_cmd.LEROBOT_PYTHON_ENV, raising=False)
    monkeypatch.delenv('RDFP_LEROBOT_REEXEC', raising=False)
    calls = []
    monkeypatch.setattr(export_cmd.os, 'execvpe', lambda f, argv, env: calls.append((f, argv, env)))
    return calls


def test_reexec_uses_the_variable_as_a_command_prefix(no_lerobot, monkeypatch) -> None:
    monkeypatch.setenv(export_cmd.LEROBOT_PYTHON_ENV, 'uv run --python /venv/bin/python python')
    export_cmd.reexec_for_lerobot(['--out', 'x', '--format', 'lerobot_v3'])
    (file, argv, env), = no_lerobot
    assert file == 'uv'
    assert argv == ['uv', 'run', '--python', '/venv/bin/python', 'python',
                    '-m', 'rdfp.dataset.export_cmd', '--out', 'x', '--format', 'lerobot_v3']
    assert env['RDFP_LEROBOT_REEXEC'] == '1'
    assert env['PYTHONPATH'] == export_cmd._rdfp_root()      # ROS 의 PYTHONPATH 를 물려주지 않는다


def test_without_the_variable_it_stops_with_a_reason(no_lerobot, caplog, monkeypatch) -> None:
    # ROS 의 pytest 플러그인(launch_testing)이 로거 클래스를 LaunchLogger 로 바꿔 propagate 가
    # False 가 된다 — 그대로면 root 의 caplog 까지 안 올라간다.
    monkeypatch.setattr(export_cmd.LOG, 'propagate', True)
    assert export_cmd.reexec_for_lerobot(['--out', 'x']) == 2
    assert no_lerobot == []
    assert export_cmd.LEROBOT_PYTHON_ENV in caplog.text


def test_it_does_not_reexec_twice(no_lerobot, monkeypatch) -> None:
    monkeypatch.setenv(export_cmd.LEROBOT_PYTHON_ENV, 'python3')
    monkeypatch.setenv('RDFP_LEROBOT_REEXEC', '1')
    assert export_cmd.reexec_for_lerobot(['--out', 'x']) == 2
    assert no_lerobot == []


def test_npz_never_reexecs(no_lerobot, run) -> None:
    assert run()[0] == 0
    assert no_lerobot == []


def test_main_goes_through_reexec_for_lerobot(no_lerobot, monkeypatch) -> None:
    monkeypatch.setenv(export_cmd.LEROBOT_PYTHON_ENV, 'py')
    assert export_cmd.main(['--config', 'c.yaml', '--out', 'x', '--format', 'lerobot_v3']) == 2
    assert no_lerobot[0][1][-6:] == ['--config', 'c.yaml', '--out', 'x', '--format', 'lerobot_v3']
