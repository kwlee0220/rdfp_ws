"""`export` CLI — 작업 판정(`--result`)으로 에피소드를 고른다.

DB 는 가짜 커넥션으로 바꿔 끼운다 — SQL 의 조건과 순서 유지만 본다.
"""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from rdfp.dataset import export_cmd

SUCCESS = {1: True, 2: False, 3: None, 4: True}
#: 시연 출처. 3 은 키가 없다(규약 이전 에피소드).
SOURCE = {1: 'twin', 2: 'teleop_keyboard', 4: 'twin'}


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
        if 'demonstration_source' in sql:
            self._rows = [(i, SOURCE[i]) for i in ids if i in SOURCE]
        elif 'IS TRUE' in sql:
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
        seen['selection'] = kw.get('selection')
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


# --- 시연 출처 (--demonstration-source) ----------------------------------------------


def test_parse_sources_rejects_unknown_names() -> None:
    assert export_cmd.parse_sources('twin, unknown') == ['twin', 'unknown']
    assert export_cmd.parse_sources('') is None
    with pytest.raises(SystemExit):
        export_cmd.build_parser().parse_args(['--out', 'x', '--demonstration-source', 'teleop'])


def test_missing_source_key_reads_as_unknown_not_twin() -> None:
    assert export_cmd.episode_sources(_Conn(), [1, 2, 3]) == {1: 'twin', 2: 'teleop_keyboard', 3: 'unknown'}


def test_source_filter_excludes_unknown_unless_named(run, capsys) -> None:
    rc, ids = run('--demonstration-source', 'twin')
    assert (rc, ids) == (0, [1, 4])
    out = capsys.readouterr().out
    assert '2 of 4 episode(s) kept (teleop_keyboard 1, twin 2, unknown 1)' in out
    assert run('--demonstration-source', 'twin,unknown') == (0, [1, 3, 4])


def test_source_filter_is_recorded_in_the_manifest_selection(run) -> None:
    run('--demonstration-source', 'teleop_keyboard', '--result', 'failure')
    assert run.seen['selection'] == {
        'result': 'failure',
        'demonstration_source': {'allowed': ['teleop_keyboard'], 'counts_before': {'teleop_keyboard': 1}}}


def test_without_source_filter_counts_are_still_recorded(run) -> None:
    assert run() == (0, [1, 2, 3, 4])
    assert run.seen['selection']['demonstration_source'] == {
        'allowed': None, 'counts_before': {'twin': 2, 'teleop_keyboard': 1, 'unknown': 1}}


@pytest.fixture
def with_policy(monkeypatch):
    """후보 1 · 4(twin), 2(teleop), 3(키 없음)에 평가 롤아웃 5 · 6(policy)을 더한다."""
    sources = {1: 'twin', 2: 'teleop_keyboard', 3: 'unknown', 4: 'twin', 5: 'policy', 6: 'policy'}
    monkeypatch.setattr(export_cmd, '_all_episodes', lambda _c: list(sources))
    monkeypatch.setattr(export_cmd, 'episode_sources', lambda _c, ids: {i: sources[i] for i in ids})


def test_policy_rollouts_are_left_out_unless_named(run, with_policy, capsys) -> None:
    """평가 롤아웃은 학습 데이터가 아니다 — 출처를 안 골라도 빠지고, 뺀 건수가 보이고 남는다."""
    assert run() == (0, [1, 2, 3, 4])
    assert 'left out 2 non-demonstration episode(s) (policy 2)' in capsys.readouterr().out
    assert run.seen['selection']['demonstration_source'] == {
        'allowed': None, 'counts_before': {'twin': 2, 'teleop_keyboard': 1, 'unknown': 1, 'policy': 2},
        'excluded_by_default': {'policy': 2}}


def test_policy_rollouts_are_exported_when_named(run, with_policy) -> None:
    assert run('--demonstration-source', 'policy') == (0, [5, 6])
    assert 'excluded_by_default' not in run.seen['selection']['demonstration_source']
    assert run('--demonstration-source', 'twin') == (0, [1, 4])


def test_only_policy_rollouts_is_an_error(run, monkeypatch) -> None:
    monkeypatch.setattr(export_cmd, 'episode_sources', lambda _c, ids: {i: 'policy' for i in ids})
    assert run() == (1, None)


def test_source_filter_with_no_match_is_an_error(run) -> None:
    rc, ids = run('--demonstration-source', 'leader_follower')
    assert rc == 1 and ids is None


# --- 출처 비율 (--source-ratio) ----------------------------------------------------

def test_parse_ratio_reads_weights_and_rejects_bad_ones() -> None:
    assert export_cmd.parse_ratio('twin=1, teleop_keyboard=2.5') == {'twin': 1.0, 'teleop_keyboard': 2.5}
    assert export_cmd.parse_ratio('') is None
    for bad in ('twin', 'teleop=1', 'twin=1,twin=2', 'twin=0', 'twin=-1', 'twin=nan', 'twin=x'):
        with pytest.raises(Exception):
            export_cmd.parse_ratio(bad)
    with pytest.raises(SystemExit):
        export_cmd.build_parser().parse_args(['--out', 'x', '--source-ratio', 'twin=0'])


@pytest.mark.parametrize('counts, ratio, expected', [
    ({'twin': 10, 'teleop_keyboard': 3}, {'twin': 1, 'teleop_keyboard': 1}, {'twin': 3, 'teleop_keyboard': 3}),
    ({'twin': 10, 'teleop_keyboard': 3}, {'twin': 2, 'teleop_keyboard': 1}, {'twin': 6, 'teleop_keyboard': 3}),
    ({'twin': 4, 'teleop_keyboard': 9}, {'twin': 2, 'teleop_keyboard': 1}, {'twin': 4, 'teleop_keyboard': 2}),
    ({'twin': 3, 'teleop_keyboard': 2}, {'twin': 1, 'teleop_keyboard': 1}, {'twin': 2, 'teleop_keyboard': 2}),
    ({'twin': 3, 'teleop_keyboard': 5}, {'twin': 1, 'teleop_keyboard': 1.5}, {'twin': 3, 'teleop_keyboard': 4}),
    ({'twin': 7}, {'twin': 1}, {'twin': 7}),
])
def test_ratio_targets_keep_the_ratio_and_as_much_as_possible(counts, ratio, expected) -> None:
    """가장 모자란 출처가 배율을 정한다 — 어떤 출처도 가진 것보다 많이 남지 않는다(복제 없음)."""
    targets = export_cmd.ratio_targets(counts, ratio)
    assert targets == expected
    assert all(targets[s] <= counts[s] for s in targets)


def test_ratio_targets_refuse_a_source_with_no_episode() -> None:
    with pytest.raises(ValueError, match='leader_follower'):
        export_cmd.ratio_targets({'twin': 3}, {'twin': 1, 'leader_follower': 1})


def test_balance_is_reproducible_per_seed_and_keeps_order() -> None:
    ids = list(range(1, 21))
    sources = {i: 'twin' if i <= 15 else 'teleop_keyboard' for i in ids}
    ratio = {'twin': 1, 'teleop_keyboard': 1}
    kept, targets = export_cmd.balance_by_ratio(ids, sources, ratio, seed=0)
    assert targets == {'twin': 5, 'teleop_keyboard': 5}
    assert kept == sorted(kept) and len(kept) == 10
    assert {16, 17, 18, 19, 20} <= set(kept)                      # 모자란 쪽은 전부 남는다
    assert export_cmd.balance_by_ratio(ids, sources, ratio, seed=0)[0] == kept
    others = {tuple(export_cmd.balance_by_ratio(ids, sources, ratio, seed=s)[0]) for s in range(1, 6)}
    assert len(others | {tuple(kept)}) > 1                       # 시드가 선택을 바꾼다


def test_one_sources_pick_does_not_depend_on_another_sources_pool() -> None:
    """출처마다 따로 섞는다 — teleop 이 하나 늘어도 twin 쪽 선택은 같은 시드에서 그대로다."""
    ratio = {'twin': 1, 'teleop_keyboard': 2}
    twin = list(range(1, 11))
    a = {**{i: 'twin' for i in twin}, 101: 'teleop_keyboard', 102: 'teleop_keyboard',
         103: 'teleop_keyboard', 104: 'teleop_keyboard'}
    b = {**a, 105: 'teleop_keyboard'}
    pick = lambda srcs: [i for i in export_cmd.balance_by_ratio(list(srcs), srcs, ratio, 3)[0] if i <= 10]  # noqa: E731
    assert pick(a) == pick(b)


def test_source_ratio_selects_and_balances(run, capsys) -> None:
    """후보 1 · 4(twin), 2(teleop), 3(키 없음) — 1:1 이면 twin 하나 · teleop 하나, 키 없는 것은 빠진다."""
    rc, ids = run('--source-ratio', 'twin=1,teleop_keyboard=1')
    assert rc == 0 and len(ids) == 2 and 2 in ids and 3 not in ids
    out = capsys.readouterr().out
    assert '--source-ratio twin=1,teleop_keyboard=1 (seed 0): 2 of 4 episode(s) kept' in out
    assert run.seen['selection']['demonstration_source'] == {
        'allowed': ['twin', 'teleop_keyboard'],
        'counts_before': {'twin': 2, 'teleop_keyboard': 1, 'unknown': 1},   # 거르기 전
        'ratio': {'twin': 1.0, 'teleop_keyboard': 1.0}, 'seed': 0,
        'counts_selected': {'twin': 1, 'teleop_keyboard': 1}}


def test_source_ratio_and_source_filter_are_exclusive() -> None:
    with pytest.raises(SystemExit):
        export_cmd.build_parser().parse_args(['--out', 'x', '--source-ratio', 'twin=1',
                                              '--demonstration-source', 'twin'])


def test_source_ratio_with_a_missing_source_is_an_error(run) -> None:
    rc, ids = run('--source-ratio', 'twin=1,leader_follower=1')
    assert rc == 1 and ids is None


def test_final_mix_is_checked_after_export_exclusions() -> None:
    """export 가 고른 뒤에 에피소드를 빼면 비율이 틀어진다 — 조용히 넘기지 않는다."""
    ratio = {'twin': 1, 'teleop_keyboard': 1}
    sources = {1: 'twin', 2: 'teleop_keyboard', 5: 'twin', 6: 'teleop_keyboard'}
    sel = {'counts_selected': {'twin': 2, 'teleop_keyboard': 2}}
    assert export_cmd._report_final_mix(ratio, sources, [1, 2, 5, 6], sel) is True
    assert export_cmd._report_final_mix(ratio, sources, [1, 2, 5], sel) is False
