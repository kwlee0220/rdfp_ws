"""`recordings-prune` 시험 — 판정(`plan_prune`)과 거부 조건, 실제 삭제.

DB · bag 은 함수 단위로 바꿔 끼운다 — 판정 근거(경로 · 키)만 시험한다.
"""
from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rdfp.dataset import recordings_prune_cmd as mod

SEC = 1_000_000_000


def _recording(root: Path, name: str, key_ns=None, *, metadata: bool = True) -> Path:
    """레코더 한 벌을 만든다. `metadata=False` 면 녹화 중인 꼴(mp4 · sidecar 만)이다."""
    root.mkdir(parents=True, exist_ok=True)
    mp4 = root / f'{name}.mp4'
    mp4.write_bytes(b'\0' * 32)
    (root / f'{name}.jsonl').write_text('{}\n')
    if metadata:
        meta = {'mp4': mp4.name, 'sidecar': f'{name}.jsonl'}
        if key_ns is not None:
            meta['episode_key'] = {'sec': key_ns // SEC, 'nanosec': key_ns % SEC}
        (root / f'{name}_metadata.json').write_text(json.dumps(meta))
    return mp4


def _session(root: Path, name: str, *, finished: bool = True) -> Path:
    d = root / '2026-11-28' / name
    d.mkdir(parents=True)
    (d / f'{name}_0.mcap').write_bytes(b'x')
    if finished:
        (d / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n')
    return d


# --- plan_prune -------------------------------------------------------------

def test_registered_in_db_is_kept(tmp_path) -> None:
    mp4 = _recording(tmp_path, 'a', 5 * SEC)
    plan = mod.plan_prune(tmp_path, {mp4.resolve()}, set())
    assert plan.orphans == []
    assert plan.kept[mod.KEEP_DB] == [mp4]


def test_episode_in_a_bag_is_kept(tmp_path) -> None:
    mp4 = _recording(tmp_path, 'a', 5 * SEC + 250)
    plan = mod.plan_prune(tmp_path, set(), {5 * SEC + 250})
    assert plan.orphans == []
    assert plan.kept[mod.KEEP_BAG] == [mp4]


def test_unmatched_set_is_an_orphan_with_all_three_files(tmp_path) -> None:
    _recording(tmp_path, 'a', 5 * SEC)
    plan = mod.plan_prune(tmp_path, set(), {6 * SEC})
    assert len(plan.orphans) == 1
    assert sorted(f.name for f in plan.orphans[0].files) == ['a.jsonl', 'a.mp4', 'a_metadata.json']


def test_db_match_is_by_path_not_by_key(tmp_path) -> None:
    """같은 키의 다른 회차 영상(sim 시계 되감김)을 DB 의 것으로 오판하지 않는다."""
    registered = _recording(tmp_path, 'run1', 5 * SEC)
    _recording(tmp_path, 'run2', 5 * SEC)
    plan = mod.plan_prune(tmp_path, {registered.resolve()}, set())
    assert [rs.mp4.name for rs in plan.orphans] == ['run2.mp4']


def test_mp4_without_metadata_is_left_alone(tmp_path) -> None:
    """레코더는 끝낼 때 metadata 를 쓴다 — 없으면 녹화 중이거나 비정상 종료다."""
    live = _recording(tmp_path, 'live', metadata=False)
    plan = mod.plan_prune(tmp_path, set(), set())
    assert plan.orphans == []
    assert plan.kept[mod.KEEP_UNFINISHED] == [live]


def test_old_format_without_key_is_an_orphan_unless_registered(tmp_path) -> None:
    """키 없는 옛 형식은 bag 과 짝지을 수 없다 — DB 에 없으면 쓸 길이 없다."""
    old = _recording(tmp_path, 'old')
    assert [rs.mp4 for rs in mod.plan_prune(tmp_path, set(), set()).orphans] == [old]
    assert mod.plan_prune(tmp_path, {old.resolve()}, set()).orphans == []


def test_unfinished_sessions(tmp_path) -> None:
    _session(tmp_path, 'session_2026-11-28_10-00-00')
    live = _session(tmp_path, 'session_2026-11-28_11-00-00', finished=False)
    assert mod.unfinished_sessions([tmp_path, tmp_path / 'absent']) == [live]


# --- cmd_recordings_prune ---------------------------------------------------

@pytest.fixture
def env(tmp_path, monkeypatch):
    """레코더 루트 · bag 루트 · 설정을 만들고 DB · bag 조회를 바꿔 끼운다."""
    rec = tmp_path / 'recordings'
    bag = tmp_path / 'rosbag'
    bag.mkdir()
    cfg = SimpleNamespace(recordings_dir=str(rec), rosbag_dir=str(bag), mp4_roots=lambda: [str(rec)], db=None)
    monkeypatch.setattr(mod, 'load_dataset_or_fail', lambda _p: cfg)
    monkeypatch.setattr(mod, 'recording_running', lambda: False)
    monkeypatch.delenv('RDFP_DATA_ROOT', raising=False)
    state = SimpleNamespace(rec=rec, bag=bag, db=set(), keys=set())
    monkeypatch.setattr(mod, 'db_mp4_paths', lambda _cfg: state.db)
    monkeypatch.setattr(mod, 'bag_keys_under', lambda roots: {r: set(state.keys) for r in roots})
    return state


def _run(*argv) -> int:
    args = mod._build_parser().parse_args(['--config', 'x.yaml', *argv])
    return mod.cmd_recordings_prune(args, 'x.yaml')


def test_deletes_only_orphans(env, capsys) -> None:
    kept_db = _recording(env.rec, 'db', 1 * SEC)
    kept_bag = _recording(env.rec, 'bag', 2 * SEC)
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    env.db = {kept_db.resolve()}
    env.keys = {2 * SEC}
    assert _run('--yes') == 0
    assert kept_db.exists() and kept_bag.exists()
    assert not orphan.exists()
    assert not (env.rec / 'orphan.jsonl').exists()
    assert not (env.rec / 'orphan_metadata.json').exists()
    assert 'removed 3 file(s) from 1 recording set(s)' in capsys.readouterr().out


def test_dry_run_deletes_nothing(env) -> None:
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    assert _run('--dry-run') == 0
    assert orphan.exists()


def test_non_interactive_without_yes_refuses(env, monkeypatch) -> None:
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    monkeypatch.setattr('sys.stdin.isatty', lambda: False)
    assert _run() == 1
    assert orphan.exists()


def test_refuses_with_an_unfinished_bag_session(env, caplog) -> None:
    """녹화 중인 세션의 에피소드는 목록에서 빠져 그 영상이 고아로 보인다 — 지우지 않는다."""
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    _session(env.bag, 'session_2026-11-28_11-00-00', finished=False)
    assert _run('--yes') == 1
    assert orphan.exists()
    assert 'refusing to prune' in caplog.text


def test_refuses_while_recording(env, monkeypatch, caplog) -> None:
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    monkeypatch.setattr(mod, 'recording_running', lambda: True)
    assert _run('--yes') == 1
    assert orphan.exists()
    assert 'ros2 bag record is running' in caplog.text


def test_refuses_when_rosbag_dir_is_missing(env) -> None:
    """루트를 잘못 적으면 적재 대기 영상이 전부 고아로 보인다."""
    orphan = _recording(env.rec, 'orphan', 3 * SEC)
    env.bag.rmdir()
    assert _run('--yes') == 1
    assert orphan.exists()


def test_imported_bags_are_consulted_by_default(env, tmp_path, monkeypatch) -> None:
    (tmp_path / 'rosbag_imported').mkdir()
    monkeypatch.setenv('RDFP_DATA_ROOT', str(tmp_path))
    args = mod._build_parser().parse_args([])
    cfg = mod.load_dataset_or_fail('x.yaml')
    assert mod._bag_roots(args, cfg) == [env.bag, tmp_path / 'rosbag_imported']
    args = mod._build_parser().parse_args(['--rosbag-dir', '/a', '--rosbag-dir', '/b'])
    assert mod._bag_roots(args, cfg) == [Path('/a'), Path('/b')]
