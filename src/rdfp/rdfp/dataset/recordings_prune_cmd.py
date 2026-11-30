"""`recordings-prune` 콘솔 스크립트 — 짝 없는 레코더 영상을 지운다.

```bash
ros2 run rdfp recordings-prune --config /data/rdfp/dataset.yaml --dry-run
ros2 run rdfp recordings-prune --config /data/rdfp/dataset.yaml --yes
```

레코더 출력(`recordings_dir`)의 한 벌(mp4 · `.jsonl` sidecar · `_metadata.json`)을 셋으로 가른다.

1. **DB 에 등록됨** — `image_streams.mp4_path` 가 그 mp4 를 가리킨다. 지우면 export · 재생이 깨진다.
2. **bag 에 짝이 있음** — metadata 의 `episode_key` 가 bag 에피소드의 키와 같다. 아직 적재 전이다.
3. **고아** — 둘 다 아니다. bag 이 사라졌거나(녹화 사고 · `rosbag clear`) DB 행만 지운 경우다.
   **이것만 지운다.**

판정의 근거:

1. **짝짓는 열쇠는 `episode_key` 다 — 파일 이름이 아니다.** 이름은 벽시계, 키는 스택 시계라
   `use_sim_time` 스택에서는 무관하다(`recorder_registry` 와 같은 규칙).
2. **키가 겹치면 남긴다.** Isaac 은 재기동마다 sim 시계가 되감겨 다른 회차의 영상이 같은 키를 가질 수
   있다 — 키가 맞으면 남의 것이어도 지우지 않는 쪽으로 기운다.
3. **DB 등록은 키가 아니라 경로로 본다** — 같은 키의 다른 회차 영상을 DB 의 것으로 오판하지 않게.
4. **`_metadata.json` 이 없는 mp4 는 건드리지 않는다** — 레코더는 녹화를 끝낼 때 metadata 를 쓰므로
   녹화 중이거나 비정상 종료된 것이다.
5. **bag 루트에 녹화가 끝나지 않은 세션(`metadata.yaml` 없음)이 있으면 거부한다.** 그 세션은 에피소드
   목록에서 빠지므로(`discover_splits`) 수집 중에 돌리면 **지금 모으는 회차의 영상이 고아로 보인다.**
   `ros2 bag record` 가 떠 있어도 같은 이유로 거부한다.

bag 루트는 `rosbag_dir` 과, 있으면 `$RDFP_DATA_ROOT/rosbag_imported`(적재 후 보관 위치)다 — 보관한
bag 은 재적재할 원본이므로 그 영상도 남긴다. `--rosbag-dir` 를 여러 번 주면 그것들만 본다.
bag 인코딩 출력(`output_mp4_dir` 의 `episode_<id>/`)은 대상이 아니다.

확인 규칙은 다른 파괴적 명령과 같다 — 비대화형에서는 `--yes` 가 필수고, 대화형에서는 `delete` 를
타이핑해야 진행한다. 다른 dataset CLI 와 같은 `*_cmd.py` 형제 모듈이다.
"""

from __future__ import annotations

from typing import Optional, Sequence

import argparse
import json
import logging
import os
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

from .cli_common import (DEFAULT_CONFIG_FILE_PATH, add_common_args, add_config_arg,
                         configure_logging, load_dataset_or_fail, resolve_config_path)

_logger = logging.getLogger(__name__)

#: 대화형 확인에서 타이핑해야 하는 단어.
CONFIRM_WORD = 'delete'

#: 레코더 metadata 접미사 (`recorder_registry.METADATA_SUFFIX` 와 같다 — 그쪽은 psycopg 를 끌어와 import 하지 않는다).
METADATA_SUFFIX = '_metadata.json'

KEEP_DB = 'registered in DB'
KEEP_BAG = 'episode in a bag'
KEEP_UNFINISHED = 'no metadata (recording or crashed)'
ORPHAN = 'orphan'


@dataclass(frozen=True)
class RecordingSet:
    """레코더 한 벌. `episode_ns` 가 `None` 이면 metadata 에 키가 없는 옛 형식이다."""

    mp4: Path
    files: tuple[Path, ...]
    episode_ns: Optional[int]

    @property
    def size(self) -> int:
        total = 0
        for f in self.files:
            try:
                total += f.stat().st_size
            except OSError:
                pass
        return total


@dataclass
class PrunePlan:
    """판정 결과. `orphans` 만 지운다."""

    orphans: list[RecordingSet] = field(default_factory=list)
    kept: dict[str, list[Path]] = field(default_factory=dict)

    def keep(self, reason: str, mp4: Path) -> None:
        self.kept.setdefault(reason, []).append(mp4)


def _read_set(metadata_path: Path) -> Optional[RecordingSet]:
    """metadata 한 개에서 한 벌을 만든다. 읽을 수 없거나 mp4 이름이 없으면 `None`."""
    try:
        meta = json.loads(metadata_path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return None
    mp4_name = meta.get('mp4')
    if not mp4_name:
        return None
    root = metadata_path.parent
    mp4 = root / mp4_name
    files = [metadata_path, mp4]
    if meta.get('sidecar'):
        files.append(root / meta['sidecar'])
    key = meta.get('episode_key')
    episode_ns = None
    if isinstance(key, dict) and 'sec' in key:
        episode_ns = int(key['sec']) * 1_000_000_000 + int(key.get('nanosec', 0))
    return RecordingSet(mp4=mp4, files=tuple(f for f in files if f.exists()), episode_ns=episode_ns)


def plan_prune(recordings_root: Path, db_paths: set[Path], bag_keys: set[int]) -> PrunePlan:
    """레코더 출력을 훑어 지울 것과 남길 것을 가른다. 아무것도 지우지 않는다.

    Args:
        recordings_root: 레코더 출력 루트.
        db_paths: DB `image_streams` 가 가리키는 mp4 의 실제 경로(`resolve()` 한 것).
        bag_keys: bag 루트들에서 감지한 에피소드 키(`start_ns`) 집합.
    """
    plan = PrunePlan()
    claimed: set[Path] = set()
    for meta in sorted(recordings_root.rglob(f'*{METADATA_SUFFIX}')):
        rs = _read_set(meta)
        if rs is None:
            continue
        claimed.add(rs.mp4.resolve())
        if rs.mp4.resolve() in db_paths:
            plan.keep(KEEP_DB, rs.mp4)
        elif rs.episode_ns is not None and rs.episode_ns in bag_keys:
            plan.keep(KEEP_BAG, rs.mp4)
        else:
            plan.orphans.append(rs)
    for mp4 in sorted(recordings_root.rglob('*.mp4')):
        if mp4.resolve() not in claimed:
            plan.keep(KEEP_UNFINISHED, mp4)
    return plan


def unfinished_sessions(roots: Sequence[Path]) -> list[Path]:
    """bag 루트들에서 `metadata.yaml` 이 없는 세션 디렉터리 — 녹화 중이거나 비정상 종료된 것."""
    from rdfp.rosbag.catalog import DATE_DIR_RE, SESSION_DIR_RE

    out: list[Path] = []
    for root in roots:
        if not root.is_dir():
            continue
        for date_dir in sorted(root.iterdir()):
            if not date_dir.is_dir() or not DATE_DIR_RE.match(date_dir.name):
                continue
            for sd in sorted(date_dir.iterdir()):
                if sd.is_dir() and SESSION_DIR_RE.match(sd.name) and not (sd / 'metadata.yaml').is_file():
                    out.append(sd)
    return out


def recording_running() -> bool:
    """`ros2 bag record` 가 떠 있는지 본다. pgrep 이 없으면 '떠 있다'로 본다(지우는 쪽으로 기울지 않게)."""
    try:
        return subprocess.run(['pgrep', '-f', 'ros2 bag record'], capture_output=True).returncode == 0
    except OSError:
        return True


def bag_keys_under(roots: Sequence[Path]) -> dict[Path, set[int]]:
    """bag 루트별 에피소드 키. 루트가 없으면 빈 집합이다."""
    from rdfp.rosbag.episode_ops import load_episodes

    out: dict[Path, set[int]] = {}
    for root in roots:
        out[root] = {be.start_ns for be in load_episodes(root)} if root.is_dir() else set()
    return out


def db_mp4_paths(cfg) -> set[Path]:
    """DB `image_streams.mp4_path` 를 실제 경로로 푼다 — 상대 경로는 영상 루트마다 붙여 본다."""
    from .db.connection import open_connection

    roots = [Path(r) for r in cfg.mp4_roots()]
    out: set[Path] = set()
    with open_connection(cfg.db) as conn:
        with conn.cursor() as cur:
            cur.execute('SELECT mp4_path FROM image_streams')
            rows = [r[0] for r in cur.fetchall()]
    for value in rows:
        p = Path(value)
        candidates = [p] if p.is_absolute() else [r / p for r in roots]
        out.update(c.resolve() for c in candidates)
    return out


def _fmt_bytes(n: int) -> str:
    size = float(n)
    for unit in ('B', 'KB', 'MB', 'GB'):
        if size < 1024.0:
            return f'{size:.1f} {unit}' if unit != 'B' else f'{n} B'
        size /= 1024.0
    return f'{size:.1f} TB'


def _fmt_key(ns: Optional[int]) -> str:
    return '-' if ns is None else f'{ns // 1_000_000_000}.{ns % 1_000_000_000:09d}'


def _print_plan(root: Path, bag_roots: dict[Path, set[int]], plan: PrunePlan) -> None:
    print(f'recordings: {root}')
    for r, keys in bag_roots.items():
        print(f'bag root:   {r}  ({len(keys)} episode(s){"" if r.is_dir() else ", absent"})')
    print()
    for reason in (KEEP_DB, KEEP_BAG, KEEP_UNFINISHED):
        print(f'keep    {reason:<36} {len(plan.kept.get(reason, [])):>5}')
    total = sum(rs.size for rs in plan.orphans)
    print(f'delete  {ORPHAN:<36} {len(plan.orphans):>5}  (~{_fmt_bytes(total)})')
    if plan.orphans:
        print(f'\n{"episode_key":>21}  mp4')
        for rs in plan.orphans:
            print(f'{_fmt_key(rs.episode_ns):>21}  {rs.mp4.relative_to(root)}')


def _confirm(count: int, yes: bool) -> bool:
    if yes:
        return True
    if not sys.stdin.isatty():
        logging.error('refusing to delete without --yes in a non-interactive shell')
        return False
    reply = input(f"type '{CONFIRM_WORD}' to remove {count} recording set(s): ")
    return reply.strip() == CONFIRM_WORD


def _bag_roots(args: argparse.Namespace, cfg) -> list[Path]:
    if args.rosbag_dir:
        return [Path(p) for p in args.rosbag_dir]
    roots = [Path(cfg.rosbag_dir)]
    data_root = os.environ.get('RDFP_DATA_ROOT')
    if data_root and (Path(data_root) / 'rosbag_imported').is_dir():
        roots.append(Path(data_root) / 'rosbag_imported')
    return roots


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='recordings-prune',
        description='Delete recorder mp4 sets that are neither registered in the DB nor matched by a bag episode.')
    add_common_args(p)
    add_config_arg(p, required=False)
    p.add_argument('--rosbag-dir', action='append', metavar='DIR',
                   help='bag 루트 (여러 번 줄 수 있다). 주면 이것들만 본다 — 기본은 설정의 rosbag_dir '
                        '+ $RDFP_DATA_ROOT/rosbag_imported')
    p.add_argument('--yes', action='store_true', help='비대화형 확인 (non-TTY 에서는 필수)')
    p.add_argument('--dry-run', action='store_true', help='지울 것만 보이고 끝낸다')
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    configure_logging(args.log_level)
    config_path = resolve_config_path(args)
    if config_path is None:
        logging.error('no --config given and default config not found: %s', DEFAULT_CONFIG_FILE_PATH)
        return 2
    return cmd_recordings_prune(args, config_path)


def cmd_recordings_prune(args: argparse.Namespace, config_path: str) -> int:
    """`recordings-prune` 명령: 고아 레코더 영상을 찾아 보이고, 확인을 받아 지운다."""
    cfg = load_dataset_or_fail(config_path)
    if cfg is None:
        return 2
    if not cfg.recordings_dir:
        logging.error('recordings_dir is not set in %s - nothing to prune', config_path)
        return 2
    root = Path(cfg.recordings_dir)
    if not root.is_dir():
        logging.error('recordings_dir not found: %s', root)
        return 1

    roots = _bag_roots(args, cfg)
    if not roots[0].is_dir():
        # 루트를 잘못 적었으면 적재 대기 영상이 전부 고아로 보인다 — 지우지 않는다.
        logging.error('rosbag_dir not found: %s (a wrong path would make every pending video look orphaned)',
                      roots[0])
        return 1
    unfinished = unfinished_sessions(roots)
    running = recording_running()
    if unfinished or running:
        for sd in unfinished:
            logging.error('bag session without metadata.yaml: %s', sd)
        if running:
            logging.error('ros2 bag record is running')
        logging.error('refusing to prune: videos of an unfinished bag session would look orphaned - '
                      'finish the collection, or recover with `ros2 bag reindex -s mcap <dir>` first')
        return 1

    try:
        bag_roots = bag_keys_under(roots)
        db_paths = db_mp4_paths(cfg)
    except Exception:
        logging.exception('cannot read the bags or the database - nothing was deleted')
        return 1

    plan = plan_prune(root, db_paths, set().union(*bag_roots.values()))
    _print_plan(root, bag_roots, plan)
    sys.stdout.flush()   # 뒤따르는 로그(stderr)가 표보다 먼저 찍히지 않게 한다
    if not plan.orphans:
        print('\nnothing to delete')
        return 0
    if args.dry_run:
        logging.info('dry-run: nothing was deleted')
        return 0
    if not _confirm(len(plan.orphans), args.yes):
        logging.info('aborted')
        return 1

    removed = failed = 0
    for rs in plan.orphans:
        for f in rs.files:
            try:
                f.unlink()
                removed += 1
            except OSError as exc:
                failed += 1
                logging.error('failed to remove %s: %s', f, exc)
    print(f'removed {removed} file(s) from {len(plan.orphans)} recording set(s)')
    return 1 if failed else 0


__all__ = ['CONFIRM_WORD', 'PrunePlan', 'RecordingSet', 'cmd_recordings_prune', 'main', 'plan_prune',
           'unfinished_sessions']


if __name__ == '__main__':
    sys.exit(main())
