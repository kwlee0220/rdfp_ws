"""`export` 콘솔 스크립트 — 적재된 에피소드를 학습 샘플 트리로 내보낸다 (E7).

설계는 [E7_저장_형식_설계.md](../../../../docs/learning/저장_형식.md) 다.

```bash
ros2 run rdfp export --config dataset_config.yaml --out /data/rdfp/datasets/v2
ros2 run rdfp export --config dataset_config.yaml --out /tmp/cmp --label joint_command
ros2 run rdfp export --config dataset_config.yaml --out /data/rdfp/datasets/v2_ok --result success
```

`--result` 는 작업 판정(`sessions.success`)으로 고른다 — 기본 선택과 `--episodes` 둘 다에 걸린다.
**`none` 은 판정 없음이며 실패가 아니다**(텔레오퍼레이션 등). 실패 에피소드도 유효한 학습
데이터라 기본은 거르지 않는다(스키마 주석).

**LeRobot v3(`--format lerobot_v3`)는 lerobot 이 있는 파이썬에서 돈다.** ROS 파이썬에는 lerobot 이
없으므로, 지금 파이썬에서 `lerobot` 을 못 찾으면 **`RDFP_LEROBOT_PYTHON` 의 파이썬으로 자신을
`exec` 한다** — 데이터셋 GUI 가 쓰는 것과 같은 변수 · 같은 방식(명령 접두 + `-m rdfp.dataset.export_cmd`,
`PYTHONPATH` 는 `rdfp` 루트)이라 `rdfpctl export --format lerobot_v3` 가 그대로 된다. `exec` 라 PID 와
종료 코드가 이어진다. 변수가 없거나, 다시 실행한 쪽에서도 lerobot 이 없으면 이유를 말하고 멈춘다
(무한 재실행을 막으려고 `RDFP_LEROBOT_REEXEC=1` 을 표시로 남긴다).

**Sim2Real 바닥 보정(`--floor-ref <실영상>`)** 은 영상을 보정한 사본으로 내보낸다 — npz 는 트리 안
`videos/`(= `--copy-media`), LeRobot v3 는 보정본에서 디코드한다. 알고리즘은 ETRI-Sim2Real_transfer
저장소(`RDFP_SIM2REAL_TRANSFER`)에서 불러오며, 쓴 설정은 `manifest.json` 의 `sim2real` 에 남는다
(`export/sim2real.py`).

**ROS 없이도 돈다** — DB 와 numpy 만 쓴다. 다른 dataset CLI 와 같은 `*_cmd.py`
형제 모듈이며 `dataset <sub>` 디스패처를 되살리지 않는다.
"""

from __future__ import annotations

from typing import Optional, Sequence

import argparse
import importlib.util
import logging
import os
import shlex
import sys

from .cli_common import (add_common_args, add_config_arg,
                         configure_logging, load_dataset_or_fail, resolve_config_path)
from .db.connection import open_connection
from .export.sim2real import CODECS as FLOOR_CODECS
from .export.sim2real import GRAIN_MODES as FLOOR_GRAIN_MODES
from .export.sim2real import SIM2REAL_ENV, FloorMedia, FloorOptions
from .export.writer import (DEFAULT_COMMAND_TOPIC, DEFAULT_JOINT_TOPIC, LABEL_COMMAND,
                            LABEL_PLAN, ExportError, export_dataset)

LOG = logging.getLogger('rdfp.dataset.export')


def _parse_episodes(spec: Optional[str]) -> Optional[list]:
    """`1-3,7` 을 `[1, 2, 3, 7]` 로. `None` 이면 전부다."""
    if not spec:
        return None
    out = []
    for piece in spec.split(','):
        piece = piece.strip()
        if not piece:
            continue
        if '-' in piece.lstrip('-'):
            lo, _, hi = piece.partition('-')
            out.extend(range(int(lo), int(hi) + 1))
        else:
            out.append(int(piece))
    return out


def _all_episodes(conn) -> list:
    """카메라 프레임이 있는 에피소드만 고른다 — 없으면 frame clock 이 안 선다."""
    with conn.cursor() as cur:
        cur.execute('SELECT DISTINCT s.id FROM sessions s '
                    'JOIN image_streams i ON i.episode_id = s.id ORDER BY s.id')
        return [r[0] for r in cur.fetchall()]


#: `--result` 값 → `sessions.success` 조건. 식별자가 아니라 고정 문자열이라 SQL 에 그대로 붙인다.
_RESULT_SQL = {'success': 'success IS TRUE', 'failure': 'success IS FALSE', 'none': 'success IS NULL'}


def filter_by_result(conn, ids: list, result: Optional[str]) -> list:
    """`ids` 중 작업 판정이 `result` 인 것만 남긴다 (순서 유지). `result` 가 없으면 그대로."""
    if not result:
        return list(ids)
    with conn.cursor() as cur:
        cur.execute(f'SELECT id FROM sessions WHERE id = ANY(%s) AND {_RESULT_SQL[result]}', (list(ids),))
        keep = {r[0] for r in cur.fetchall()}
    return [i for i in ids if i in keep]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='export', description='적재된 에피소드를 ACT 학습 샘플 트리로 내보낸다 (E7).')
    add_common_args(p)
    add_config_arg(p, required=False)
    p.add_argument('--out', required=True, help='데이터셋 루트 (없으면 만든다)')
    p.add_argument('--episodes', help='예: 1-3,7. 생략하면 영상이 있는 에피소드 전부')
    p.add_argument('--result', choices=tuple(_RESULT_SQL),
                   help='작업 판정으로 고른다 (none = 판정 없음 — 실패가 아니다). 생략하면 거르지 않는다')
    p.add_argument('--label', choices=(LABEL_PLAN, LABEL_COMMAND), default=LABEL_PLAN,
                   help='관절-계획(기본) 또는 관절-명령(비교 기준, 단일 백엔드만)')
    p.add_argument('--chunk-len', type=int, default=20,
                   help='chunk 길이 k. **고려 중인 최댓값으로 둔다** — 짧은 k 는 '
                        '앞에서 잘라 쓰면 되고 재export 가 필요 없다 (설계 §5)')
    p.add_argument('--delta-sec', type=float, default=0.1, help='첫 스텝 오프셋 Δ')
    p.add_argument('--step-sec', type=float, default=0.1, help='행동 스텝 T_a')
    p.add_argument('--arm-joints', help='쉼표로 구분한 관절 순서 (생략하면 DB 의 순서)')
    p.add_argument('--camera-topic', default='', help='시계로 쓸 카메라 (여럿이면 필수)')
    p.add_argument('--joint-topic', default=DEFAULT_JOINT_TOPIC)
    p.add_argument('--command-topic', default=DEFAULT_COMMAND_TOPIC)
    p.add_argument('--keep-untrustworthy', action='store_true',
                   help='이벤트가 없어 정상 종료로 **가정한** 에피소드도 통계에 넣는다')
    p.add_argument('--copy-media', action='store_true',
                   help='mp4 를 트리 안 videos/ 로 복사한다 (manifest.media_root=dataset) — '
                        '학습 기계로 옮길 때 recordings 디렉터리를 따로 챙기지 않아도 된다')
    p.add_argument('--format', choices=('npz', 'lerobot_v3'), default='npz',
                   help='npz(학습 정본, 기본) 또는 lerobot_v3(교환용 파생물 — fps 격자로 다시 '
                        '샘플링한다. lerobot==0.4.4 가 있는 파이썬에서 돌린다)')
    p.add_argument('--fps', type=int, default=10, help='lerobot_v3: 격자 fps (실측 주기를 보고 고른다)')
    p.add_argument('--max-skew-sec', type=float, default=0.2,
                   help='lerobot_v3: 격자 시각과 영상 프레임의 최대 시차 — 넘는 에피소드는 제외하고 manifest 의 excluded 에 남긴다')
    floor = p.add_argument_group(
        'Sim2Real 바닥 보정 (floor)',
        f'--floor-ref 를 주면 영상에 바닥 색상 보정을 적용한다. 알고리즘은 ETRI-Sim2Real_transfer 저장소에서 '
        f'불러온다 — {SIM2REAL_ENV} 에 그 저장소 경로가 있어야 한다. npz 는 보정본을 videos/ 에 넣는다'
        f'(--copy-media 를 켠 것과 같다)')
    floor.add_argument('--floor-ref', metavar='IMAGE',
                       help='실영상 참조 이미지 — 주면 바닥 보정을 켠다')
    floor.add_argument('--floor-config', metavar='JSON',
                       help='바닥 보정 설정 (ETRI-Sim2Real_transfer 의 configs/floor.json 형식)')
    floor.add_argument('--floor-seed', type=int,
                       help='노이즈 시드 (생략하면 --floor-config 의 seed, 그것도 없으면 42). '
                            '에피소드마다 seed + episode_id × 1e6 에서 시작한다')
    floor.add_argument('--floor-grain-mode', choices=FLOOR_GRAIN_MODES, default='per-frame',
                       help='per-frame: 프레임마다 다른 노이즈(기본) · fixed: 에피소드 안에서 같은 노이즈')
    floor.add_argument('--floor-codec', choices=FLOOR_CODECS, default='lossless',
                       help='보정본 인코딩 — lossless(libx264rgb -qp 0, 기본) 또는 h264(crf 18). '
                            '무손실은 노이즈 때문에 원본보다 훨씬 크다')
    floor.add_argument('--floor-jobs', type=int, default=0,
                       help='프레임을 나눠 처리할 프로세스 수 (0 = CPU 수, 최대 8). 결과는 이 값과 무관하다')
    return p


def floor_options(args: argparse.Namespace) -> Optional[FloorOptions]:
    """`--floor-*` 를 :class:`FloorOptions` 로. `--floor-ref` 없이 다른 `--floor-*` 를 주면 거부한다."""
    if not args.floor_ref:
        defaults = (('--floor-config', None), ('--floor-seed', None), ('--floor-grain-mode', 'per-frame'),
                    ('--floor-codec', 'lossless'), ('--floor-jobs', 0))
        given = [name for name, default in defaults if getattr(args, name[2:].replace('-', '_')) != default]
        if given:
            raise ExportError(f'{", ".join(given)} needs --floor-ref')
        return None
    return FloorOptions(reference=args.floor_ref, config_file=args.floor_config, seed=args.floor_seed,
                        grain_mode=args.floor_grain_mode, codec=args.floor_codec, jobs=args.floor_jobs)


#: LeRobot v3 export 를 돌릴 파이썬(명령 접두) — 데이터셋 GUI(`rdfp_gui.jobs`)와 같은 변수다.
LEROBOT_PYTHON_ENV = 'RDFP_LEROBOT_PYTHON'
#: 다시 실행한 프로세스라는 표시 — 그쪽에서도 lerobot 이 없으면 또 exec 하지 않고 멈춘다.
_REEXEC_ENV = 'RDFP_LEROBOT_REEXEC'


def _rdfp_root() -> str:
    """`rdfp` 패키지가 있는 경로 — 다른 파이썬이 같은 코드를 보게 한다(GUI 의 `rdfp_source_root`)."""
    import rdfp

    return os.path.dirname(os.path.dirname(os.path.abspath(rdfp.__file__)))


def reexec_for_lerobot(argv: Sequence[str]) -> Optional[int]:
    """lerobot 이 없으면 `RDFP_LEROBOT_PYTHON` 으로 자신을 exec 한다. 돌아오면 종료 코드(실패)다.

    lerobot 이 있으면 `None` — 이 프로세스에서 그대로 진행한다.
    """
    if importlib.util.find_spec('lerobot') is not None:
        return None
    if os.environ.get(_REEXEC_ENV):
        LOG.error('lerobot is not importable in %s either - check that it has lerobot==0.4.4 '
                  '(+ psycopg, pydantic, pyyaml)', LEROBOT_PYTHON_ENV)
        return 2
    prefix = shlex.split(os.environ.get(LEROBOT_PYTHON_ENV, '').strip())
    if not prefix:
        LOG.error('LeRobot v3 export needs lerobot==0.4.4, which this Python (%s) does not have; '
                  'set %s to a Python command that has it (+ psycopg, pydantic, pyyaml), e.g. '
                  '$HOME/development/rdfp/rdfp-train/.venv/bin/python (after `uv sync --group export` there; '
                  '.rdfprc sets it when that venv exists)',
                  sys.executable, LEROBOT_PYTHON_ENV)
        return 2
    env = dict(os.environ, PYTHONPATH=_rdfp_root(), **{_REEXEC_ENV: '1'})
    command = [*prefix, '-m', 'rdfp.dataset.export_cmd', *argv]
    LOG.info('lerobot not found here - re-running with %s: %s', LEROBOT_PYTHON_ENV, prefix[0])
    sys.stdout.flush()
    sys.stderr.flush()
    try:
        os.execvpe(command[0], command, env)
    except OSError as exc:
        LOG.error('cannot run %s (%s): %s', LEROBOT_PYTHON_ENV, command[0], exc)
        return 2
    return 2   # exec 가 돌아오지 않는다 — 시험에서 바꿔 끼웠을 때만 여기 온다


def main(argv: Optional[Sequence[str]] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    args = build_parser().parse_args(argv)
    configure_logging(args.log_level)
    if args.format == 'lerobot_v3':
        rc = reexec_for_lerobot(argv)
        if rc is not None:
            return rc
    config_path = resolve_config_path(args)
    if config_path is None:
        return 2
    return cmd_export(args, config_path)


def cmd_export(args: argparse.Namespace, config_path: str) -> int:
    """`export` 명령: 에피소드를 학습 샘플 트리로 내보낸다."""
    cfg = load_dataset_or_fail(config_path)
    if cfg is None:
        return 2
    try:
        # DB 를 열기 전에 확인한다 — 참조 이미지 · 저장소 경로가 틀렸으면 아무것도 읽지 않고 멈춘다.
        floor = floor_options(args)
        media_filter = FloorMedia(floor) if floor is not None else None
    except ExportError as exc:
        LOG.error('%s', exc)
        return 2
    if media_filter is not None:
        LOG.info('floor correction on: reference %s, seed %d, %s, %s', floor.reference, media_filter.seed,
                 floor.grain_mode, floor.codec)
        if args.format == 'npz' and not args.copy_media:
            LOG.info('--floor-ref implies --copy-media: corrected videos go to videos/ in the dataset')
    try:
        with open_connection(cfg.db) as conn:
            ids = _parse_episodes(args.episodes) or _all_episodes(conn)
            if not ids:
                LOG.error('no episodes with camera frames — nothing to export')
                return 1
            if args.result:
                kept = filter_by_result(conn, ids, args.result)
                # **조용히 빼지 않는다** — 몇 건이 판정 때문에 빠졌는지 보인다.
                print(f'--result {args.result}: {len(kept)} of {len(ids)} episode(s) kept')
                ids = kept
                if not ids:
                    LOG.error('no episode with result=%s — nothing to export', args.result)
                    return 1
            LOG.info('exporting %d episode(s) as %s', len(ids), args.label)
            if args.format == 'lerobot_v3':
                from .export.lerobot_v3 import export_lerobot_v3

                result = export_lerobot_v3(
                    conn, ids, out_dir=args.out, fps=args.fps, max_skew_sec=args.max_skew_sec,
                    label=args.label, camera_topic=args.camera_topic,
                    joint_topic=args.joint_topic, command_topic=args.command_topic,
                    media_roots=cfg.mp4_roots(),
                    skip_untrustworthy=not args.keep_untrustworthy,
                    media_filter=media_filter)
                conn.rollback()
                print(f'{len(result["kept"])} episode(s), {result["frames"]} frame(s) '
                      f'-> {args.out} (LeRobot v3 @ {args.fps} fps)')
                for item in result['excluded']:
                    print(f'  excluded: episode {item["episode_id"]} ({item["reason"]})')
                return 0
            meta, lines = export_dataset(
                conn, ids, out_dir=args.out, label=args.label,
                delta_sec=args.delta_sec, step_sec=args.step_sec,
                chunk_len=args.chunk_len,
                arm_joints=tuple(args.arm_joints.split(',')) if args.arm_joints else (),
                camera_topic=args.camera_topic, joint_topic=args.joint_topic,
                command_topic=args.command_topic,
                recordings_dir=cfg.recordings_dir,
                skip_untrustworthy=not args.keep_untrustworthy,
                copy_media=args.copy_media, media_roots=cfg.mp4_roots(),
                media_filter=media_filter)
            conn.rollback()   # 읽기만 했다
    except ExportError as exc:
        LOG.error('%s', exc)
        return 1
    except Exception:
        logging.exception('export failed')
        return 1

    print(f'{len(meta.episodes)} episode(s), {meta.samples} sample(s) -> {args.out}')
    print(f'  camera {meta.spec.camera_hz:.2f} Hz (measured) '
          f'· chunk_len {meta.spec.chunk_len} · label {meta.spec.label}')
    dropped = [e.episode_id for e in lines if not e.trustworthy]
    if dropped:
        # **조용히 빼지 않는다** — 가정으로 만든 레이블이 섞였는지는 사람이 알아야 한다.
        print(f'  excluded (assumed full duration): {dropped}')
    for note in meta.notes:
        print(f'  note: {note}')
    return 0


__all__ = ['LEROBOT_PYTHON_ENV', 'build_parser', 'cmd_export', 'filter_by_result', 'floor_options', 'main',
           'reexec_for_lerobot']


if __name__ == '__main__':
    sys.exit(main())
