"""`export` 콘솔 스크립트 — 적재된 에피소드를 학습 샘플 트리로 내보낸다 (E7).

설계는 [E7_저장_형식_설계.md](../../../../docs/learning/저장_형식.md) 다.

```bash
ros2 run rdfp export --config dataset_config.yaml --out /data/rdfp/datasets/v2
ros2 run rdfp export --config dataset_config.yaml --out /tmp/cmp --label joint_command
ros2 run rdfp export --config dataset_config.yaml --out /data/rdfp/datasets/v2_ok --result success
```

`--result` 는 작업 판정(`sessions.success`)으로 고른다 — 기본 선택과 `--episodes` 둘 다에 걸린다.
`--demonstration-source twin,teleop_keyboard` 는 시연 출처(`sessions.metadata->>'demonstration_source'`)로
고른다 — 키가 없는 에피소드는 `unknown` 이며 그것을 적어야만 들어간다. 고른 조건과 출처별 건수는
`manifest.selection` 에 남는다.
**평가 롤아웃(`policy`)은 출처를 고르지 않아도 뺀다** — 학습된 정책이 움직인 에피소드라 시연이
아니다. 넣으려면 `--demonstration-source policy` 처럼 이름으로 적는다. 뺀 건수는
`manifest.selection.demonstration_source.excluded_by_default` 에 남는다.
`--source-ratio twin=1,teleop_keyboard=1` 은 출처를 고르면서 **비율을 맞춘다** — 많은 쪽을 덜어 내고
(복제하지 않는다), 비율을 지키는 범위에서 가장 많이 남긴다. 덜어 낼 에피소드는 `--source-ratio-seed`
로 무작위 추출한다(같은 시드면 같은 선택). export 가 신뢰할 수 없는 에피소드를 빼면 비율이 틀어질
수 있어, 끝난 뒤 실제 출처별 건수를 다시 세어 어긋나면 알린다.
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
import math
import os
import random
import shlex
import sys

from ..episode_metadata import (DEMONSTRATION_SOURCE_KEY, DEMONSTRATION_SOURCES, NON_DEMONSTRATION_SOURCES,
                                SOURCE_UNKNOWN)
from .cli_common import (add_common_args, add_config_arg,
                         configure_logging, load_dataset_or_fail, resolve_config_path)
from .db.connection import open_connection
from .export.sim2real import CODECS as FLOOR_CODECS
from .export.sim2real import GRAIN_MODES as FLOOR_GRAIN_MODES
from .export.sim2real import SIM2REAL_ENV, FloorMedia, FloorOptions
from .export.still_trim import StillTrim
from .export.writer import (DEFAULT_COMMAND_TOPIC, DEFAULT_JOINT_TOPIC, DEFAULT_MAX_EXTRA_LAG_SEC,
                            LABEL_COMMAND, LABEL_PLAN, ExportError, export_dataset)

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


#: `--demonstration-source` 가 받는 값. `unknown` 은 키가 없는 에피소드(규약 이전 · 출처를 안 남긴 생산자).
SOURCE_CHOICES: tuple[str, ...] = (*DEMONSTRATION_SOURCES, *NON_DEMONSTRATION_SOURCES, SOURCE_UNKNOWN)


def parse_sources(spec: Optional[str]) -> Optional[list]:
    """`twin,teleop_keyboard` 를 목록으로. 비면 `None`(거르지 않는다). 모르는 값은 거부한다."""
    if not spec:
        return None
    sources = [s.strip() for s in spec.split(',') if s.strip()]
    unknown = [s for s in sources if s not in SOURCE_CHOICES]
    if unknown:
        raise argparse.ArgumentTypeError(
            f'unknown demonstration source(s) {unknown}; choose from {list(SOURCE_CHOICES)}')
    return sources


def episode_sources(conn, ids: list) -> dict:
    """에피소드 id → 시연 출처. 키가 없으면 `unknown` — **`twin` 으로 짐작하지 않는다.**"""
    with conn.cursor() as cur:
        cur.execute(f"SELECT id, metadata->>'{DEMONSTRATION_SOURCE_KEY}' FROM sessions "
                    'WHERE id = ANY(%s)', (list(ids),))
        found = {r[0]: r[1] for r in cur.fetchall()}
    return {i: found.get(i) or SOURCE_UNKNOWN for i in ids}


def filter_by_source(conn, ids: list, allowed: Optional[list]) -> tuple:
    """`ids` 중 출처가 `allowed` 인 것만 남긴다 (순서 유지).

    Returns:
        `(kept, counts)` — `counts` 는 **거르기 전** 출처별 건수다. `allowed` 가 없으면 거르지
        않고 건수만 센다(manifest 에 남긴다).
    """
    sources = episode_sources(conn, ids)
    counts: dict = {}
    for source in sources.values():
        counts[source] = counts.get(source, 0) + 1
    if not allowed:
        return list(ids), counts
    return [i for i in ids if sources[i] in allowed], counts


def parse_ratio(spec: Optional[str]) -> Optional[dict]:
    """`twin=1,teleop_keyboard=2` 를 `{출처: 가중치}` 로. 비면 `None`.

    가중치는 양의 유한 실수다 — 0 은 "빼라"는 뜻인데 그러면 그 출처를 적지 않으면 된다.
    """
    if not spec:
        return None
    ratio: dict = {}
    for item in (x.strip() for x in spec.split(',')):
        if not item:
            continue
        name, sep, value = item.partition('=')
        name = name.strip()
        if not sep:
            raise argparse.ArgumentTypeError(f'{item!r}: expected SOURCE=WEIGHT')
        if name not in SOURCE_CHOICES:
            raise argparse.ArgumentTypeError(
                f'unknown demonstration source {name!r}; choose from {list(SOURCE_CHOICES)}')
        if name in ratio:
            raise argparse.ArgumentTypeError(f'source {name!r} given twice')
        try:
            weight = float(value)
        except ValueError:
            raise argparse.ArgumentTypeError(f'{item!r}: weight is not a number') from None
        if not math.isfinite(weight) or weight <= 0:
            raise argparse.ArgumentTypeError(f'{item!r}: weight must be a positive number')
        ratio[name] = weight
    return ratio or None


def ratio_targets(counts: dict, ratio: dict) -> dict:
    """출처별로 남길 건수 — 비율을 지키는 범위에서 가장 많이.

    가장 모자란 출처가 정하는 배율 ``k = min(n_s / w_s)`` 에 가중치를 곱해 내림한다. 복제하지 않으므로
    어떤 출처도 가진 것보다 많이 남지 않는다.

    Raises:
        ValueError: 비율에 적은 출처의 에피소드가 하나도 없을 때 — 그 비율은 맞출 수 없다.
    """
    empty = [s for s in ratio if not counts.get(s)]
    if empty:
        raise ValueError(f'no episode from {", ".join(empty)} — the ratio cannot be met')
    scale = min(counts[s] / w for s, w in ratio.items())
    # 1e-9 — 3 × (2/3) 처럼 부동소수점이 정수 바로 아래로 떨어지는 것을 막는다.
    return {s: int(math.floor(scale * w + 1e-9)) for s, w in ratio.items()}


def balance_by_ratio(ids: list, sources: dict, ratio: dict, seed: int) -> tuple:
    """`ids` 를 출처 비율에 맞춰 덜어 낸다 (순서 유지).

    Args:
        ids: 후보 — 모두 `ratio` 에 적힌 출처여야 한다(먼저 :func:`filter_by_source` 로 거른다).
        sources: 에피소드 id → 출처 (:func:`episode_sources`).
        ratio: 출처 → 가중치 (:func:`parse_ratio`).
        seed: 덜어 낼 에피소드를 고르는 난수 시드. 출처마다 따로 섞으므로 한 출처의 후보가
            바뀌어도 다른 출처의 선택은 그대로다.

    Returns:
        `(kept, targets)` — `targets` 는 출처별로 남긴 건수.

    Raises:
        ValueError: :func:`ratio_targets` 와 같다.
    """
    pools: dict = {}
    for i in ids:
        pools.setdefault(sources[i], []).append(i)
    targets = ratio_targets({s: len(p) for s, p in pools.items()}, ratio)
    chosen: set = set()
    for source, target in targets.items():
        pool = sorted(pools[source])
        chosen.update(random.Random(f'{seed}:{source}').sample(pool, target))
    return [i for i in ids if i in chosen], targets


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='export', description='적재된 에피소드를 ACT 학습 샘플 트리로 내보낸다 (E7).')
    add_common_args(p)
    add_config_arg(p, required=False)
    p.add_argument('--out', required=True, help='데이터셋 루트 (없으면 만든다)')
    p.add_argument('--episodes', help='예: 1-3,7. 생략하면 영상이 있는 에피소드 전부')
    p.add_argument('--result', choices=tuple(_RESULT_SQL),
                   help='작업 판정으로 고른다 (none = 판정 없음 — 실패가 아니다). 생략하면 거르지 않는다')
    sources = p.add_mutually_exclusive_group()
    sources.add_argument('--demonstration-source', type=parse_sources, metavar='SRC[,SRC…]',
                         help=f'시연 출처로 고른다 ({", ".join(SOURCE_CHOICES)}). 주면 출처 키가 없는 '
                              f'에피소드는 {SOURCE_UNKNOWN} 을 함께 적어야 들어간다. 생략하면 거르지 않되 '
                              f'평가 롤아웃({", ".join(NON_DEMONSTRATION_SOURCES)})은 뺀다')
    sources.add_argument('--source-ratio', type=parse_ratio, metavar='SRC=W[,SRC=W…]',
                         help='시연 출처를 고르면서 비율을 맞춘다 (예: twin=1,teleop_keyboard=1). 많은 쪽을 '
                              '무작위로 덜어 내고 복제하지 않는다. 적지 않은 출처는 빠진다')
    p.add_argument('--source-ratio-seed', type=int, default=0,
                   help='--source-ratio 가 덜어 낼 에피소드를 고르는 난수 시드 (기본 0)')
    p.add_argument('--label', choices=(LABEL_PLAN, LABEL_COMMAND), default=LABEL_PLAN,
                   help='관절-계획(기본) 또는 관절-명령(비교 기준, 단일 백엔드만)')
    p.add_argument('--chunk-len', type=int, default=20,
                   help='chunk 길이 k. **고려 중인 최댓값으로 둔다** — 짧은 k 는 '
                        '앞에서 잘라 쓰면 되고 재export 가 필요 없다 (설계 §5)')
    p.add_argument('--delta-sec', type=float, default=0.1, help='첫 스텝 오프셋 Δ')
    p.add_argument('--step-sec', type=float, default=0.1, help='행동 스텝 T_a')
    p.add_argument('--arm-joints', help='쉼표로 구분한 관절 순서 (생략하면 DB 의 순서)')
    p.add_argument('--camera-topic', default='', help='시계로 쓸 카메라 (여럿이면 필수)')
    p.add_argument('--extra-cameras', default='all', metavar='all|none|TOPIC[,TOPIC…]',
                   help='기준 카메라 말고 함께 실을 카메라 (기본 all — 첫 에피소드의 나머지 카메라 전부, '
                        '이름순). 실으면 .npz 에 extra_frame_index, episodes.jsonl 에 extra_mp4 가 생긴다. '
                        '카메라가 하나면 아무것도 바뀌지 않는다. npz 형식만 받는다')
    p.add_argument('--max-extra-lag-sec', type=float, default=DEFAULT_MAX_EXTRA_LAG_SEC,
                   help='추가 카메라 프레임을 기준 프레임과 짝지을 때 허용 시차 (같은 timestamp, 없으면 '
                        '직전 프레임을 쓴다). 넘는 행이 있는 에피소드는 기본 제외다(extra_camera_unpaired)')
    trim = p.add_argument_group(
        '정지 구간 잘라내기 (npz 만)',
        '시연의 정지 구간을 시간축에서 지운다 — 그 구간의 행을 빼고, 남은 행의 action chunk 가 '
        '곧바로 다음 동작을 가리키게 한다. 에피소드 끝의 정지는 남긴다')
    trim.add_argument('--trim-still', action='store_true',
                      help='정지 구간을 잘라낸다 (관측 · 레이블 팔 속도, 그리퍼 폭 · 명령이 모두 멈춘 구간)')
    trim.add_argument('--still-speed', type=float, default=StillTrim.speed,
                      help='정지로 보는 팔 관절 속도 노름 상한 (rad/s)')
    trim.add_argument('--still-keep-sec', type=float, default=StillTrim.keep_sec,
                      help='정지 구간마다 앞에서 남길 길이 (초)')
    p.add_argument('--joint-topic', default=DEFAULT_JOINT_TOPIC)
    p.add_argument('--command-topic', default=DEFAULT_COMMAND_TOPIC)
    p.add_argument('--keep-untrustworthy', action='store_true',
                   help='기본 제외 에피소드도 통계에 넣는다 — 이벤트가 없어 정상 종료로 '
                        '**가정한** 연산이 있거나(assumed_full_duration), 레이블이 쓸 연산이 '
                        '하나도 없거나(no_usable_operation), 트윈 연산과 servo 설정값이 같은 '
                        '시간에 팔을 몬(mixed_command_sources) 에피소드')
    p.add_argument('--copy-media', action='store_true',
                   help='mp4 를 트리 안 videos/ 로 복사한다 (manifest.media_root=dataset) — '
                        '학습 기계로 옮길 때 recordings 디렉터리를 따로 챙기지 않아도 된다')
    p.add_argument('--format', choices=('npz', 'lerobot_v3'), default='npz',
                   help='npz(학습 정본, 기본) 또는 lerobot_v3(교환용 파생물 — fps 격자로 다시 '
                        '샘플링한다. lerobot==0.4.4 가 있는 파이썬에서 돌린다)')
    p.add_argument('--fps', type=int, default=10, help='lerobot_v3: 격자 fps (실측 주기를 보고 고른다)')
    p.add_argument('--max-skew-sec', type=float, default=0.2,
                   help='lerobot_v3: 격자 timestamp와 영상 프레임의 최대 시차 — 넘는 에피소드는 제외하고 manifest 의 excluded 에 남긴다')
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


def _extra_cameras_arg(value: str):
    """`--extra-cameras` 를 `export_dataset(extra_cameras=)` 값으로 — all · none 은 그대로, 나머지는 토픽 목록."""
    if value in ('all', 'none'):
        return value
    return tuple(t.strip() for t in value.split(',') if t.strip())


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
            ratio = args.source_ratio
            allowed = list(ratio) if ratio else args.demonstration_source
            kept, counts = filter_by_source(conn, ids, allowed)
            source_selection: dict = {'allowed': allowed, 'counts_before': counts}
            rollouts = {s: counts[s] for s in NON_DEMONSTRATION_SOURCES if counts.get(s)}
            if not allowed and rollouts:
                # **평가 롤아웃은 학습 데이터가 아니다** — 출처를 고르지 않았으면 뺀다. 적어야 들어간다.
                # filter_by_source 에 넘기지 않는다 — 남길 출처가 없으면 빈 목록이 '거르지 않음'이 된다.
                sources_of = episode_sources(conn, ids)
                kept = [i for i in ids if sources_of[i] not in rollouts]
                print(f'left out {sum(rollouts.values())} non-demonstration episode(s) '
                      f'({_format_counts(rollouts)}) — name the source in --demonstration-source to include')
                source_selection['excluded_by_default'] = rollouts
                if not kept:
                    LOG.error('only non-demonstration episodes (%s) — nothing to export', _format_counts(rollouts))
                    return 1
            sources: dict = {}
            if ratio:
                sources = episode_sources(conn, kept)
                try:
                    kept, targets = balance_by_ratio(kept, sources, ratio, args.source_ratio_seed)
                except ValueError as exc:
                    LOG.error('--source-ratio %s: %s (%s)', _format_ratio(ratio), exc,
                              _format_counts(counts))
                    return 1
                print(f'--source-ratio {_format_ratio(ratio)} (seed {args.source_ratio_seed}): '
                      f'{len(kept)} of {len(ids)} episode(s) kept ({_format_counts(targets)}; '
                      f'before: {_format_counts(counts)})')
                if not kept:
                    LOG.error('the ratio leaves no episode — nothing to export')
                    return 1
                source_selection.update(ratio=ratio, seed=args.source_ratio_seed,
                                        counts_selected=targets)
            elif allowed:
                # **조용히 빼지 않는다** — 출처별 건수까지 보여야 '모름'이 빠진 것이 보인다.
                print(f'--demonstration-source {",".join(allowed)}: {len(kept)} of {len(ids)} '
                      f'episode(s) kept ({_format_counts(counts)})')
                if not kept:
                    LOG.error('no episode from %s — nothing to export', ','.join(allowed))
                    return 1
            elif counts.get(SOURCE_UNKNOWN):
                LOG.info('%d episode(s) have no demonstration_source (%s)', counts[SOURCE_UNKNOWN],
                         _format_counts(counts))
            ids = kept
            selection = {'result': args.result, 'demonstration_source': source_selection}
            LOG.info('exporting %d episode(s) as %s', len(ids), args.label)
            if args.format == 'lerobot_v3':
                from .export.lerobot_v3 import export_lerobot_v3

                if args.extra_cameras not in ('all', 'none'):
                    LOG.error('--extra-cameras: lerobot_v3 exports the frame-clock camera only')
                    return 2
                if args.trim_still:
                    LOG.error('--trim-still: lerobot_v3 resamples onto a fixed grid; npz only')
                    return 2

                result = export_lerobot_v3(
                    conn, ids, out_dir=args.out, fps=args.fps, max_skew_sec=args.max_skew_sec,
                    label=args.label, camera_topic=args.camera_topic,
                    joint_topic=args.joint_topic, command_topic=args.command_topic,
                    media_roots=cfg.mp4_roots(),
                    skip_untrustworthy=not args.keep_untrustworthy,
                    media_filter=media_filter, selection=selection)
                conn.rollback()
                print(f'{len(result["kept"])} episode(s), {result["frames"]} frame(s) '
                      f'-> {args.out} (LeRobot v3 @ {args.fps} fps)')
                for item in result['excluded']:
                    print(f'  excluded: episode {item["episode_id"]} ({item["reason"]})')
                if ratio:
                    _report_final_mix(ratio, sources, result['kept'], source_selection)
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
                media_filter=media_filter, selection=selection,
                extra_cameras=_extra_cameras_arg(args.extra_cameras),
                max_extra_lag_sec=args.max_extra_lag_sec,
                still_trim=(StillTrim(speed=args.still_speed, keep_sec=args.still_keep_sec)
                            if args.trim_still else None))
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
    if getattr(meta.spec, "extra_camera_topics", ()):
        print(f'  frame clock {meta.spec.camera_topic} '
              f'+ extra camera(s) {", ".join(meta.spec.extra_camera_topics)}')
    # **조용히 빼지 않는다** — 무엇을 왜 뺐는지는 사람이 알아야 한다.
    dropped: dict = {}
    for e in lines:
        if not e.trustworthy:
            dropped.setdefault(e.exclusion_reason, []).append(e.episode_id)
    verb = 'kept despite' if args.keep_untrustworthy else 'excluded'
    for reason, episode_ids in dropped.items():
        print(f'  {verb} ({reason}): {episode_ids}')
    for note in meta.notes:
        print(f'  note: {note}')
    if args.source_ratio:
        _report_final_mix(args.source_ratio, sources, meta.episodes, source_selection)
    return 0


def _format_counts(counts: dict) -> str:
    return ', '.join(f'{source} {n}' for source, n in sorted(counts.items()))


def _format_ratio(ratio: dict) -> str:
    return ','.join(f'{source}={w:g}' for source, w in ratio.items())


def _report_final_mix(ratio: dict, sources: dict, kept: Sequence, selection: dict) -> bool:
    """export 가 끝난 뒤 실제로 들어간 출처별 건수를 본다. 비율에서 벗어났으면 경고하고 False.

    export 는 신뢰할 수 없는 에피소드(`assumed_full_duration` · `no_usable_operation` …)나 영상 시차가
    큰 에피소드를 스스로 뺀다 — 고른 뒤에 빠지므로 비율이 틀어질 수 있다. **조용히 넘기지 않는다.**
    """
    final: dict = {}
    for i in kept:
        final[sources[i]] = final.get(sources[i], 0) + 1
    selected = selection.get('counts_selected', {})
    if final == {s: n for s, n in selected.items() if n}:
        return True
    LOG.warning('--source-ratio %s: export excluded episodes after selection — the mix is %s, '
                'selected %s; the ratio is no longer exact (see manifest excluded)',
                _format_ratio(ratio), _format_counts(final), _format_counts(selected))
    return False


__all__ = ['LEROBOT_PYTHON_ENV', 'SOURCE_CHOICES', 'build_parser', 'cmd_export', 'episode_sources',
           'balance_by_ratio', 'filter_by_result', 'filter_by_source', 'floor_options', 'main',
           'parse_ratio', 'parse_sources', 'ratio_targets', 'reexec_for_lerobot']


if __name__ == '__main__':
    sys.exit(main())
