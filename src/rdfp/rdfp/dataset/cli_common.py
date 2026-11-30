"""후처리기 CLI 공통 유틸.

`rosbag` / `dataset` 두 CLI 가 공유하는 로깅 초기화와 공통 argparse 옵션,
dataset 설정 로더 헬퍼를 모아 둔다.
"""

from __future__ import annotations

from typing import Optional

import argparse
import logging
import os
from pathlib import Path

from .config import DatasetConfig, load_dataset_config


LOG_LEVEL_CHOICES: tuple[str, ...] = ('debug', 'info', 'warning', 'error')
LOG_FORMAT: str = '%(asctime)s [%(levelname)s] %(name)s: %(message)s'

# --config 미지정 시 자동 탐색할 기본 설정 파일 경로.
# RDFP_HOME(미설정 시 현재 작업 디렉터리) 아래의 config/dataset_config.yaml 을 가리킨다.
DEFAULT_CONFIG_FILE_PATH: Path = (
    Path(os.getenv('RDFP_HOME', '.')) / 'config' / 'dataset_config.yaml')

#: `--config` 를 생략했을 때 쓸 설정 파일을 정하는 환경 변수. 있으면 `DEFAULT_CONFIG_FILE_PATH` 를 이긴다.
DATASET_CONFIG_ENV = 'RDFP_DATASET_CONFIG'

#: 설정을 고른 근거 — 로그와 `doctor` 출력에 그대로 쓴다.
SOURCE_ARG = '--config'
SOURCE_ENV = DATASET_CONFIG_ENV
SOURCE_DEFAULT = 'default'


def add_common_args(parser: argparse.ArgumentParser) -> None:
    """모든 CLI 의 최상위 파서에 공통 옵션을 추가한다.

    현재는 `--log-level` 한 개만 제공한다.
    """
    parser.add_argument('--log-level', choices=LOG_LEVEL_CHOICES, default='info')


def add_config_arg(parser: argparse.ArgumentParser, *, required: bool = True) -> None:
    """서브파서에 `--config` 옵션을 표준 형태로 추가한다 (dataset CLI 전용)."""
    parser.add_argument(
        '--config', required=required,
        help='path to dataset_config.yaml',
    )


def configure_logging(level_name: str) -> None:
    """logging.basicConfig 를 표준 포맷으로 초기화한다."""
    logging.basicConfig(
        level=getattr(logging, level_name.upper()),
        format=LOG_FORMAT,
    )


def load_dataset_or_fail(path: str) -> DatasetConfig | None:
    """dataset 용 설정을 로드하고 실패 시 로깅 후 None 을 반환한다.

    호출 측은 None 을 받으면 CLI exit code `2` 로 귀결시킨다 (인자/설정 오류).
    """
    try:
        return load_dataset_config(path)
    except (FileNotFoundError, ValueError) as e:
        logging.error('failed to load config: %s', e)
        return None


def default_config_path() -> tuple[Path, str]:
    """`--config` 가 없을 때 쓸 설정 파일과 그 근거. 파일이 있는지는 보지 않는다.

    `RDFP_DATASET_CONFIG` 가 있으면 그것이고, 없으면 `DEFAULT_CONFIG_FILE_PATH` 다.
    **환경 변수가 가리키는 파일이 없어도 기본 경로로 물러나지 않는다** — 사람이 고른 설정 대신
    다른 설정으로 조용히 적재하면, 지금 막으려는 '다른 경로를 보는 적재'가 된다.
    """
    hinted = os.environ.get(DATASET_CONFIG_ENV, '').strip()
    if hinted:
        return Path(hinted).expanduser(), SOURCE_ENV
    return DEFAULT_CONFIG_FILE_PATH, SOURCE_DEFAULT


def choose_config_path(config: Optional[str]) -> tuple[Optional[Path], str]:
    """`--config` 값 → `RDFP_DATASET_CONFIG` → 기본 경로 순으로 고른다. 로그는 남기지 않는다.

    Returns:
        ``(경로, 근거)``. ``--config`` 를 주지 않았는데 고른 파일이 없으면 경로가 ``None`` 이다.
        ``--config`` 로 준 경로는 파일 유무를 보지 않는다 — 없으면 로더가 이유와 함께 거부한다.
    """
    if config:
        return Path(config), SOURCE_ARG
    path, source = default_config_path()
    return (path if path.is_file() else None), source


def resolve_config_path(args: argparse.Namespace) -> str | None:
    """`args.config` → `RDFP_DATASET_CONFIG` → `DEFAULT_CONFIG_FILE_PATH` 순으로 설정 파일을 고른다.

    **고른 파일과 근거를 늘 로그로 남긴다** — `--config` 를 빼면 어느 설정으로 적재했는지가
    명령줄에 안 남기 때문이다. 고르지 못하면 이유를 로그로 남기고 ``None`` 을 돌려준다(호출 측은
    종료 코드 2 로 끝낸다).

    Returns:
        고른 설정 파일 경로. 못 고르면 ``None``.
    """
    path, source = choose_config_path(getattr(args, 'config', None))
    if path is not None:
        logging.info('using config: %s (%s)', path, source)
        return str(path)
    wanted, _ = default_config_path()
    if source == SOURCE_ENV:
        logging.error('%s points to a missing file: %s', DATASET_CONFIG_ENV, wanted)
    else:
        logging.error('no --config given and default config not found: %s (pass --config or set %s)',
                      wanted, DATASET_CONFIG_ENV)
    return None


#: 회차 설정과 `--config` 없이 쓰일 설정을 견주는 키. 적재 결과를 바꾸는 경로 · 토픽 · DB 다.
_COMPARED_PATHS = ('rosbag_dir', 'output_mp4_dir', 'recordings_dir')


def _real(path: Optional[str]) -> Optional[str]:
    return os.path.realpath(path) if path else path


def default_config_differences(config_path: str) -> list[str]:
    """`config_path` 와 `--config` 없이 쓰일 설정이 적재 결과를 다르게 만드는 차이를 적는다.

    수집 스크립트가 회차 설정(`$DATA_ROOT/dataset.yaml`)을 이것에 대어, 다르면 '적재할 때
    `--config` 를 줘야 한다'고 경고한다. 빈 목록이면 `--config` 를 빼도 같은 데이터를 본다.
    경로 · 녹화 토픽 · DB(DSN 변수 이름 · 스키마)만 본다 — 필터 같은 나머지 키는 회차 설정이 쓰지 않는다.
    """
    default, source = choose_config_path(None)
    if default is None:
        wanted, _ = default_config_path()
        return [f'no config would be used without --config ({source}: {wanted} not found)']
    if os.path.realpath(default) == os.path.realpath(config_path):
        return []
    try:
        mine = load_dataset_config(config_path)
    except (FileNotFoundError, ValueError) as exc:
        return [f'cannot read {config_path}: {exc}']
    try:
        other = load_dataset_config(default)
    except (FileNotFoundError, ValueError) as exc:
        return [f'the config used without --config ({default}) cannot be read: {exc}']
    diffs = []
    for key in _COMPARED_PATHS:
        a, b = getattr(mine, key), getattr(other, key)
        # 심볼릭 링크를 푼 경로로 견준다(`/data` → 실제 디스크). 보이는 것은 설정에 적힌 경로다.
        if _real(a) != _real(b):
            diffs.append(f'{key}: {a} (this run) vs {b} ({default})')
    if sorted(mine.topics) != sorted(other.topics):
        only_mine = sorted(set(mine.topics) - set(other.topics))
        only_other = sorted(set(other.topics) - set(mine.topics))
        diffs.append(f'topics differ: only here {only_mine}, only in {default} {only_other}')
    for key, attr in (('dsn_env', 'dsn_env'), ('schema', 'schema_')):
        a, b = getattr(mine.db, attr), getattr(other.db, attr)
        if a != b:
            diffs.append(f'db.{key}: {a} (this run) vs {b} ({default})')
    return diffs


__all__ = [
    'LOG_LEVEL_CHOICES',
    'LOG_FORMAT',
    'DATASET_CONFIG_ENV',
    'DEFAULT_CONFIG_FILE_PATH',
    'add_common_args',
    'choose_config_path',
    'default_config_differences',
    'default_config_path',
    'add_config_arg',
    'configure_logging',
    'load_dataset_or_fail',
    'resolve_config_path',
]
