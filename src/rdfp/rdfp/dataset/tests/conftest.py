"""dataset 시험 공통 — 사용자 셸의 환경이 시험에 새어 들지 않게 한다."""

from __future__ import annotations

import pytest


@pytest.fixture(autouse=True)
def _no_dataset_config_env(monkeypatch):
    """`RDFP_DATASET_CONFIG` 가 셸에 있으면 `--config` 없는 시험이 그 파일을 읽는다 — 지운다.

    기본 경로 시험은 `cli_common.DEFAULT_CONFIG_FILE_PATH` 를 바꿔 끼우는데, 이 변수가 그것을 이긴다.
    """
    monkeypatch.delenv('RDFP_DATASET_CONFIG', raising=False)
