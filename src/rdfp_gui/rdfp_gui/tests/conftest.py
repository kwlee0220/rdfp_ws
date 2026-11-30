"""Qt 테스트 공통 — 화면 없는 환경에서 돈다 (`offscreen` 플랫폼 플러그인)."""

from __future__ import annotations

import os

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')


@pytest.fixture(autouse=True)
def _isolated_history(tmp_path, monkeypatch):
    """작업 이력(SQLite)을 시험마다 임시 디렉터리에 — 사용자 홈에 쓰지 않는다."""
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path / 'state'))
    # 사용자 셸의 기본 설정 선택이 시험에 새어 들지 않게 한다 (cli_common.DATASET_CONFIG_ENV).
    monkeypatch.delenv('RDFP_DATASET_CONFIG', raising=False)


@pytest.fixture(scope='session')
def qapp():
    """세션에 하나뿐인 QApplication. PySide6 가 없으면 Qt 테스트는 통째로 skip 한다."""
    QtWidgets = pytest.importorskip('PySide6.QtWidgets')
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield app
