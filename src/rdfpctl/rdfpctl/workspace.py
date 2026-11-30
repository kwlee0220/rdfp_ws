"""워크스페이스 루트를 찾는다 — `rdfp_env` 를 켜기 전에도 돌아야 한다 (rdfpctl 가이드 8.3절)."""
from __future__ import annotations

from typing import Optional

import os
from pathlib import Path

# `scripts/rdfpctl` 이 자기 위치에서 구한 루트를 넘긴다.
WS_ENV = 'RDFPCTL_WS'
RC_NAME = '.rdfprc'


def is_workspace(path: Path) -> bool:
    """`src/` 와 `scripts/rosbag.sh` 가 함께 있으면 워크스페이스 루트다.

    `.rdfprc` 는 표지로 쓰지 않는다 — git 에서 제외된 파일이라 클론 직후에는 없다.
    """
    return (path / 'src').is_dir() and (path / 'scripts' / 'rosbag.sh').is_file()


def find_workspace(start: Optional[Path] = None) -> Optional[Path]:
    """환경 변수 → 이 모듈의 실제 위치(심볼릭 링크를 푼다) → `RDFP_HOME` 순으로 찾는다.

    colcon 의 symlink-install 설치본에서도 실제 위치는 `src/rdfpctl/` 아래라 위로 올라가면 루트가 나온다.
    """
    hinted = os.environ.get(WS_ENV)
    if hinted and is_workspace(Path(hinted)):
        return Path(hinted).resolve()
    here = (start or Path(__file__)).resolve()
    for parent in here.parents:
        if is_workspace(parent):
            return parent
    home = os.environ.get('RDFP_HOME')
    if home and is_workspace(Path(home)):
        return Path(home).resolve()
    return None
