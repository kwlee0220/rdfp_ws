"""export 영상의 Sim2Real 변환 — 지금은 바닥 색상 보정(floor) 하나다.

알고리즘은 이 저장소에 두지 않는다. **ETRI-Sim2Real_transfer 저장소의 `transfer` 패키지**를
`RDFP_SIM2REAL_TRANSFER`(그 저장소 루트) 에서 불러 쓴다 — 사본을 두면 두 곳의 알고리즘이 조용히
갈라진다. 그 패키지는 numpy · scipy · Pillow 만 쓰므로 ROS 파이썬에서도 lerobot 파이썬에서도 돈다.

변환은 **mp4 한 편을 통째로** 한다(`transfer.video.correct_video`) — 프레임 수와 순서를 그대로
지키고(인코딩 뒤 다시 세어 확인한다) 무손실(`libx264rgb -qp 0`)이 기본이라, frame clock 의
`frame_index` 가 보정본에서도 같은 프레임을 가리킨다. npz 는 보정본을 트리 안 `videos/` 에 두고,
LeRobot v3 는 보정본에서 프레임을 디코드한다. 두 형식이 같은 함수 · 같은 시드 규칙을 써서
같은 에피소드의 같은 프레임은 같은 값이 된다.

**시드는 에피소드마다 다르다** (`seed + episode_id × EPISODE_SEED_STRIDE`, 프레임마다 `+ 프레임 번호`).
모든 에피소드가 같은 시드로 시작하면 k 번째 프레임의 노이즈가 에피소드마다 똑같아져,
학습이 그 무늬를 시각 단서로 쓸 수 있다.
"""

from __future__ import annotations

from typing import Optional

from dataclasses import dataclass
import hashlib
import importlib
import json
import logging
import os
from pathlib import Path
import sys

from .writer import ExportError

LOG = logging.getLogger(__name__)

#: ETRI-Sim2Real_transfer 저장소 루트 — `transfer/video.py` 가 그 아래에 있어야 한다.
SIM2REAL_ENV = 'RDFP_SIM2REAL_TRANSFER'
#: 에피소드 시드 간격 — 한 에피소드의 프레임 수가 이보다 적으면 시드가 겹치지 않는다.
EPISODE_SEED_STRIDE = 1_000_000
GRAIN_MODES = ('per-frame', 'fixed')
CODECS = ('lossless', 'h264')


@dataclass(frozen=True)
class FloorOptions:
    """`export --floor-ref …` 로 받은 바닥 보정 설정."""

    reference: str                     # 실영상 참조 이미지
    config_file: Optional[str] = None  # FloorConfig JSON (`configs/floor.json` 형식)
    seed: Optional[int] = None         # 없으면 JSON 의 `seed`, 그것도 없으면 42
    grain_mode: str = 'per-frame'
    codec: str = 'lossless'
    jobs: int = 0                      # 0 이면 CPU 수(최대 8)


def _load_transfer(root: Optional[str]):
    """`transfer` 패키지의 `config` · `video` 모듈을 `root` 에서 불러온다."""
    if not root:
        raise ExportError(f'floor correction needs {SIM2REAL_ENV} = path to the ETRI-Sim2Real_transfer '
                          f'repository (the folder that contains transfer/video.py)')
    root = os.path.abspath(os.path.expanduser(root))
    if not os.path.isfile(os.path.join(root, 'transfer', 'video.py')):
        raise ExportError(f'{SIM2REAL_ENV}={root} has no transfer/video.py')
    loaded = sys.modules.get('transfer')
    if loaded is not None and not os.path.abspath(getattr(loaded, '__file__', '')).startswith(root + os.sep):
        raise ExportError(f'another module named "transfer" is already imported from {loaded.__file__}')
    if root not in sys.path:
        sys.path.insert(0, root)
    try:
        return importlib.import_module('transfer.config'), importlib.import_module('transfer.video'), root
    except ImportError as exc:
        raise ExportError(f'cannot import the transfer package from {root}: {exc}') from exc


def _sha256(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as fp:
        for block in iter(lambda: fp.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


class FloorMedia:
    """에피소드 mp4 를 바닥 보정한 사본으로 만든다. export 한 번에 하나를 만든다."""

    def __init__(self, options: FloorOptions, *, transfer_root: Optional[str] = None) -> None:
        if options.grain_mode not in GRAIN_MODES:
            raise ExportError(f'floor grain mode must be one of {GRAIN_MODES}')
        if options.codec not in CODECS:
            raise ExportError(f'floor codec must be one of {CODECS}')
        if options.jobs < 0:
            raise ExportError('floor jobs must be >= 0')
        config_mod, self._video, self._root = _load_transfer(
            transfer_root if transfer_root is not None else os.environ.get(SIM2REAL_ENV))
        self.options = options
        settings = self._read_config(options.config_file)
        json_seed = settings.pop('seed', None)
        try:
            self.config = config_mod.FloorConfig(**settings)
        except (TypeError, ValueError) as exc:
            raise ExportError(f'invalid floor config: {exc}') from exc
        seed = options.seed if options.seed is not None else (json_seed if json_seed is not None else 42)
        if type(seed) is not int or not 0 <= seed < 2 ** 62:
            raise ExportError('floor seed must be an integer in [0, 2**62)')
        self.seed = seed
        self.jobs = options.jobs or self._video.default_jobs()
        try:
            from PIL import Image
            import numpy as np

            with Image.open(options.reference) as image:
                self._real = np.asarray(image.convert('RGB'))
        except OSError as exc:
            raise ExportError(f'cannot read floor reference image {options.reference}: {exc}') from exc

    @staticmethod
    def _read_config(path: Optional[str]) -> dict:
        if not path:
            return {}
        try:
            with open(path, encoding='utf-8-sig') as fp:
                settings = json.load(fp)
        except (OSError, ValueError) as exc:
            raise ExportError(f'cannot read floor config {path}: {exc}') from exc
        if not isinstance(settings, dict):
            raise ExportError('floor config must be a JSON object')
        return settings

    def episode_seed(self, episode_id: int) -> int:
        return self.seed + int(episode_id) * EPISODE_SEED_STRIDE

    def apply(self, src: str, dst: str, episode_id: int) -> int:
        """`src` 를 보정해 `dst` 에 쓴다. 프레임 수를 돌려준다(입력과 같음이 확인된 값)."""
        LOG.info('floor correction: episode %d (%s, %d jobs)', episode_id, os.path.basename(src), self.jobs)
        try:
            return self._video.correct_video(
                Path(src), self._real, Path(dst), config=self.config, seed=self.episode_seed(episode_id),
                grain_mode=self.options.grain_mode, codec=self.options.codec, jobs=self.jobs)
        except (OSError, ValueError, RuntimeError) as exc:   # RuntimeError: 워커가 죽은 BrokenProcessPool
            raise ExportError(f'episode {episode_id}: floor correction failed: {exc}') from exc

    def describe(self) -> dict:
        """manifest 에 남길 내용 — 무엇으로 어떻게 바꿨는지 다시 만들 수 있을 만큼."""
        return {'method': 'floor',
                'reference': os.path.abspath(self.options.reference),
                'reference_sha256': _sha256(self.options.reference),
                'config': dict(vars(self.config)),
                'seed': self.seed,
                'seed_rule': f'seed + episode_id * {EPISODE_SEED_STRIDE} + frame_index'
                             if self.options.grain_mode == 'per-frame'
                             else f'seed + episode_id * {EPISODE_SEED_STRIDE}',
                'grain_mode': self.options.grain_mode,
                'codec': self.options.codec,
                'transfer_root': self._root}


__all__ = ['CODECS', 'EPISODE_SEED_STRIDE', 'FloorMedia', 'FloorOptions', 'GRAIN_MODES', 'SIM2REAL_ENV']
