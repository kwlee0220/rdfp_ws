"""체크포인트의 학습 규약(``rdfp_spec.json``)과 배치 조건 대조(P3).

``rdfp-train`` 의 ``train.py`` 가 체크포인트마다 ``rdfp_spec.json`` 을 남긴다 — export 의
``ExportSpec`` 과 카메라 이름(추가 카메라는 ``extra_cameras`` 의 이름 · 토픽) · 실제로 쓴 chunk 길이다. 배치 쪽 조건으로 같은 모양의
``ExportSpec`` 을 만들어 :meth:`ExportSpec.assert_compatible` 로 대조한다. 어긋나도 에러가
나지 않고 "학습은 됐는데 잘 안 된다"로만 나타나는 항목들이라 기동 전에 거부한다.

torch 를 import 하지 않는다.
"""
from __future__ import annotations

from typing import Optional

import dataclasses
import json
from pathlib import Path

from rdfp.dataset.export.dataset_meta import ExportSpec, MetadataError

__all__ = ['CheckpointInfo', 'MetadataError', 'build_deploy_spec', 'check_deploy', 'load_checkpoint_info']

SPEC_FILE = 'rdfp_spec.json'
POSTPROCESSOR_FILE = 'policy_postprocessor.json'
PREPROCESSOR_FILE = 'policy_preprocessor.json'


@dataclasses.dataclass(frozen=True)
class CheckpointInfo:
    path: Path
    spec: ExportSpec
    camera_name: str
    chunk_len_used: int
    step: Optional[int]
    # (배치 키 이름, 토픽) — 정책이 실제로 먹는 추가 카메라(손목 등). 순서가 학습 순서다.
    extra_cameras: tuple = ()


def load_checkpoint_info(path: str) -> CheckpointInfo:
    """체크포인트 디렉터리를 검사하고 학습 규약을 읽는다.

    전처리기 · 후처리기가 없으면 거부한다 — 후처리기 없이 정책 출력을 쓰면 정규화된 값이
    라디안 관절 목표로 나가 **오류 없이 엉뚱한 자세로 간다**(2026-12-13 이전
    ``train.py`` 체크포인트가 그랬다).
    """
    root = Path(path).expanduser()
    if not root.is_dir():
        raise FileNotFoundError(f'checkpoint directory not found: {root}')
    missing = [name for name in (SPEC_FILE, PREPROCESSOR_FILE, POSTPROCESSOR_FILE, 'config.json')
               if not (root / name).is_file()]
    if missing:
        raise FileNotFoundError(f'checkpoint {root} is missing {missing} '
                                '(checkpoints saved before 2026-12-13 have no postprocessor; retrain)')
    raw = json.loads((root / SPEC_FILE).read_text())
    spec = ExportSpec.from_dict(raw['export_spec'])
    extra = []
    for entry in raw.get('extra_cameras') or ():
        name, topic = str(entry.get('name') or ''), str(entry.get('topic') or '')
        if not name or not topic:
            raise MetadataError(f'{root / SPEC_FILE}: extra_cameras entry needs name and topic: {entry!r}')
        extra.append((name, topic))
    unknown = [t for _, t in extra if t not in spec.extra_camera_topics]
    if unknown:
        raise MetadataError(f'{root / SPEC_FILE}: extra camera topics {unknown} are not in the export spec '
                            f'{list(spec.extra_camera_topics)}')
    # 규약은 **정책이 쓴 카메라** 기준으로 둔다 — export 에 손목 카메라가 있어도
    # `--no-extra-cameras` 로 학습했으면 단일 카메라 정책이다(P3 가 카메라 수를 대조한다).
    spec = dataclasses.replace(spec, extra_camera_topics=tuple(t for _, t in extra))
    return CheckpointInfo(path=root, spec=spec, camera_name=str(raw['camera_name']),
                          chunk_len_used=int(raw.get('chunk_len_used', spec.chunk_len)),
                          step=raw.get('step'), extra_cameras=tuple(extra))


def build_deploy_spec(train: ExportSpec, *, delta_sec: float, step_sec: float, camera_topic: str,
                      camera_hz: float, backend: Optional[str],
                      extra_camera_topics: Optional[tuple] = None) -> ExportSpec:
    """배치 쪽 조건으로 만든 ``ExportSpec``.

    관절 · 그리퍼 심볼 · 레이블 · chunk 길이는 노드가 학습 규약을 그대로 따르므로 학습 값을
    쓴다. 노드가 정하는 값(Δ · 스텝 · 카메라 토픽 · 실측 주기 · 백엔드 · 추가 카메라 토픽)만
    바꾼다. ``extra_camera_topics`` 를 안 주면 학습 값을 쓴다.
    """
    extra = train.extra_camera_topics if extra_camera_topics is None else tuple(extra_camera_topics)
    return dataclasses.replace(train, delta_sec=float(delta_sec), step_sec=float(step_sec),
                               camera_topic=camera_topic, camera_hz=float(camera_hz),
                               backend=backend or None, extra_camera_topics=extra)


def check_deploy(train: ExportSpec, deploy: ExportSpec, *, camera_hz_tol: float = 0.2) -> list:
    """대조한다. 어긋나면 :class:`MetadataError`. 통과하면 경고할 거리(문자열 목록)를 돌려준다.

    ``camera_topic`` 은 ``assert_compatible`` 이 보지 않으므로 여기서 경고한다 — remap 으로
    같은 카메라를 다른 이름에 받는 경우가 있어 거부하지는 않는다.
    """
    train.assert_compatible(deploy, camera_hz_tol=camera_hz_tol)
    warnings = []
    if train.camera_topic and deploy.camera_topic != train.camera_topic:
        warnings.append(f'camera_topic differs: train={train.camera_topic!r} deploy={deploy.camera_topic!r}')
    for j, (t_train, t_deploy) in enumerate(zip(train.extra_camera_topics, deploy.extra_camera_topics)):
        if t_train != t_deploy:
            warnings.append(f'extra camera {j} topic differs: train={t_train!r} deploy={t_deploy!r}')
    if not (train.backend and deploy.backend):
        warnings.append(f'backend not compared: train={train.backend!r} deploy={deploy.backend!r}')
    return warnings
