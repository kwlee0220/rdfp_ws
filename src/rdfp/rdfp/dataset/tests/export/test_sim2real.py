"""export 의 Sim2Real 바닥 보정 어댑터(`export/sim2real.py`) 시험.

알고리즘은 ETRI-Sim2Real_transfer 저장소에서 불러오므로, 그 저장소(`RDFP_SIM2REAL_TRANSFER`,
없으면 기본 자리)와 ffmpeg 가 없으면 실제 변환 시험은 건너뛴다. 설정 검사 시험은 늘 돈다.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess

import numpy as np
import pytest

from rdfp.dataset.export.sim2real import EPISODE_SEED_STRIDE, FloorMedia, FloorOptions
from rdfp.dataset.export.writer import ExportError

_DEFAULT_ROOT = os.path.expanduser('~/development/Sim2Real/ETRI-Sim2Real_transfer')
ROOT = os.environ.get('RDFP_SIM2REAL_TRANSFER') or _DEFAULT_ROOT
HAVE_TRANSFER = os.path.isfile(os.path.join(ROOT, 'transfer', 'video.py'))
HAVE_FFMPEG = shutil.which('ffmpeg') is not None and shutil.which('ffprobe') is not None
needs_transfer = pytest.mark.skipif(not HAVE_TRANSFER, reason=f'ETRI-Sim2Real_transfer not found at {ROOT}')
needs_ffmpeg = pytest.mark.skipif(not HAVE_FFMPEG, reason='ffmpeg/ffprobe not installed')


def _frames(n=4, h=64, w=96):
    """녹색 바닥 위를 회색 블록(900 px — 잡음 기준 500 px 보다 크다)이 지나간다."""
    out = []
    for i in range(n):
        f = np.full((h, w, 3), [40, 90, 40], dtype=np.uint8)
        f[10:40, 5 + 6 * i:35 + 6 * i] = 200
        out.append(f)
    return out


def _write_lossless(path, frames):
    h, w, _ = frames[0].shape
    cmd = ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', '10',
           '-i', '-', '-c:v', 'libx264rgb', '-qp', '0', '-pix_fmt', 'rgb24', str(path)]
    subprocess.run(cmd, input=b''.join(f.tobytes() for f in frames), check=True)


def _decode(path, h, w):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', str(path), '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'],
                         check=True, capture_output=True).stdout
    return [np.frombuffer(raw[i:i + h * w * 3], dtype=np.uint8).reshape(h, w, 3)
            for i in range(0, len(raw), h * w * 3)]


@pytest.fixture
def reference(tmp_path):
    from PIL import Image

    real = np.full((90, 160, 3), [70, 130, 90], dtype=np.uint8)
    path = tmp_path / 'real.png'
    Image.fromarray(real).save(path)
    return str(path), real


def test_missing_repository_is_explained(reference):
    with pytest.raises(ExportError, match='RDFP_SIM2REAL_TRANSFER'):
        FloorMedia(FloorOptions(reference=reference[0]), transfer_root='')


def test_wrong_repository_is_refused(reference, tmp_path):
    with pytest.raises(ExportError, match='no transfer/video.py'):
        FloorMedia(FloorOptions(reference=reference[0]), transfer_root=str(tmp_path))


@needs_transfer
def test_unreadable_reference_is_refused(tmp_path):
    with pytest.raises(ExportError, match='cannot read floor reference'):
        FloorMedia(FloorOptions(reference=str(tmp_path / 'none.png')), transfer_root=ROOT)


@needs_transfer
@pytest.mark.parametrize('settings, cli_seed, expected', [
    ({}, None, 42), ({'seed': 7}, None, 7), ({'seed': 7}, 3, 3)])
def test_seed_precedence_cli_then_json_then_default(reference, tmp_path, settings, cli_seed, expected):
    cfg = tmp_path / 'floor.json'
    cfg.write_text(json.dumps(settings))
    media = FloorMedia(FloorOptions(reference=reference[0], config_file=str(cfg), seed=cli_seed),
                       transfer_root=ROOT)
    assert media.seed == expected
    assert media.episode_seed(5) == expected + 5 * EPISODE_SEED_STRIDE


@needs_transfer
@pytest.mark.parametrize('settings', [{'typo': 1}, {'grain_scale': -1}, []])
def test_bad_config_is_refused(reference, tmp_path, settings):
    cfg = tmp_path / 'floor.json'
    cfg.write_text(json.dumps(settings))
    with pytest.raises(ExportError):
        FloorMedia(FloorOptions(reference=reference[0], config_file=str(cfg)), transfer_root=ROOT)


@needs_transfer
def test_describe_records_what_was_applied(reference):
    media = FloorMedia(FloorOptions(reference=reference[0], seed=9), transfer_root=ROOT)
    info = media.describe()
    assert info['method'] == 'floor' and info['seed'] == 9 and info['codec'] == 'lossless'
    assert len(info['reference_sha256']) == 64
    assert info['config']['grain_scale'] == 0.3
    json.dumps(info)   # manifest 에 그대로 들어간다


@needs_transfer
@needs_ffmpeg
def test_each_frame_matches_the_still_image_correction(reference, tmp_path):
    """보정본의 k 번째 프레임 = 정지 이미지 보정(시드 = 에피소드 시드 + k) — frame_index 가 그대로 맞는다."""
    import sys

    path, real = reference
    frames = _frames()
    src, dst = tmp_path / 'in.mp4', tmp_path / 'out' / 'ep.mp4'
    _write_lossless(src, frames)
    media = FloorMedia(FloorOptions(reference=path, seed=11, jobs=1), transfer_root=ROOT)
    assert media.apply(str(src), str(dst), 3) == len(frames)
    sys.path.insert(0, ROOT)
    from transfer.floor import correct

    out = _decode(dst, *frames[0].shape[:2])
    assert len(out) == len(frames)
    base = 11 + 3 * EPISODE_SEED_STRIDE
    for k, (got, frame) in enumerate(zip(out, frames)):
        np.testing.assert_array_equal(got, correct(frame, real, seed=base + k))


@needs_transfer
@needs_ffmpeg
def test_episodes_get_different_grain(reference, tmp_path):
    path, _ = reference
    src = tmp_path / 'in.mp4'
    _write_lossless(src, _frames(n=1))
    media = FloorMedia(FloorOptions(reference=path, jobs=1), transfer_root=ROOT)
    media.apply(str(src), str(tmp_path / 'a.mp4'), 1)
    media.apply(str(src), str(tmp_path / 'b.mp4'), 2)
    a, b = _decode(tmp_path / 'a.mp4', 64, 96)[0], _decode(tmp_path / 'b.mp4', 64, 96)[0]
    assert not np.array_equal(a, b)


@needs_transfer
def test_broken_video_is_an_export_error(reference, tmp_path):
    bad = tmp_path / 'bad.mp4'
    bad.write_bytes(b'not a video')
    media = FloorMedia(FloorOptions(reference=reference[0], jobs=1), transfer_root=ROOT)
    with pytest.raises(ExportError, match='episode 4: floor correction failed'):
        media.apply(str(bad), str(tmp_path / 'o.mp4'), 4)
