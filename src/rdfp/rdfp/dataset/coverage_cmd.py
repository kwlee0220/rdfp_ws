"""`coverage-check` 콘솔 스크립트 — 물체가 카메라 영상에 담겼는지 에피소드마다 잰다.

```bash
ros2 run rdfp coverage-check --config config/dataset_config.yaml --backend panda_isaac
ros2 run rdfp coverage-check --backend panda_functionbay --episodes 3-5 --margin-px 30 \\
    --overlay-dir /tmp/coverage
ros2 run rdfp coverage-check --camera my_camera.yaml --episodes 7 --format json
```

결정 19(카메라 중심 관측)의 전제 — **조작 대상과 놓을 자리가 카메라에 안정적으로 담긴다** — 를
적재된 데이터로 확인한다(미구현_목록 E8). 에피소드의 `scene_objects`(`/scene/objects` ·
`/scene/fixtures`) GT 위치를 레코더 영상의 프레임 timestamp마다 투영해 물체별로 `in` · `partial` ·
`out` · `missing` 비율과 가장 긴 공백을 낸다. 판정 규칙은 `rdfp.dataset.inspect.coverage` 에 있다.

1. **시야만 판정한다 — 팔 · 그리퍼에 가린 것은 못 잡는다.** `--overlay-dir` 로 투영을 그려 넣은
   이미지를 남기고 사람이 본다. 화면 밖으로 나가기 시작한 프레임은 간격과 무관하게 함께 남긴다.
2. **카메라 모델은 백엔드가 정한다.** `--backend panda_isaac` 는 `robot_control` 의
   `isaac_scene.json`(정본), `panda_functionbay` 는 `rdfp` 의 `coverage_camera_panda_functionbay.yaml`
   (문서 값에서 만든 근사 — 세로 약 30 px 오차)을 읽는다. `--camera` 로 파일을 직접 줄 수 있다.
3. **영상 해상도가 카메라 모델과 다르면 그 에피소드를 거부한다** — 해상도를 바꾼 회차에 옛 모델을
   대면 판정이 조용히 틀린다(펑션베이는 2026-12-07 에 640×480 → 1280×720 으로 바뀌었다).

종료 코드: 0 = 모든 물체가 `--min-in-view` 이상, 1 = 미달한 물체가 있거나 판정할 수 없는 에피소드가
있음, 2 = 설정 · 인자 오류. 다른 dataset CLI 와 같은 `*_cmd.py` 형제 모듈이다.
"""

from __future__ import annotations

from typing import Optional, Sequence

import argparse
import json
import logging
import sys
from pathlib import Path

from .cli_common import add_common_args, add_config_arg, configure_logging, load_dataset_or_fail, resolve_config_path
from .episode_delete_cmd import parse_id_spec
from .inspect import coverage as cov

_logger = logging.getLogger(__name__)

#: 백엔드 → (패키지, share 안의 상대 경로). 소스 트리에서 돌릴 때는 `_SOURCE_FALLBACK` 를 쓴다.
_BACKEND_CAMERAS = {
    'panda_isaac': ('robot_control', 'config/isaac_scene.json'),
    'panda_functionbay': ('rdfp', 'config/coverage_camera_panda_functionbay.yaml'),
}

#: `src/rdfp/rdfp/dataset/<this>` → `src/`
_SRC_ROOT = Path(__file__).resolve().parents[3]


def default_camera_file(backend: str) -> str:
    """백엔드의 카메라 파일 경로 — 설치본 share 를 먼저, 없으면 소스 트리를 본다."""
    try:
        from robot_control.backend_profiles import canonical_backend
        backend = canonical_backend(backend)
    except ImportError:
        pass
    if backend not in _BACKEND_CAMERAS:
        raise ValueError(f"no camera model for backend '{backend}' "
                         f"(known: {sorted(_BACKEND_CAMERAS)}); pass --camera")
    package, rel = _BACKEND_CAMERAS[backend]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = Path(get_package_share_directory(package)) / rel
        if candidate.is_file():
            return str(candidate)
    except Exception:  # noqa: BLE001 — 설치본이 없으면 소스 트리로 넘어간다
        pass
    candidate = _SRC_ROOT / package / rel
    if candidate.is_file():
        return str(candidate)
    raise FileNotFoundError(f'camera file for {backend} not found ({package}/{rel})')


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='coverage-check',
        description='Project scene_objects ground-truth poses onto recorded camera frames and report, '
                    'per object, how often it is inside the image. Occlusion is not detected.')
    add_common_args(p)
    add_config_arg(p, required=False)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument('--backend', help='camera model by backend: panda_isaac | panda_functionbay')
    src.add_argument('--camera', help='camera model file (.json = isaac_scene.json, else camera YAML)')
    p.add_argument('--episodes', metavar='SPEC', help='episode ids, e.g. 3,5-7 (default: all)')
    p.add_argument('--camera-topic', help='camera topic when an episode has several videos')
    p.add_argument('--margin-px', type=float, default=0.0,
                   help='shrink the image border by this many pixels before judging (default 0)')
    p.add_argument('--min-in-view', type=float, default=0.95,
                   help="pass threshold for the fraction of frames judged 'in' (default 0.95)")
    p.add_argument('--overlay-dir', help='write PNG frames with the projections drawn in')
    p.add_argument('--overlay-every', type=int, default=20,
                   help='overlay every N-th frame, plus the first frame of every gap (default 20)')
    p.add_argument('--overlay-max', type=int, default=200, help='at most this many PNGs per episode')
    p.add_argument('--format', choices=['text', 'json'], default='text')
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    configure_logging(args.log_level)
    config_path = resolve_config_path(args)
    if config_path is None:
        return 2
    return cmd_coverage(args, config_path)


def _episode_ids(conn, spec: Optional[str]) -> list[int]:
    if spec:
        return parse_id_spec(spec)
    with conn.cursor() as cur:
        cur.execute('SELECT id FROM sessions ORDER BY id')
        return [int(r[0]) for r in cur.fetchall()]


def _pick_topic(topics: list[str], wanted: Optional[str]) -> str:
    if wanted:
        if wanted not in topics:
            raise LookupError(f'no video for {wanted} (have: {topics})')
        return wanted
    if not topics:
        raise LookupError('no video registered (image_streams is empty for this episode)')
    if len(topics) > 1:
        raise LookupError(f'several videos {topics}; pick one with --camera-topic')
    return topics[0]


def overlay_indices(results: Sequence[cov.ObjectCoverage], n_frames: int, every: int, limit: int) -> list[int]:
    """그릴 프레임 위치 — `every` 간격, 그리고 어느 물체든 `in` 에서 벗어나기 시작한 프레임."""
    picks = set(range(0, n_frames, max(every, 1)))
    for r in results:
        for i, state in enumerate(r.states):
            if state != cov.IN and (i == 0 or r.states[i - 1] == cov.IN):
                picks.add(i)
    return sorted(picks)[:max(limit, 0)]


def write_overlays(mp4: str, out_dir: Path, episode_id: int, video: cov.EpisodeVideo,
                   camera: cov.PinholeCamera, tracks: dict, results: Sequence[cov.ObjectCoverage],
                   positions: Sequence[int]) -> int:
    """고른 프레임에 투영을 그려 `ep<id>_f<frame_index>.png` 로 쓴다. 쓴 개수를 돌려준다."""
    import av
    import cv2

    wanted = {video.frame_index[p]: p for p in positions}
    out_dir.mkdir(parents=True, exist_ok=True)
    written = 0
    with av.open(mp4) as container:
        for index, frame in enumerate(container.decode(video=0)):
            pos = wanted.get(index)
            if pos is None:
                if index > max(wanted, default=-1):
                    break
                continue
            stamp = video.stamp_ns[pos]
            drawn = []
            for r in results:
                obj = next((o for o in tracks[r.topic].at(stamp) if str(o.get('name', '')) == r.name), None)
                if obj is not None:
                    drawn.append((obj, r.states[pos]))
            img = cov.draw_overlay(frame.to_ndarray(format='bgr24'), camera, drawn)
            cv2.imwrite(str(out_dir / f'ep{episode_id}_f{index:05d}.png'), img)
            written += 1
    return written


def cmd_coverage(args: argparse.Namespace, config_path: str) -> int:
    """`coverage-check` 명령 본체."""
    cfg = load_dataset_or_fail(config_path)
    if cfg is None:
        return 2
    try:
        camera_file = args.camera or default_camera_file(args.backend)
        camera = cov.load_camera(camera_file)
        if args.episodes:
            parse_id_spec(args.episodes)
    except (ValueError, FileNotFoundError, KeyError) as exc:
        logging.error('%s', exc)
        return 2

    try:
        reports, failed = _check_episodes(args, cfg, camera)
    except Exception as exc:  # noqa: BLE001 — DB · 파일 오류는 한 줄로 알리고 끝낸다
        logging.error('coverage check failed: %s', exc)
        return 1

    summary = {'camera': camera.source, 'margin_px': args.margin_px, 'min_in_view': args.min_in_view,
               'episodes': reports, 'ok': not failed}
    if args.format == 'json':
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    else:
        _print_text(summary, args.overlay_dir)
    return 1 if failed else 0


def _check_episodes(args: argparse.Namespace, cfg, camera: cov.PinholeCamera) -> tuple[list[dict], bool]:
    """에피소드마다 판정한다. 판정할 수 없는 에피소드는 `error` 를 달고 실패로 센다."""
    from .db.connection import open_connection
    from .inspect.db_inspect import _resolve_mp4

    reports: list[dict] = []
    failed = False
    with open_connection(cfg.db) as conn:
        for episode_id in _episode_ids(conn, args.episodes):
            report: dict = {'episode_id': episode_id}
            reports.append(report)
            try:
                topic = _pick_topic(cov.camera_topics(conn, episode_id), args.camera_topic)
                video = cov.load_video(conn, episode_id, topic)
                if (video.width, video.height) != (camera.width, camera.height):
                    raise LookupError(f'video is {video.width}x{video.height} but the camera model is '
                                      f'{camera.width}x{camera.height} ({camera.source})')
                if not video.stamp_ns:
                    raise LookupError(f'no image_frames rows for {topic}')
                tracks = cov.load_scene_tracks(conn, episode_id)
                if not tracks:
                    raise LookupError('no scene_objects rows (/scene/objects, /scene/fixtures)')
            except LookupError as exc:
                report['error'] = str(exc)
                failed = True
                continue
            results = cov.evaluate(camera, video.stamp_ns, tracks, margin_px=args.margin_px)
            report.update(camera_topic=topic, frames=len(video.stamp_ns),
                          objects=[dict(r.as_dict(), ok=r.ratio(cov.IN) >= args.min_in_view) for r in results])
            failed = failed or any(not o['ok'] for o in report['objects'])
            if args.overlay_dir:
                mp4 = _resolve_mp4(video.mp4_path, cfg.mp4_roots())
                if mp4 is None:
                    report['overlay_error'] = f'mp4 not found: {video.mp4_path} (roots {cfg.mp4_roots()})'
                else:
                    positions = overlay_indices(results, len(video.stamp_ns), args.overlay_every,
                                                args.overlay_max)
                    report['overlays'] = write_overlays(mp4, Path(args.overlay_dir), episode_id, video,
                                                        camera, tracks, results, positions)
        conn.rollback()
    return reports, failed


def _print_text(summary: dict, overlay_dir: Optional[str]) -> None:
    print(f'camera: {summary["camera"]}')
    print(f'margin {summary["margin_px"]:g} px, pass if in-view >= {summary["min_in_view"]:.0%}')
    for rep in summary['episodes']:
        if 'error' in rep:
            print(f'\nepisode {rep["episode_id"]}: SKIPPED — {rep["error"]}')
            continue
        print(f'\nepisode {rep["episode_id"]}  ({rep["camera_topic"]}, {rep["frames"]} frames)')
        print(f'  {"TOPIC":<16} {"OBJECT":<14} {"IN%":>6} {"PART%":>6} {"OUT%":>6} {"MISS%":>6} '
              f'{"GAP_S":>6}  RESULT')
        for o in rep['objects']:
            r = o['ratio']
            print(f'  {o["topic"]:<16} {o["name"]:<14} {100 * r["in"]:6.1f} {100 * r["partial"]:6.1f} '
                  f'{100 * r["out"]:6.1f} {100 * r["missing"]:6.1f} {o["longest_gap_sec"]:6.2f}  '
                  f'{"ok" if o["ok"] else "FAIL"}')
        if 'overlays' in rep:
            print(f'  overlays: {rep["overlays"]} PNG(s) in {overlay_dir}')
        if 'overlay_error' in rep:
            print(f'  overlays: {rep["overlay_error"]}')
    print('\nresult:', 'ok' if summary['ok'] else 'FAIL')
    print('note: occlusion by the arm/gripper is NOT detected — review the overlay images.')


__all__ = ['cmd_coverage', 'default_camera_file', 'main', 'overlay_indices']


if __name__ == '__main__':
    sys.exit(main())
