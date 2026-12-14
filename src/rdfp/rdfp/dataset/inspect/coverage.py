"""카메라 커버리지 검증 — `scene_objects` 의 GT 위치를 레코더 영상 프레임에 투영한다.

결정 19(카메라 중심 관측, `docs/learning/scene_objects_observation_decision.md`)는 물체 위치를
관측에서 뺀다. 그 결정은 **물체가 카메라에 안정적으로 담긴다는 전제**에서만 성립하고, 깨지면
mode averaging 으로 학습이 조용히 실패한다. 이 모듈은 그 전제를 프레임 단위로 잰다
(미구현_목록 E8).

판정은 **시야(FOV) 판정뿐이다.** 물체의 기준점(중심 + 외곽 상자 꼭짓점)을 핀홀 모델로 투영해
프레임마다 `in`(전부 화면 안) · `partial`(일부만) · `out`(전부 밖 또는 카메라 뒤) · `missing`
(그 timestamp의 스냅샷에 물체가 없음)으로 가른다. **팔 · 그리퍼에 가려진 것은 판정하지 않는다** —
로봇 형상을 투영해야 하는데 그만한 정밀도의 모델이 없다. 가림은 투영을 그려 넣은 이미지
(`draw_overlay`)를 사람이 본다.

ROS 를 요구하지 않는다. DB 에서 읽는 함수만 `psycopg` 커넥션을 받는다.
"""

from __future__ import annotations

from typing import Any, Iterable, Optional, Sequence

import bisect
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

#: 프레임별 판정 값.
IN = 'in'
PARTIAL = 'partial'
OUT = 'out'
MISSING = 'missing'
STATES = (IN, PARTIAL, OUT, MISSING)

#: 조작 대상과 펑션베이 고정물. 같은 `scene_objects` 테이블에 `topic_id` 로 갈려 들어간다.
OBJECTS_TOPIC = '/scene/objects'
FIXTURES_TOPIC = '/scene/fixtures'
SCENE_TOPICS = (OBJECTS_TOPIC, FIXTURES_TOPIC)

#: Isaac 카메라의 가로 조리개(mm) 기본값 — `scripts/isaac/sim_side/setup_scene.py` 의
#: `spec.get("horizontal_aperture", 21.0)` 과 같아야 한다(`test_coverage.py` 가 대조한다).
ISAAC_DEFAULT_H_APERTURE = 21.0

#: 일반 카메라 파일(YAML)이 받는 키.
_CAMERA_FILE_KEYS = {'width', 'height', 'fx', 'fy', 'cx', 'cy', 'position', 'orientation', 'axes',
                     'frame_id', 'source', 'note'}


def quat_to_matrix(xyzw: Sequence[float]) -> np.ndarray:
    """쿼터니언(ROS 규약 xyzw)을 3×3 회전 행렬로. 정규화해서 쓴다."""
    q = np.asarray(xyzw, dtype=float)
    if q.shape != (4,):
        raise ValueError(f'quaternion must have 4 components (xyzw), got {list(xyzw)}')
    n = float(np.linalg.norm(q))
    if n < 1e-9:
        raise ValueError('quaternion has zero norm')
    x, y, z, w = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@dataclass(frozen=True, eq=False)
class PinholeCamera:
    """왜곡 없는 핀홀 카메라. 좌표는 로봇 베이스(`panda_link0`) 기준이다.

    `rotation` 은 카메라 → 베이스 회전이며 카메라 축은 **OpenCV 광학 규약**(x 오른쪽 · y 아래 ·
    z 앞)이다. `position` 은 베이스 기준 카메라 원점이다.
    """

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    rotation: np.ndarray
    position: np.ndarray
    source: str = ''

    def project(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """베이스 기준 점 `[N, 3]` → 픽셀 `[N, 2]` 과 깊이 `[N]` (카메라 z, m).

        깊이가 0 이하인 점(카메라 뒤)의 픽셀은 `NaN` 이다.
        """
        pts = np.atleast_2d(np.asarray(points, dtype=float))
        cam = (pts - self.position) @ self.rotation
        depth = cam[:, 2]
        uv = np.full((len(pts), 2), np.nan)
        front = depth > 1e-9
        uv[front, 0] = self.fx * cam[front, 0] / depth[front] + self.cx
        uv[front, 1] = self.fy * cam[front, 1] / depth[front] + self.cy
        return uv, depth


def camera_from_isaac_scene(path: str) -> PinholeCamera:
    """`isaac_scene.json` 의 `camera` 블록으로 카메라를 만든다.

    - 위치 · 자세는 world 기준이고 자세는 USD 카메라 규약(시선 −z · 위 +y)이다. OpenCV 규약으로
      바꾸려면 y · z 축을 뒤집는다.
    - **world 와 `panda_link0` 가 같다고 둔다** — 장면 스크립트가 로봇을 원점에 놓는다.
    - 초점거리(px)는 Isaac `camera_info` 와 같은 식이다: `fx = width * focal / h_aperture`,
      그리고 Isaac 이 `fy` 를 `fx` 로 덮어쓰므로 `fy = fx`. 주점은 화면 중심이다.
    """
    with open(path, encoding='utf-8') as f:
        spec = json.load(f).get('camera')
    if not isinstance(spec, dict):
        raise ValueError(f'{path}: no "camera" block')
    width, height = (int(v) for v in spec['resolution'])
    h_aperture = float(spec.get('horizontal_aperture', ISAAC_DEFAULT_H_APERTURE))
    fx = width * float(spec['focal_length']) / h_aperture
    usd_to_cv = np.diag([1.0, -1.0, -1.0])
    rotation = quat_to_matrix(spec['orientation']) @ usd_to_cv
    return PinholeCamera(width=width, height=height, fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0,
                         rotation=rotation, position=np.asarray(spec['position'], dtype=float),
                         source=f'{path} (camera {spec.get("name", "?")})')


def camera_from_file(path: str) -> PinholeCamera:
    """일반 카메라 파일(YAML)로 카메라를 만든다.

    키: `width` · `height` · `fx` · `fy` · `cx` · `cy` · `position`([x, y, z], 베이스 기준 m) ·
    `orientation`([x, y, z, w], 카메라 → 베이스) · `axes`(`opencv` 만 받는다). 모르는 키는 거부한다
    — 오타가 조용히 기본값이 되면 투영이 그럴듯하게 틀린다.
    """
    import yaml

    with open(path, encoding='utf-8') as f:
        spec = yaml.safe_load(f)
    if not isinstance(spec, dict):
        raise ValueError(f'{path}: camera file must be a mapping')
    unknown = set(spec) - _CAMERA_FILE_KEYS
    if unknown:
        raise ValueError(f'{path}: unknown key(s): {sorted(unknown)}')
    axes = spec.get('axes', 'opencv')
    if axes != 'opencv':
        raise ValueError(f"{path}: axes must be 'opencv', got {axes!r}")
    missing = [k for k in ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'position', 'orientation')
               if k not in spec]
    if missing:
        raise ValueError(f'{path}: missing key(s): {missing}')
    position = np.asarray(spec['position'], dtype=float)
    if position.shape != (3,):
        raise ValueError(f'{path}: position must be [x, y, z]')
    return PinholeCamera(width=int(spec['width']), height=int(spec['height']),
                         fx=float(spec['fx']), fy=float(spec['fy']),
                         cx=float(spec['cx']), cy=float(spec['cy']),
                         rotation=quat_to_matrix(spec['orientation']), position=position,
                         source=str(path))


def load_camera(path: str) -> PinholeCamera:
    """확장자로 고른다 — `.json` 은 `isaac_scene.json` 형식, 그 밖은 일반 카메라 파일."""
    if Path(path).suffix.lower() == '.json':
        return camera_from_isaac_scene(path)
    return camera_from_file(path)


def object_points(obj: dict) -> np.ndarray:
    """물체 하나의 기준점 `[K, 3]` — 중심, 그리고 크기를 알면 외곽 상자 꼭짓점 8개.

    `dimensions` 순서는 `shape_msgs/SolidPrimitive` 규약이다(`cylinder` · `cone` 은 **높이, 반지름**).
    `mesh` 처럼 크기가 없으면 중심 하나만 쓴다 — 그 물체는 `partial` 판정이 나오지 않는다.
    """
    center = np.asarray(obj.get('position') or (0.0, 0.0, 0.0), dtype=float)
    dims = [float(v) for v in (obj.get('dimensions') or ())]
    kind = str(obj.get('type', '')).lower()
    half: Optional[tuple[float, float, float]] = None
    if kind == 'box' and len(dims) >= 3:
        half = (dims[0] / 2, dims[1] / 2, dims[2] / 2)
    elif kind in ('cylinder', 'cone') and len(dims) >= 2:
        half = (dims[1], dims[1], dims[0] / 2)
    elif kind == 'sphere' and len(dims) >= 1:
        half = (dims[0], dims[0], dims[0])
    if half is None:
        return center[None, :]
    corners = np.array([[sx * half[0], sy * half[1], sz * half[2]]
                        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    rot = quat_to_matrix(obj.get('orientation') or (0.0, 0.0, 0.0, 1.0))
    return np.vstack([center[None, :], center + corners @ rot.T])


def classify(camera: PinholeCamera, points: np.ndarray, *, margin_px: float = 0.0) -> str:
    """기준점이 화면에 얼마나 들어오는가. `margin_px` 만큼 가장자리를 안쪽으로 좁혀 본다."""
    uv, depth = camera.project(points)
    inside = ((depth > 0) & (uv[:, 0] >= margin_px) & (uv[:, 0] <= camera.width - 1 - margin_px)
              & (uv[:, 1] >= margin_px) & (uv[:, 1] <= camera.height - 1 - margin_px))
    if inside.all():
        return IN
    if inside.any():
        return PARTIAL
    return OUT


class SceneTrack:
    """한 토픽의 스냅샷 시계열. `at(t)` 는 t 이전의 마지막 스냅샷이다.

    t 이전 스냅샷이 없으면 첫 스냅샷을 쓴다 — 에피소드 첫 프레임이 첫 scene 메시지보다 조금
    앞서는 것은 흔하고(발행 주기 0.1~0.5 s), 그 사이 물체는 움직이지 않는다.
    """

    def __init__(self, snapshots: Iterable[tuple[int, list]]):
        pairs = sorted(snapshots, key=lambda p: p[0])
        self._stamps = [p[0] for p in pairs]
        self._objects = [p[1] for p in pairs]

    def __len__(self) -> int:
        return len(self._stamps)

    def names(self) -> list[str]:
        """한 번이라도 나온 물체 이름 (처음 나온 순서)."""
        seen: dict[str, None] = {}
        for objs in self._objects:
            for o in objs:
                seen.setdefault(str(o.get('name', '')), None)
        return list(seen)

    def at(self, stamp_ns: int) -> list:
        if not self._stamps:
            return []
        i = bisect.bisect_right(self._stamps, stamp_ns) - 1
        return self._objects[max(i, 0)]


@dataclass
class ObjectCoverage:
    """물체 하나의 에피소드 통계."""

    topic: str
    name: str
    counts: dict[str, int] = field(default_factory=lambda: {s: 0 for s in STATES})
    #: `in` 이 아닌 프레임이 가장 길게 이어진 구간(초, 프레임 timestamp 기준).
    longest_gap_sec: float = 0.0
    states: list[str] = field(default_factory=list)

    @property
    def frames(self) -> int:
        return sum(self.counts.values())

    def ratio(self, state: str) -> float:
        return self.counts[state] / self.frames if self.frames else 0.0

    def as_dict(self) -> dict:
        return {'topic': self.topic, 'name': self.name, 'frames': self.frames,
                'counts': dict(self.counts),
                'ratio': {s: round(self.ratio(s), 4) for s in STATES},
                'longest_gap_sec': round(self.longest_gap_sec, 3)}


def evaluate(camera: PinholeCamera, frame_stamps_ns: Sequence[int],
             tracks: dict[str, SceneTrack], *, margin_px: float = 0.0) -> list[ObjectCoverage]:
    """프레임마다 모든 물체를 판정해 물체별 통계를 낸다. 결과 순서는 토픽 → 이름이다."""
    results: list[ObjectCoverage] = []
    for topic, track in tracks.items():
        for name in track.names():
            cov = ObjectCoverage(topic=topic, name=name)
            gap_start: Optional[int] = None
            for stamp in frame_stamps_ns:
                obj = next((o for o in track.at(stamp) if str(o.get('name', '')) == name), None)
                state = MISSING if obj is None else classify(camera, object_points(obj),
                                                             margin_px=margin_px)
                cov.counts[state] += 1
                cov.states.append(state)
                if state == IN:
                    gap_start = None
                    continue
                if gap_start is None:
                    gap_start = stamp
                cov.longest_gap_sec = max(cov.longest_gap_sec, (stamp - gap_start) / 1e9)
            results.append(cov)
    return results


# ---------------------------------------------------------------- DB


@dataclass(frozen=True)
class EpisodeVideo:
    """에피소드의 카메라 영상 한 벌과 프레임 timestamp."""

    topic: str
    mp4_path: str
    width: int
    height: int
    frame_index: tuple[int, ...]
    stamp_ns: tuple[int, ...]


def camera_topics(conn: Any, episode_id: int) -> list[str]:
    """그 에피소드에 영상이 있는 카메라 토픽 목록."""
    with conn.cursor() as cur:
        cur.execute('SELECT t.topic_name FROM image_streams i JOIN topics t ON t.id = i.topic_id '
                    'WHERE i.episode_id = %s ORDER BY t.topic_name', (episode_id,))
        return [r[0] for r in cur.fetchall()]


def load_video(conn: Any, episode_id: int, topic: str) -> EpisodeVideo:
    """`image_streams` · `image_frames` 에서 영상 경로와 프레임 timestamp를 읽는다."""
    with conn.cursor() as cur:
        cur.execute('SELECT i.mp4_path, i.width, i.height FROM image_streams i '
                    'JOIN topics t ON t.id = i.topic_id WHERE i.episode_id = %s AND t.topic_name = %s',
                    (episode_id, topic))
        row = cur.fetchone()
        if row is None:
            raise LookupError(f'episode {episode_id}: no video for {topic}')
        cur.execute('SELECT f.frame_index, f.stamp_sec, f.stamp_nanosec FROM image_frames f '
                    'JOIN topics t ON t.id = f.topic_id WHERE f.episode_id = %s AND t.topic_name = %s '
                    'ORDER BY f.frame_index', (episode_id, topic))
        frames = cur.fetchall()
    return EpisodeVideo(topic=topic, mp4_path=row[0], width=int(row[1]), height=int(row[2]),
                        frame_index=tuple(int(r[0]) for r in frames),
                        stamp_ns=tuple(int(r[1]) * 1_000_000_000 + int(r[2]) for r in frames))


def load_scene_tracks(conn: Any, episode_id: int,
                      topics: Sequence[str] = SCENE_TOPICS) -> dict[str, SceneTrack]:
    """토픽별 스냅샷 시계열. 행이 없는 토픽은 결과에서 빠진다(펑션베이 밖의 `/scene/fixtures`)."""
    tracks: dict[str, SceneTrack] = {}
    with conn.cursor() as cur:
        for topic in topics:
            cur.execute('SELECT s.stamp_sec, s.stamp_nanosec, s.objects FROM scene_objects s '
                        'JOIN topics t ON t.id = s.topic_id WHERE s.episode_id = %s AND t.topic_name = %s',
                        (episode_id, topic))
            rows = cur.fetchall()
            if rows:
                tracks[topic] = SceneTrack(
                    (int(sec) * 1_000_000_000 + int(nsec), objs if isinstance(objs, list) else json.loads(objs))
                    for sec, nsec, objs in rows)
    return tracks


# ---------------------------------------------------------------- 그리기

#: 판정별 색 (BGR).
_COLORS = {IN: (80, 200, 80), PARTIAL: (0, 200, 255), OUT: (60, 60, 230), MISSING: (160, 160, 160)}


def draw_overlay(bgr: np.ndarray, camera: PinholeCamera, objects: Sequence[tuple[dict, str]]) -> np.ndarray:
    """프레임에 물체 투영을 그린다 — 외곽 상자의 볼록 껍질 · 중심점 · `이름 (판정)`.

    가림 판정은 이 이미지를 사람이 보고 한다. 입력 배열은 고치지 않는다.
    """
    import cv2

    img = bgr.copy()
    for obj, state in objects:
        color = _COLORS.get(state, (255, 255, 255))
        uv, depth = camera.project(object_points(obj))
        ok = depth > 0
        if not ok.any():
            continue
        pts = uv[ok]
        if len(pts) >= 3:
            hull = cv2.convexHull(np.round(pts).astype(np.int32))
            cv2.polylines(img, [hull], True, color, 2)
        c = uv[0] if ok[0] else pts.mean(axis=0)
        center = (int(round(c[0])), int(round(c[1])))
        cv2.circle(img, center, 4, color, -1)
        # 중심이 화면 밖이어도 이름은 읽히게 글자 자리를 화면 안으로 당긴다.
        h, w = img.shape[:2]
        label = (min(max(center[0] + 6, 4), w - 160), min(max(center[1] - 6, 16), h - 6))
        cv2.putText(img, f'{obj.get("name", "?")} ({state})', label,
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return img


__all__ = ['FIXTURES_TOPIC', 'IN', 'MISSING', 'OBJECTS_TOPIC', 'OUT', 'PARTIAL', 'SCENE_TOPICS',
           'STATES', 'EpisodeVideo', 'ObjectCoverage', 'PinholeCamera', 'SceneTrack',
           'camera_from_file', 'camera_from_isaac_scene', 'camera_topics', 'classify',
           'draw_overlay', 'evaluate', 'load_camera', 'load_scene_tracks', 'load_video',
           'object_points', 'quat_to_matrix']
