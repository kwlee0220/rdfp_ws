"""LeRobot v3 export — **교환용 파생물**이다. 학습 정본은 그대로 RDFP NPZ 다.

설계: `docs/collect/데이터셋_관리_GUI_설계안.md` §6.5 와 결정_기록 28 의 예외 항목.

LeRobot 로더는 프레임이 **고정 fps 격자**에 있다고 전제한다. 우리 frame clock 은 실제 카메라
stamp 라(펑션베이 9.54~9.60 Hz) 그대로 넣을 수 없어, 사용자가 고른 fps 격자 `t_i = t_0 + i/fps`
위에서 **다시 샘플링한다**:

* 영상 — `t_i` 이하의 가장 가까운 프레임(인과적). 그 시차가 `max_skew_sec` 를 넘으면 공백을
  메우지 않고 **그 에피소드를 제외한다**(`manifest.json` 의 `excluded`, 사유 `image_gap`) —
  다른 에피소드는 계속 내보낸다. 같은 프레임을 반복해 쓴 수와 최대 시차를 기록한다.
* 관측 — `qpos(t_i)` (팔 관절 선형 보간 + 그리퍼 폭 최근접 — NPZ 와 같은 함수).
* 행동 — `a(t_i)` = 레이블 함수를 격자 timestamp에서 평가한 값 + 그리퍼 one-hot. **NPZ 의 미리 계산한
  chunk 를 펴서 쓰지 않는다** — chunk 는 로더가 `delta_timestamps` 로 이어 붙인다.

그래서 NPZ 와 수치가 같지 않다. 무엇을 어떻게 바꿨는지는 `manifest.json` 에 남긴다.

**공식 `lerobot` writer 를 쓴다** — `lerobot==0.4.4` 가 `codebase_version: v3.0` 을 쓰고 다시 읽힌다는
것을 `rdfp-train` venv 에서 확인했다 (2026-11-23). ROS 파이썬에는 없으므로 **lazy import** 하고,
그 환경(`lerobot` + `psycopg`)에서 `python -m rdfp.dataset.export_cmd --format lerobot_v3` 로 돌린다.

영상은 **PyAV 로 앞으로만 디코드한다** — 격자 프레임 번호가 단조 증가라 탐색이 필요 없다
(`cv2.CAP_PROP_POS_FRAMES` 는 매번 디코더를 비워 4.8배 느리다 — CLAUDE.md).
"""

from __future__ import annotations

from typing import Any, Iterator, Optional, Sequence

import bisect
import importlib.metadata
import math
import os
import tempfile

import numpy as np

from .dataset_meta import episode_backend
from .frame_clock import FrameClock, load_frame_clock
from .observation import (GRIPPER_SYMBOLS, load_gripper_commands, load_gripper_width,
                          load_joint_series, qpos)
from .perturbation_mask import UnsupportedPerturbation
from .perturbation_mask import parse as parse_perturbation
from .stall_mask import find_stalls
from .writer import (DEFAULT_COMMAND_TOPIC, DEFAULT_JOINT_TOPIC, EXCLUDE_ASSUMED_FULL_DURATION,
                     EXCLUDE_MIXED_COMMAND_SOURCES, EXCLUDE_NO_USABLE_OPERATION,
                     LABEL_COMMAND, LABEL_PLAN,
                     MEDIA_ROOT_DATASET, ExportError, _build_label, _session_metadata,
                     dataset_arm_joints,
                     default_arm_joints, resolve_media, staged_output,
                     trajectory_joint_names, write_manifest)

NS = 1_000_000_000

#: 바로잡기 시연 에피소드 — 이 형식은 chunk 원소 마스크가 없어 섭동 연산을 가릴 수 없다.
EXCLUDE_PERTURBATION_FORMAT = 'perturbation_unsupported_by_format'
#: 실행 중 멈춤으로 레이블이 앞선 구간이 있다 — 가릴 원소 마스크 자리가 없어 뺀다(:mod:`.stall_mask`).
EXCLUDE_STALL_FORMAT = 'execution_stall_unsupported_by_format'


class ImageGapError(ExportError):
    """격자 timestamp와 고른 프레임의 시차가 `max_skew_sec` 를 넘었다 — 그 에피소드만 제외할 사유다.

    프레임 타임스탬프가 비었거나 증가하지 않는 것(데이터 손상)과 구분하려고 따로 둔다.
    """

    def __init__(self, skew_sec: float, at_sec: float) -> None:
        super().__init__(f'video gap exceeds max_skew_sec: {skew_sec:.3f} s at '
                         f'{at_sec:.3f} s into the episode')
        self.skew_sec = skew_sec
        self.at_sec = at_sec


#: `observation.images.<key>` 의 key. 카메라 하나를 쓴다 (NPZ 와 같은 frame clock 카메라).
CAMERA_KEY = 'observation.images.camera'


def grid_frames(clock: FrameClock, fps: int, max_skew_sec: float) -> Iterator[tuple]:
    """격자 timestamp마다 `(stamp_ns, frame_index, skew_sec)` — 인과적 최근 프레임.

    Raises:
        ExportError: 프레임 타임스탬프가 비었거나 증가하지 않을 때.
        ImageGapError: 시차가 허용을 넘을 때 (`ExportError` 의 하위 클래스).
    """
    stamps = [f.stamp_ns for f in clock.frames]
    if not stamps or any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ExportError('camera stamps are empty or not strictly increasing')
    start = max(clock.episode_start_ns, stamps[0])
    end = min(clock.episode_end_ns, stamps[-1] + 1)
    count = math.ceil((end - start) * fps / NS)
    for i in range(count):
        stamp = start + (i * NS) // fps
        if stamp >= end:
            break
        idx = bisect.bisect_right(stamps, stamp) - 1
        skew = (stamp - stamps[idx]) / NS
        if skew > max_skew_sec:
            raise ImageGapError(skew, (stamp - start) / NS)
        yield stamp, clock.frames[idx].index, skew


class _ForwardDecoder:
    """mp4 를 앞으로만 디코드하며 요청한 프레임 번호의 RGB 배열을 준다 (같은 번호 반복 허용)."""

    def __init__(self, path: str) -> None:
        import av

        self._container = av.open(path)
        self._frames = self._container.decode(video=0)
        self._index = -1
        self._current: Optional[np.ndarray] = None

    def get(self, index: int) -> np.ndarray:
        if index < self._index:
            raise ExportError(f'frame index went backwards: {index} < {self._index}')
        while self._index < index:
            try:
                frame = next(self._frames)
            except StopIteration as exc:
                raise ExportError(f'video ended before frame {index}') from exc
            self._index += 1
            if self._index == index:
                self._current = frame.to_ndarray(format='rgb24')
        assert self._current is not None
        return self._current

    def close(self) -> None:
        self._container.close()


def _lerobot():
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError as exc:
        raise ExportError(
            'LeRobot v3 export needs `lerobot==0.4.4` (+ psycopg) in this Python; run it from '
            'the rdfp-train environment: python -m rdfp.dataset.export_cmd --format lerobot_v3 '
            '(see docs/learning/LeRobot_형식_데이터셋_만들기.md §6.1)') from exc
    return LeRobotDataset


def export_lerobot_v3(conn: Any, episode_ids: Sequence[int], *, out_dir: str, fps: int,
                      max_skew_sec: float = 0.2, label: str = LABEL_PLAN,
                      camera_topic: str = '', joint_topic: str = DEFAULT_JOINT_TOPIC,
                      command_topic: str = DEFAULT_COMMAND_TOPIC,
                      media_roots: Sequence[str] = (), repo_id: str = 'local/rdfp',
                      skip_untrustworthy: bool = True, media_filter: Optional[Any] = None,
                      selection: Optional[dict] = None) -> dict:
    """에피소드들을 LeRobot v3 데이터셋으로 쓴다 (원자적 게시 · 재읽기 검증).

    `media_filter`(예: :class:`~.sim2real.FloorMedia`)를 주면 에피소드 mp4 를 변환한 사본을
    **트리 밖** 임시 디렉터리에 만들고 거기서 프레임을 디코드한다 — 사본은 그 에피소드를 다 쓰면
    지운다. 격자에 쓰이지 않는 프레임까지 변환하지만, 그래야 npz 와 같은 함수 · 같은 시드로
    같은 프레임이 같은 값이 된다. `manifest.sim2real` 에 변환 내용이 남는다.

    Returns:
        요약 — `kept` · `excluded` · `frames` · 에피소드별 대응(`episodes`).
    """
    ids = list(episode_ids)
    if not ids:
        raise ExportError('no episodes to export')
    if not 1 <= int(fps) <= 120:
        raise ExportError(f'fps must be 1..120, got {fps}')
    if not (math.isfinite(max_skew_sec) and max_skew_sec > 0):
        raise ExportError('max_skew_sec must be > 0')
    LeRobotDataset = _lerobot()

    first = load_frame_clock(conn, ids[0], topic=camera_topic or None)
    camera = camera_topic or first.stream.topic
    arm = dataset_arm_joints(conn, ids, label=label, command_topic=command_topic)
    backend = episode_backend(conn, ids[0])
    # 폭을 **하나도** 모르는 데이터셋이면 상태에서 그리퍼 차원을 뺀다(결정 O-7, 펑션베이). 일부만
    # NaN 이면 그대로 두어 아래 유한값 검사가 멈춘다 — 차원이 에피소드마다 달라지면 안 된다.
    with_width = gripper_width_known(conn, ids)
    state_names = [*arm, 'gripper_width_m'] if with_width else list(arm)

    kept: list = []
    excluded: list = []
    mapping: list = []
    # 변환본(무손실이면 에피소드당 수백 MB)은 /tmp 가 아니라 출력과 같은 파일시스템에 둔다.
    scratch_parent = os.path.dirname(os.path.abspath(out_dir))
    with staged_output(out_dir) as staging, \
            tempfile.TemporaryDirectory(prefix='.rdfp-sim2real-', dir=scratch_parent) as scratch:
        root = f'{staging}/dataset'   # LeRobotDataset.create 는 없는 디렉터리를 요구한다
        dataset = None
        for ep_id in ids:
            clock = load_frame_clock(conn, ep_id, topic=camera)
            # R1 이 없는 에피소드는 관절 순서를 대조할 것이 없다 — servo 설정값만 있으면 그 순서로
            # 재배열되고(이름이 빠지면 적재 검사가 올린다), 둘 다 없으면 아래에서 연산 0건으로 걸러진다.
            names = (trajectory_joint_names(conn, ep_id) if label == LABEL_PLAN
                     else default_arm_joints(conn, ep_id, label=label,
                                             command_topic=command_topic))
            if names and names != arm:
                raise ExportError(f'episode {ep_id}: arm joints {names} differ from {arm}')
            if label == LABEL_COMMAND and episode_backend(conn, ep_id) != backend:
                raise ExportError('joint_command label: do not mix backends')
            joints = load_joint_series(conn, ep_id, joint_topic, joint_names=arm)
            built = _build_label(conn, ep_id, clock, joints, label=label, arm_joints=arm,
                                 command_topic=command_topic)
            label_fn = built.fn
            if built.usable_operations == 0 and skip_untrustworthy:
                # 레이블이 내내 시작 자세다 — "아무것도 하지 말라"를 정상처럼 가르친다.
                excluded.append({'episode_id': ep_id, 'reason': EXCLUDE_NO_USABLE_OPERATION})
                continue
            if built.cross_source_overlap and skip_untrustworthy:
                # 트윈 연산과 servo 가 같은 시간에 팔을 몰았다 — 레이블이 실제 반영을 보장 못 한다.
                excluded.append({'episode_id': ep_id, 'reason': EXCLUDE_MIXED_COMMAND_SOURCES,
                                 'count': built.cross_source_overlap})
                continue
            # **바로잡기 시연은 이 형식으로 낼 수 없다** — LeRobot v3 는 프레임마다 행동 하나를
            # 저장하고 chunk 원소 단위 마스크가 없어, 섭동 연산(P)의 목표를 가릴 방법이 없다.
            # 그대로 넣으면 정책이 "빗나간 곳으로 가라"를 배운다. `skip_untrustworthy` 와 무관하게
            # 뺀다(docs/learning/바로잡기_시연_수집_설계.md §4).
            try:
                perturbation = parse_perturbation(_session_metadata(conn, ep_id))
            except UnsupportedPerturbation as exc:
                raise ExportError(f'episode {ep_id}: {exc}') from exc
            if perturbation is not None and (perturbation.masked_operations
                                             or not perturbation.complete):
                excluded.append({'episode_id': ep_id, 'reason': EXCLUDE_PERTURBATION_FORMAT,
                                 'count': len(perturbation.masked_operations)})
                continue
            # **실행 중 멈춤도 같은 이유로 뺀다** — 멈춤 이후 레이블이 실제보다 앞서는데 가릴 자리가 없다.
            stalls = find_stalls(built.operations, [frame.t for frame in clock.frames])
            if stalls:
                excluded.append({'episode_id': ep_id, 'reason': EXCLUDE_STALL_FORMAT,
                                 'count': len(stalls)})
                continue
            if built.assumed_full_duration and skip_untrustworthy:
                excluded.append({'episode_id': ep_id, 'reason': EXCLUDE_ASSUMED_FULL_DURATION,
                                 'count': built.assumed_full_duration})
                continue
            # 격자를 **프레임을 쓰기 전에** 다 계산한다 — 시차 초과를 도중에 알면 이미 넣은
            # 행을 되돌릴 수 없다. 넘으면 이 에피소드만 빼고 다음으로 간다.
            try:
                grid = list(grid_frames(clock, int(fps), max_skew_sec))
            except ImageGapError as exc:
                excluded.append({'episode_id': ep_id, 'reason': 'image_gap',
                                 'skew_sec': round(exc.skew_sec, 6),
                                 'at_sec': round(exc.at_sec, 6)})
                continue
            widths = load_gripper_width(conn, ep_id)
            grip = load_gripper_commands(conn, ep_id)
            if dataset is None:
                dataset = LeRobotDataset.create(
                    repo_id, fps=int(fps), root=root, robot_type='panda', use_videos=True,
                    features={
                        'observation.state': {'dtype': 'float32', 'shape': (len(state_names),),
                                              'names': state_names},
                        'action': {'dtype': 'float32', 'shape': (len(arm) + 3,),
                                   'names': [*arm, *GRIPPER_SYMBOLS]},
                        CAMERA_KEY: {'dtype': 'video',
                                     'shape': (clock.stream.height, clock.stream.width, 3),
                                     'names': ['height', 'width', 'channels']}})
            task = _task_label(conn, ep_id)
            video = resolve_media(clock.stream.mp4_path, media_roots)
            if media_filter is not None:
                converted = os.path.join(scratch, f'{ep_id}.mp4')
                media_filter.apply(video, converted, ep_id)
                video = converted
            decoder = _ForwardDecoder(video)
            first_index = dataset.meta.total_frames
            count, repeats, max_skew, previous, origin = 0, 0, 0.0, None, None
            try:
                for stamp, frame_index, skew in grid:
                    t = stamp / NS
                    sample = qpos(joints, widths, t)
                    state = np.asarray(sample if with_width else sample[:-1], dtype=np.float32)
                    action = np.asarray((*label_fn.at(t), *grip.one_hot(t)), dtype=np.float32)
                    if not (np.isfinite(state).all() and np.isfinite(action).all()):
                        raise ExportError(f'episode {ep_id}: non-finite state/action at '
                                          f't={t:.3f}')
                    dataset.add_frame({'observation.state': state, 'action': action,
                                       CAMERA_KEY: decoder.get(frame_index), 'task': task})
                    origin = stamp if origin is None else origin
                    repeats += int(previous == frame_index)
                    previous = frame_index
                    count += 1
                    max_skew = max(max_skew, skew)
            finally:
                decoder.close()
                if media_filter is not None and os.path.exists(video):
                    os.remove(video)   # 변환본은 에피소드마다 지운다 — 디스크에 한 편만 남는다
            if not count:
                raise ExportError(f'episode {ep_id}: no frames on the {fps} fps grid')
            dataset.save_episode()
            kept.append(ep_id)
            mapping.append({'source_episode_id': ep_id,
                            'episode_index': dataset.meta.total_episodes - 1,
                            'first_index': first_index, 'frames': count, 'origin_ns': origin,
                            'repeated_frames': repeats, 'max_image_skew_sec': max_skew})
        if dataset is None:
            raise ExportError(f'nothing to export after quality checks: {excluded}')
        dataset.finalize()
        # 다시 연다 — 쓰는 것과 읽히는 것은 별개다 (공식 loader 로 첫 · 끝 샘플을 꺼내 본다).
        loaded = LeRobotDataset(repo_id, root=root, video_backend='pyav')
        if len(loaded) != sum(m['frames'] for m in mapping):
            raise ExportError('LeRobot reload: frame count mismatch')
        for m in mapping:
            loaded[m['first_index']]
            loaded[m['first_index'] + m['frames'] - 1]
        write_manifest(staging, fmt='lerobot_v3', media_root=MEDIA_ROOT_DATASET,
                       requested=ids, kept=kept, excluded=excluded, extra={
                           'lerobot_version': importlib.metadata.version('lerobot'),
                           'dataset_dir': 'dataset', 'fps': int(fps),
                           'max_skew_sec': max_skew_sec, 'label': label,
                           'camera_topic': camera, 'arm_joints': list(arm),
                           'state_names': state_names,
                           **({} if with_width else {'state_notes': [
                               'gripper_width_m omitted: no exported episode has a finite '
                               'gripper width (the gripper node reports NaN = unknown)']}),
                           'gripper_symbols': list(GRIPPER_SYMBOLS),
                           'action_meaning': 'a(t) on the fps grid; chunks are built by the '
                                             'loader (delta_timestamps), not precomputed',
                           'resampling': 'video: latest frame at or before t (causal); '
                                         'state: qpos(t) linear joints'
                                         + (' + nearest gripper width' if with_width else ''),
                           'episodes': mapping,
                           **({'sim2real': media_filter.describe()} if media_filter is not None else {}),
                           **({'selection': selection} if selection else {})})
    return {'output': out_dir, 'kept': kept, 'excluded': excluded,
            'frames': sum(m['frames'] for m in mapping)}


def gripper_width_known(conn: Any, episode_ids: Sequence[int]) -> bool:
    """에피소드들 중 유한한 그리퍼 폭이 **하나라도** 있는가.

    펑션베이 2F-85 노드는 폭을 늘 `NaN`(모른다)으로 낸다 — 링키지 제원이 없어서다. LeRobot 은
    유한값만 받으므로 그 데이터셋은 상태에서 폭 차원을 빼야 쓸 수 있다. PostgreSQL 은 `NaN` 을
    자신과 같다고 보므로 `width = width` 로는 못 거른다 — `'NaN'` 과 직접 비교한다.
    """
    with conn.cursor() as cur:
        cur.execute("SELECT EXISTS (SELECT 1 FROM gripper_states WHERE episode_id = ANY(%s) "
                    "AND width IS NOT NULL AND width <> 'NaN'::float8 "
                    "AND width <> 'Infinity'::float8 AND width <> '-Infinity'::float8)",
                    (list(episode_ids),))
        return bool(cur.fetchone()[0])


def _task_label(conn: Any, episode_id: int) -> str:
    with conn.cursor() as cur:
        cur.execute('SELECT task_label FROM sessions WHERE id = %s', (episode_id,))
        row = cur.fetchone()
    return (row[0] if row else None) or 'unspecified'


__all__ = ['CAMERA_KEY', 'ImageGapError', 'export_lerobot_v3', 'gripper_width_known', 'grid_frames']
