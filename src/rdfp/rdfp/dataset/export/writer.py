"""저장 형식 (E7) — 학습기가 읽을 파일로 내보낸다.

저장 형식 스키마는 [저장_형식.md §4](../../../../../docs/learning/저장_형식.md#4-저장-형식-스키마) 이다.

```
<dataset_root>/
├── metadata.json                 ← DatasetMetadata.to_dict() (E6)
├── episodes.jsonl                ← 에피소드 한 줄씩
└── episodes/<episode_id>.npz     ← 숫자
```

**영상은 이 트리에 복사하지 않는다** — `episodes.jsonl` 의 `mp4` 가 레코더 출력을
가리킨다. 경로는 `recordings_dir` 기준 **상대**다: 절대 경로로 적으면 학습 기계로
트리를 옮기는 순간 깨지는데, 학습은 수집 기계가 아닌 곳에서 도는 것이 정상이다.

**chunk 는 미리 계산해 저장한다**(설계 §3.3). frame clock 이 고정 격자가 아니라 실제
카메라 stamp 라(펑션베이 실측 9.54~9.60 Hz) 로더가 행을 이어 붙여 chunk 를 만들면
레이블이 조금씩 밀리는데, **틀린 양이 작아서 에러가 아니라 "학습이 잘 안 된다"로만
나타난다.** `plan(τ)` 는 시간의 함수라 τ_j 를 그대로 평가하면 그 문제가 사라진다.

**정규화는 걸지 않는다**(설계 §6.4). 통계만 `metadata.json` 에 남기고 값은 원값이다 —
에피소드를 더해 통계가 바뀌어도 저장본을 다시 안 써도 되고, 원값이라야 사람이 읽는다.
"""

from __future__ import annotations

from typing import Any, Iterable, NamedTuple, Optional, Sequence

import dataclasses
import hashlib
import json
import os
import shutil
import uuid
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np

from .command_label import CommandLabel
from .dataset_meta import ExportSpec, RunningStats, build_metadata, episode_backend
from .frame_clock import (FrameClock, FrameClockError, available_clock_topics, load_frame_clock,
                          pair_frames)
from .motion_label import SOURCE_SERVO, SOURCE_TWIN, PlanLabel, load_operations
from .observation import (GRIPPER_SYMBOLS, JointSeries, load_gripper_commands,
                          load_gripper_width, load_joint_series, qpos)
from .perturbation_mask import MASK_RULE, UnsupportedPerturbation, mask_episode
from .perturbation_mask import parse as parse_perturbation
from .stall_mask import MASK_RULE as STALL_MASK_RULE
from .stall_mask import find_stalls, mask_stalls
from .still_trim import StillTrim, plan_trim
from .servo_stream import SERVO_SETPOINT_TOPIC, load_servo_operations, servo_joint_names

#: 레이블 종류. `ExportSpec.label` 에 그대로 들어간다.
LABEL_PLAN = 'joint_plan'
LABEL_COMMAND = 'joint_command'

#: 에피소드 기본 제외 사유 — `manifest.json` 의 `excluded[].reason` 에 남는다.
EXCLUDE_NO_USABLE_OPERATION = 'no_usable_operation'
EXCLUDE_MIXED_COMMAND_SOURCES = 'mixed_command_sources'
EXCLUDE_ASSUMED_FULL_DURATION = 'assumed_full_duration'
#: 바로잡기 시연 — 가릴 연산을 찾지 못했거나(`perturbation_unmatched`), 수집이 가릴 연산을
#: 빠짐없이 남겼다고 장담하지 못했다(`perturbation_incomplete`). 그대로 쓰면 섭동 동작이 학습된다.
EXCLUDE_PERTURBATION_UNMATCHED = 'perturbation_unmatched'
EXCLUDE_PERTURBATION_INCOMPLETE = 'perturbation_incomplete'
#: 추가 카메라(손목 등)에서 기준 프레임과 짝지을 프레임을 못 찾은 행이 있다 — 직전 프레임이 없거나
#: 시차가 허용치를 넘었다. 그 행의 손목 영상은 다른 순간이라 관측이 어긋난다.
EXCLUDE_EXTRA_CAMERA_UNPAIRED = 'extra_camera_unpaired'

#: 추가 카메라 짝짓기의 기본 허용 시차(초) — 10 Hz 에서 1.5 프레임. 같은 렌더 틱에서 나오는
#: Isaac 카메라는 0 이고, 한 프레임이 빠지면 직전 프레임(0.1 s)을 쓴다.
DEFAULT_MAX_EXTRA_LAG_SEC = 0.15

#: 관절-계획(경우 B)의 원천 토픽과, 관절-명령(경우 A)의 원천 토픽.
DEFAULT_JOINT_TOPIC = '/joint_states'
DEFAULT_COMMAND_TOPIC = '/target_joint_cmds'


class ExportError(RuntimeError):
    """내보내기를 계속할 수 없을 때."""


#: `manifest.json` 의 `media_root` 값. 학습 로더(`rdfp-train`)가 mp4 를 어디 기준으로 찾을지 정한다.
MEDIA_ROOT_RECORDINGS = 'recordings_dir'   # episodes.jsonl 의 mp4 는 recordings_dir 기준 (기본)
MEDIA_ROOT_DATASET = 'dataset'             # --copy-media — mp4 를 트리 안 videos/ 로 복사했다
MANIFEST_NAME = 'manifest.json'


# ----- 원자적 게시 ---------------------------------------------------------

@contextmanager
def staged_output(out_dir: str):
    """출력을 옆의 임시 디렉터리에 쓰고, 끝까지 성공했을 때만 `out_dir` 로 **이름을 바꿔** 게시한다.

    실패 · 취소된 export 가 완성본처럼 보이면 학습이 반쪽 데이터셋을 읽는다(2026-11-23 — 예전에는
    `out_dir` 에 바로 써서 중간에 죽으면 일부 `.npz` 만 남았다). **이미 내용이 있는 `out_dir` 는
    거부한다** — 덮어쓰면 이전 결과와 섞인다. 빈 디렉터리는 받는다.
    """
    final = os.path.abspath(out_dir)
    if os.path.isdir(final) and os.listdir(final):
        raise ExportError(f'output directory is not empty: {final} — choose a new path')
    if os.path.exists(final) and not os.path.isdir(final):
        raise ExportError(f'output path exists and is not a directory: {final}')
    parent = os.path.dirname(final)
    os.makedirs(parent, exist_ok=True)
    staging = os.path.join(parent, f'.{os.path.basename(final)}.partial-{uuid.uuid4().hex[:8]}')
    os.makedirs(staging)
    try:
        yield staging
        if os.path.isdir(final):
            os.rmdir(final)        # 비어 있음을 위에서 확인했다
        os.rename(staging, final)
    finally:
        if os.path.isdir(staging):
            shutil.rmtree(staging, ignore_errors=True)


def sha256_file(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as fp:
        for block in iter(lambda: fp.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def write_manifest(root: str, *, fmt: str, media_root: str, requested: Sequence[int],
                   kept: Sequence[int], excluded: Sequence[dict], extra: Optional[dict] = None
                   ) -> dict:
    """`manifest.json` — 무엇을 요청했고 무엇이 들어갔으며 어느 파일이 어떤 내용인가.

    파일별 sha256 이 있어 학습 기계로 옮긴 뒤 손상 · 누락을 확인할 수 있다.
    """
    files = {}
    for dirpath, _dirs, names in os.walk(root):
        for name in sorted(names):
            path = os.path.join(dirpath, name)
            files[os.path.relpath(path, root)] = sha256_file(path)
    manifest = {'version': 1, 'format': fmt,
                'created_at': datetime.now(timezone.utc).isoformat(),
                'media_root': media_root, 'requested_episodes': list(requested),
                'kept_episodes': list(kept), 'excluded': list(excluded),
                'files': dict(sorted(files.items()))}
    manifest.update(extra or {})
    with open(os.path.join(root, MANIFEST_NAME), 'w', encoding='utf-8') as fp:
        json.dump(manifest, fp, ensure_ascii=False, indent=2)
        fp.write('\n')
    return manifest


def resolve_media(mp4_path: str, roots: Sequence[str]) -> str:
    """`image_streams.mp4_path`(출력 루트 기준 상대)를 실제 파일로. 못 찾으면 `ExportError`."""
    if os.path.isabs(mp4_path):
        if os.path.isfile(mp4_path):
            return mp4_path
    else:
        for root in roots:
            candidate = os.path.join(root, mp4_path)
            if root and os.path.isfile(candidate):
                return candidate
    raise ExportError(f'mp4 not found: {mp4_path} (looked under {list(roots)})')


@dataclass(frozen=True)
class EpisodeExport:
    """`episodes.jsonl` 한 줄. **세 카운트가 이 줄의 존재 이유다.**

    `load_operations` 가 `LabelStats` 를 돌려주는 까닭이 "호출자가 그 에피소드를
    제외할 수 있게" 이므로, 파일에 안 남기면 그 값이 사라진다.
    """

    episode_id: int
    samples: int
    mp4: str
    #: 이벤트(R2)가 없어 **정상 종료로 가정한** 연산 수. 실제로는 잘렸을 수 있다.
    assumed_full_duration: int = 0
    #: 앞 연산이 끝나기 전에 시작한 연산 수. 팔 자원 락이 있으면 0 이어야 한다.
    overlapping: int = 0
    #: 궤적이 없어 시간축에서 뺀 연산 수. 짝이 없는 것이 **정상**이다(`failed`).
    skipped_failed: int = 0
    #: 레이블이 실제로 쓰는 연산 수(관절-계획). **0 이면 레이블이 내내 시작 자세다.**
    #: 관절-명령 레이블에는 연산이 없으므로 ``None`` 이다.
    usable_operations: Optional[int] = None
    #: 출처별 연산 수 — 트윈(R1) · servo 설정값 스트림. 관절-명령은 ``None`` 이다.
    twin_operations: Optional[int] = None
    servo_operations: Optional[int] = None
    #: 출처가 다른 연산이 겹친 수. 0 보다 크면 기본 제외다(`mixed_command_sources`).
    cross_source_overlap: int = 0
    #: `sessions.metadata` 를 **그대로** 통과시킨다 (설계 §6.1).
    metadata: dict = dataclasses.field(default_factory=dict)
    notes: tuple = ()
    #: 바로잡기 시연의 가림 요약(`perturbation_mask.MaskResult.to_dict`). metadata 에
    #: `perturbation` 이 없는 에피소드는 ``None`` 이다.
    perturbation_mask: Optional[dict] = None
    #: 수집 기록이 미완이다(`perturbation.complete` 가 False).
    perturbation_incomplete: bool = False
    #: 추가 카메라 영상 — `spec.extra_camera_topics` 순서. 경로 규칙은 `mp4` 와 같다.
    extra_mp4: tuple = ()
    #: 추가 카메라에서 짝을 못 지은 행 수(카메라 합). 0 보다 크면 기본 제외다.
    extra_camera_unpaired: int = 0
    #: 정지 구간 잘라내기 요약(`--trim-still`) — ``cuts`` · ``removed_sec`` · ``dropped_rows``.
    #: 잘라내지 않은 export 는 ``None`` 이다.
    still_trim: Optional[dict] = None
    #: 실행 중 멈춤 가림 요약(`stall_mask.StallMaskResult.to_dict`). 멈춘 연산이 없으면 ``None`` 이다.
    #: 제외 사유가 아니다 — 틀린 구간만 가리고 나머지는 쓴다.
    stall_mask: Optional[dict] = None

    @property
    def exclusion_reason(self) -> Optional[str]:
        """기본 제외 사유. 없으면 ``None``.

        * :data:`EXCLUDE_NO_USABLE_OPERATION` — 쓸 수 있는 연산이 하나도 없다. 레이블이
          에피소드 내내 시작 자세가 되어 "아무것도 하지 말라"를 정상처럼 가르친다
          (R1 도 servo 설정값 스트림도 없는 에피소드가 그렇다).
        * :data:`EXCLUDE_MIXED_COMMAND_SOURCES` — 트윈 연산과 servo 가 같은 시간에 팔을
          몰았다. "나중 연산이 이긴다"가 컨트롤러에 실제로 반영된 것을 보장하지 못한다.
        * :data:`EXCLUDE_ASSUMED_FULL_DURATION` — 이벤트가 없어 정상 종료로 **가정한**
          연산이 있다(설계 §6.1).

        `overlapping` 은 경고만 한다 — 값 자체는 나중 연산이 이긴다는 규칙으로
        정해지므로 레이블이 없는 것은 아니다.
        """
        if self.usable_operations == 0:
            return EXCLUDE_NO_USABLE_OPERATION
        if self.cross_source_overlap:
            return EXCLUDE_MIXED_COMMAND_SOURCES
        if self.assumed_full_duration:
            return EXCLUDE_ASSUMED_FULL_DURATION
        if self.perturbation_incomplete:
            return EXCLUDE_PERTURBATION_INCOMPLETE
        if self.perturbation_mask and self.perturbation_mask.get('unmatched'):
            return EXCLUDE_PERTURBATION_UNMATCHED
        if self.extra_camera_unpaired:
            return EXCLUDE_EXTRA_CAMERA_UNPAIRED
        return None

    @property
    def trustworthy(self) -> bool:
        """기본 제외 사유가 없는가 (:attr:`exclusion_reason`)."""
        return self.exclusion_reason is None

    def to_dict(self) -> dict:
        return {'episode_id': self.episode_id, 'samples': self.samples,
                'mp4': self.mp4,
                'assumed_full_duration': self.assumed_full_duration,
                'overlapping': self.overlapping,
                'skipped_failed': self.skipped_failed,
                'usable_operations': self.usable_operations,
                'twin_operations': self.twin_operations,
                'servo_operations': self.servo_operations,
                'cross_source_overlap': self.cross_source_overlap,
                'metadata': self.metadata, 'notes': list(self.notes),
                **({'perturbation_mask': self.perturbation_mask}
                   if self.perturbation_mask is not None else {}),
                # 카메라가 하나인 데이터셋의 줄 모양은 그대로 둔다.
                **({'extra_mp4': list(self.extra_mp4)} if self.extra_mp4 else {}),
                **({'extra_camera_unpaired': self.extra_camera_unpaired}
                   if self.extra_camera_unpaired else {}),
                **({'still_trim': self.still_trim} if self.still_trim is not None else {}),
                **({'stall_mask': self.stall_mask} if self.stall_mask is not None else {})}


@dataclass(frozen=True)
class EpisodeArrays:
    """한 에피소드의 `.npz` 내용. 모양은 설계 §6.2 다."""

    frame_index: Any     # [N] int32 — mp4 안의 프레임 번호
    t: Any               # [N] float64 — 프레임 timestamp(초)
    qpos: Any            # [N, n+1] float32 — 팔 관절 + 그리퍼 폭
    action_arm: Any      # [N, k, n] float32
    action_gripper: Any  # [N, k, 3] float32 one-hot
    is_pad: Any          # [N, k] bool
    #: [N, E] int32 — 추가 카메라 E 대의 mp4 프레임 번호(`spec.extra_camera_topics` 순서).
    #: 카메라가 하나면 ``None`` 이고 파일에 키가 없다.
    extra_frame_index: Any = None

    def save(self, path: str) -> None:
        extra = ({} if self.extra_frame_index is None
                 else {'extra_frame_index': self.extra_frame_index})
        np.savez(path, frame_index=self.frame_index, t=self.t, qpos=self.qpos,
                 action_arm=self.action_arm, action_gripper=self.action_gripper,
                 is_pad=self.is_pad, **extra)


# ----- 레이블 만들기 -------------------------------------------------------

class BuiltLabel(NamedTuple):
    """:func:`_build_label` 의 결과 — 레이블 함수와 에피소드를 거를 카운트."""

    fn: Any
    assumed_full_duration: int
    overlapping: int
    skipped_failed: int
    #: 관절-계획: 시간축에 올라간 연산 수. 관절-명령: ``None`` (연산 개념이 없다).
    usable_operations: Optional[int]
    notes: tuple
    #: 출처가 다른 연산이 겹친 수(관절-계획만).
    cross_source_overlap: int = 0
    #: 출처별 연산 수(관절-계획만). 관절-명령은 ``None``.
    twin_operations: Optional[int] = None
    servo_operations: Optional[int] = None
    #: 레이블에 올린 연산(관절-계획만) — 바로잡기 가림이 "다음 연산"을 찾을 때 쓴다.
    operations: tuple = ()


def _build_label(conn: Any, episode_id: int, clock: FrameClock, joints: JointSeries,
                 *, label: str, arm_joints: Sequence[str], command_topic: str,
                 servo_topic: str = SERVO_SETPOINT_TOPIC) -> BuiltLabel:
    """레이블 함수와 `LabelStats` 성격의 카운트를 만든다.

    **두 레이블은 같은 인터페이스다**(`at` · `chunk`) — 그래서 이 함수가 무엇을
    돌려주든 아래 격자 코드는 갈라지지 않는다(E5 의 설계 의도).
    """
    start = clock.episode_start_ns / 1_000_000_000
    initial = joints.at(start)
    if label == LABEL_PLAN:
        operations, loaded = load_operations(conn, episode_id)
        # 두 입력 경로를 한 목록으로 합친다 — 레이블 함수는 하나다(teleop 레이블 통일 §2).
        servo_ops, stream = load_servo_operations(conn, episode_id, joint_names=arm_joints,
                                                  topic=servo_topic)
        plan = PlanLabel(operations + servo_ops, joint_names=arm_joints,
                         initial_positions=initial, episode_end=clock.episode_end)
        notes = tuple(loaded.notes) + tuple(plan.stats.notes) + tuple(stream.notes)
        if servo_ops:
            notes += (f'servo stream: {stream.setpoints} setpoint(s) -> {stream.operations} '
                      f'operation(s); gap threshold {stream.gap_sec:.3f} s (median period '
                      f'{stream.period_sec:.3f} s); first setpoint '
                      f'{servo_ops[0].t0 - start:.3f} s after episode start',)
        if plan.stats.cross_source_overlap:
            notes += (f'{plan.stats.cross_source_overlap} operation(s) overlap one from '
                      f'another command source (twin vs servo)',)
        by_source = plan.usable_by_source()
        # **카운트가 두 군데서 나온다** — `load_operations` 는 이벤트가 없어 정상
        # 종료로 *가정한* 건수를, `PlanLabel` 은 궤적이 없어 뺀 건수와 겹친 건수를
        # 센다. 한쪽만 보면 조용히 절반을 잃는다.
        return BuiltLabel(plan, loaded.assumed_full_duration, plan.stats.overlapping,
                          plan.stats.skipped_failed, plan.usable_operations, notes,
                          cross_source_overlap=plan.stats.cross_source_overlap,
                          twin_operations=by_source.get(SOURCE_TWIN, 0),
                          servo_operations=by_source.get(SOURCE_SERVO, 0),
                          operations=tuple(operations) + tuple(servo_ops))
    if label == LABEL_COMMAND:
        series = load_joint_series(conn, episode_id, command_topic, joint_names=arm_joints)
        cmd = CommandLabel(series, initial_positions=initial,
                           episode_end=clock.episode_end)
        # ⚠️ **단일 백엔드로만 쓴다** — 백엔드마다 보간이 다르고 펑션베이는 중력
        # 보상 오프셋이 들어 있다. 그 사실이 metadata 에 없다는 것이 설계 §6.3 의
        # 열린 항목(Q13′)이라, 여기서 note 로라도 남긴다.
        note = (f'command label: gap threshold {cmd.gap_sec:.3f} s '
                f'(median period {cmd.period_sec:.3f} s); single-backend only — '
                f'gravity-offset inclusion is not recorded in the spec (E7 Q13-prime)')
        return BuiltLabel(cmd, 0, 0, 0, None, (note,))
    raise ExportError(f'unknown label {label!r}; expected {LABEL_PLAN!r} or {LABEL_COMMAND!r}')


def default_arm_joints(conn: Any, episode_id: int, *, label: str,
                       command_topic: str = DEFAULT_COMMAND_TOPIC) -> tuple:
    """팔 관절 집합과 순서를 **행동 채널에서** 가져온다.

    ⚠️ **`/joint_states` 에서 가져오면 안 된다** — 거기에는 그리퍼 손가락 관절이
    섞여 있다(mock 실측: `panda_finger_joint1` · `2` 가 팔 7축과 함께 온다). 그것을
    팔 관절로 쓰면 ① 실행 궤적과 이름이 안 맞아 레이블이 서지 않고, ② `qpos` 가
    그리퍼를 **두 번** 싣는다(손가락 관절 + `width`).

    그래서 정본은 행동 채널이다 — 관절-계획은 실행 궤적(R1)이고 없으면 servo 설정값
    스트림(`/servo_setpoints`)이며, 관절-명령은 `/target_joint_cmds` 다. 고른 레이블의
    채널에 이름이 없으면 **넘겨짚지 않고 올린다**
    (다른 채널로 대체하지 않는다): 이름으로 손가락을 걸러내는 것은 백엔드마다 다른
    추측이고, 틀려도 조용하다.
    """
    if label == LABEL_PLAN:
        names = plan_joint_names(conn, episode_id)
        if names:
            return names
        raise ExportError(
            f'episode {episode_id} has neither motion_trajectories nor '
            f'{SERVO_SETPOINT_TOPIC} rows to take the arm joint order from; pass '
            f'arm_joints explicitly (--arm-joints)')
    series = load_joint_series(conn, episode_id, command_topic)
    return series.joint_names


def trajectory_joint_names(conn: Any, episode_id: int) -> tuple:
    """그 에피소드의 첫 실행 궤적(R1)의 관절 이름. R1 이 없으면 빈 튜플이다."""
    with conn.cursor() as cur:
        cur.execute('SELECT joint_names FROM motion_trajectories '
                    'WHERE episode_id = %s ORDER BY stamp_sec, stamp_nanosec LIMIT 1',
                    (episode_id,))
        row = cur.fetchone()
    return tuple(row[0]) if row and row[0] else ()


def plan_joint_names(conn: Any, episode_id: int) -> tuple:
    """관절-계획 레이블의 관절 순서 원천 — R1 이 우선이고, 없으면 servo 설정값 스트림이다.

    둘 다 없으면 빈 튜플이다. `/joint_states` 는 보지 않는다(:func:`default_arm_joints`).
    """
    return trajectory_joint_names(conn, episode_id) or servo_joint_names(conn, episode_id)


def dataset_arm_joints(conn: Any, episode_ids: Sequence[int], *, label: str,
                       command_topic: str = DEFAULT_COMMAND_TOPIC) -> tuple:
    """데이터셋 하나의 팔 관절 순서를 정한다.

    관절-계획이면 **R1 이 있는 첫 에피소드**에서 가져오고, 어느 에피소드에도 R1 이 없으면
    **servo 설정값 스트림이 있는 첫 에피소드**에서 가져온다(teleop 전용 데이터셋). 둘 다
    없는 에피소드는 에피소드 단위로 제외되므로(:attr:`EpisodeExport.exclusion_reason`),
    그것이 목록 맨 앞에 있다는 이유로 export 전체가 멈추면 안 된다. 모든 에피소드에 둘 다
    없으면 :class:`ExportError` 다. 관절-명령은 첫 에피소드의 명령 채널에서 가져온다.
    """
    ids = list(episode_ids)
    if label == LABEL_PLAN:
        for lookup in (trajectory_joint_names, servo_joint_names):
            for episode_id in ids:
                names = lookup(conn, episode_id)
                if names:
                    return names
        raise ExportError(
            f'none of episodes {ids} has motion_trajectories or {SERVO_SETPOINT_TOPIC} rows '
            f'to take the arm joint order from — joint_plan labels need executed '
            f'trajectories (R1) or recorded servo setpoints')
    return default_arm_joints(conn, ids[0], label=label, command_topic=command_topic)


def _relative_mp4(mp4_path: str, recordings_dir: Optional[str]) -> str:
    """mp4 를 `recordings_dir` 기준 상대 경로로 만든다 (설계 §6.1).

    밖에 있으면 **원래 경로를 그대로 둔다** — 억지로 `..` 를 붙이면 옮길 때 더
    깨지기 쉬운 경로가 된다.
    """
    if not recordings_dir:
        return mp4_path
    try:
        rel = os.path.relpath(os.path.abspath(mp4_path), os.path.abspath(recordings_dir))
    except ValueError:  # 윈도우에서 드라이브가 다른 경우
        return mp4_path
    return mp4_path if rel.startswith(os.pardir) else rel


# ----- 에피소드 하나 -------------------------------------------------------

def export_episode(conn: Any, episode_id: int, *, out_dir: str, spec: ExportSpec,
                   qpos_stats: Optional[RunningStats] = None,
                   action_stats: Optional[RunningStats] = None,
                   joint_topic: str = DEFAULT_JOINT_TOPIC,
                   command_topic: str = DEFAULT_COMMAND_TOPIC,
                   recordings_dir: Optional[str] = None,
                   max_extra_lag_sec: float = DEFAULT_MAX_EXTRA_LAG_SEC,
                   still_trim: Optional[StillTrim] = None) -> EpisodeExport:
    """에피소드 하나를 `<out_dir>/episodes/<id>.npz` 로 내보낸다.

    Args:
        spec: 격자와 규약. `chunk_len` · `step_sec` · `delta_sec` · `arm_joints` ·
            `camera_topic` 을 쓴다. **`chunk_len` 은 고려 중인 최댓값으로 둔다** —
            `τ_j` 가 k 와 무관하므로 k=20 으로 저장한 `[:10]` 은 k=10 으로 뽑은 것과
            같은 값이라, 나중에 잘라 쓰면 재export 가 필요 없다(설계 §5).
        qpos_stats / action_stats: 주면 이 에피소드의 값을 **누적**한다. 여러
            에피소드의 통계를 모아 `metadata.json` 을 만들 때 쓴다.
        still_trim: 주면 정지 구간을 시간축에서 잘라낸다(:mod:`.still_trim`) — 그 구간의 행을
            빼고, 남은 행의 chunk 목표를 압축된 시간축에서 고른다.

    Returns:
        `episodes.jsonl` 에 적을 한 줄.
    """
    clock = load_frame_clock(conn, episode_id, topic=spec.camera_topic or None)
    if not len(clock):
        raise ExportError(f'episode {episode_id} has no camera frames')
    extra_clocks, pairings = _pair_extra_cameras(conn, episode_id, clock, spec,
                                                 max_lag_sec=max_extra_lag_sec)

    arm = tuple(spec.arm_joints) or default_arm_joints(
        conn, episode_id, label=spec.label, command_topic=command_topic)
    # 관측은 **팔 관절만** 골라 읽는다 — `/joint_states` 에 손가락이 섞여 있어도
    # 이름으로 인덱싱하므로 그리퍼가 `qpos` 에 두 번 실리지 않는다.
    joints = load_joint_series(conn, episode_id, joint_topic, joint_names=arm)
    widths = load_gripper_width(conn, episode_id)
    grip = load_gripper_commands(conn, episode_id)

    built = _build_label(conn, episode_id, clock, joints, label=spec.label, arm_joints=arm,
                         command_topic=command_topic)
    label, notes = built.fn, built.notes
    metadata = _session_metadata(conn, episode_id)
    try:
        perturbation = parse_perturbation(metadata)
    except UnsupportedPerturbation as exc:
        raise ExportError(f'episode {episode_id}: {exc}') from exc

    n, k = len(arm), spec.chunk_len
    t_all = np.array([frame.t for frame in clock.frames], dtype=np.float64)
    warp = None
    selected = np.arange(len(t_all))
    if still_trim is not None:
        obs_all = np.array([qpos(joints, widths, t) for t in t_all], dtype=np.float64)
        label_all = np.array([label.at(t) for t in t_all], dtype=np.float64)
        warp = plan_trim(t_all, obs_all[:, :n], label_all, obs_all[:, n],
                         [grip.at(t) for t in t_all], still_trim)
        selected = np.flatnonzero(warp.keep(t_all))
    rows = len(selected)
    frame_index = np.empty(rows, dtype=np.int32)
    taus = np.empty(rows, dtype=np.float64)
    obs = np.empty((rows, n + 1), dtype=np.float32)
    act_arm = np.empty((rows, k, n), dtype=np.float32)
    act_grip = np.zeros((rows, k, len(GRIPPER_SYMBOLS)), dtype=np.float32)
    pad = np.empty((rows, k), dtype=bool)
    targets = (None if warp is None
               else warp.targets(t_all[selected], k=k, delta=spec.delta_sec, step=spec.step_sec))
    end = getattr(label, 'episode_end', None)

    for r, i in enumerate(selected):
        frame = clock.frames[i]
        t = frame.t
        frame_index[r] = frame.index
        taus[r] = t
        obs[r] = qpos(joints, widths, t)
        if targets is None:
            values, is_pad = label.chunk(t, k=k, step=spec.step_sec, delta=spec.delta_sec)
            row_targets = [t + spec.delta_sec + j * spec.step_sec for j in range(k)]
        else:
            row_targets = targets[r].tolist()
            values = tuple(label.at(tau) for tau in row_targets)
            is_pad = tuple(end is not None and tau > end for tau in row_targets)
        act_arm[r] = values
        pad[r] = is_pad
        # 그리퍼는 팔과 **같은 τ_j 격자**에서 뽑는다 — 다르면 한 샘플 안에서 팔과
        # 손이 서로 다른 시점을 가리킨다.
        for j, tau in enumerate(row_targets):
            act_grip[r, j] = grip.one_hot(tau)

    # **바로잡기 시연** — 섭동 연산(P)의 시작부터 다음 연산의 시작 직전까지를 가린다
    # (docs/learning/바로잡기_시연_수집_설계.md §4.3). 관절-명령 레이블은 연산을 안 쓰지만
    # 구간은 연산에서 정하므로 따로 읽는다.
    mask = None
    stats_rows = np.ones(rows, dtype=bool)
    if perturbation is not None:
        operations = (built.operations if spec.label == LABEL_PLAN
                      else tuple(load_operations(conn, episode_id)[0]))
        mask = mask_episode(pad, taus, delta=spec.delta_sec, step=spec.step_sec,
                            perturbation=perturbation, operations=operations, targets=targets)
        # 첫 스텝이 섭동 목표인 행은 행동 통계에서 뺀다 — 정규화가 빗나간 목표에 끌리지 않게.
        # 원래 패딩(에피소드 끝 뒤)은 건드리지 않아 깨끗한 에피소드의 통계는 그대로다.
        stats_rows &= ~mask.first_step_masked
        notes = notes + (f'perturbation: {mask.masked_elements} chunk element(s) masked from '
                         f'{mask.masked_operations} operation(s)'
                         + (f'; unmatched {list(mask.unmatched)}' if mask.unmatched else ''),)

    # **실행 중 멈춤** — 시스템이 멈춰 늦게 끝난 연산은 멈춤 이후 레이블이 실제보다 앞선다
    # (:mod:`.stall_mask`). 관절-계획 레이블만 해당한다 — 관절-명령은 실제로 보낸 timestamp로 찍혀 있다.
    stall = None
    if spec.label == LABEL_PLAN:
        stalls = find_stalls(built.operations, t_all)
        if stalls:
            stall = mask_stalls(pad, taus, delta=spec.delta_sec, step=spec.step_sec, stalls=stalls,
                                targets=targets)
            stats_rows &= ~stall.first_step_masked
            notes = notes + (f'execution stall: {stall.masked_elements} chunk element(s) masked over '
                             f'{len(stalls)} delayed operation(s) (event delay '
                             f'{", ".join(f"{s.delay_sec:.2f}" for s in stalls)} s)',)

    if qpos_stats is not None:
        qpos_stats.update_many(obs.tolist())
    if action_stats is not None:
        # 행동 통계는 **첫 스텝**으로 센다 — chunk 는 이웃끼리 겹쳐 같은 값을 k 번
        # 세게 되고, 그러면 겹치는 구간에 가중치가 실려 분포가 틀어진다.
        action_stats.update_many(act_arm[stats_rows, 0, :].tolist())

    episodes_dir = os.path.join(out_dir, 'episodes')
    os.makedirs(episodes_dir, exist_ok=True)
    extra_index = (np.array([p.indices for p in pairings], dtype=np.int32).T
                   .reshape(len(t_all), -1)[selected] if pairings else None)
    EpisodeArrays(frame_index=frame_index, t=taus, qpos=obs, action_arm=act_arm,
                  action_gripper=act_grip, is_pad=pad, extra_frame_index=extra_index).save(
        os.path.join(episodes_dir, f'{episode_id}.npz'))
    for topic, pairing in zip(spec.extra_camera_topics, pairings):
        notes = notes + (f'extra camera {topic}: max lag {pairing.max_lag_sec * 1e3:.1f} ms, '
                         f'{pairing.unpaired} unpaired row(s)',)

    trim_summary = None
    if warp is not None:
        trim_summary = {'cuts': len(warp.cuts), 'removed_sec': round(warp.removed_sec, 3),
                        'dropped_rows': int(len(t_all) - rows)}
        notes = notes + (f'still trim: {len(warp.cuts)} still interval(s), '
                         f'{warp.removed_sec:.2f} s and {len(t_all) - rows} row(s) removed',)
    gaps = clock.interval_stats()
    if gaps and gaps.get('hz'):
        notes = notes + (f'camera frame rate measured {gaps["hz"]:.2f} Hz '
                         f'(gaps {gaps["min"]:.3f}~{gaps["max"]:.3f} s)',)
    return EpisodeExport(episode_id=episode_id, samples=rows,
                         mp4=_relative_mp4(clock.stream.mp4_path, recordings_dir),
                         assumed_full_duration=built.assumed_full_duration,
                         overlapping=built.overlapping,
                         skipped_failed=built.skipped_failed,
                         usable_operations=built.usable_operations,
                         twin_operations=built.twin_operations,
                         servo_operations=built.servo_operations,
                         cross_source_overlap=built.cross_source_overlap,
                         metadata=metadata, notes=notes,
                         perturbation_mask=mask.to_dict() if mask is not None else None,
                         perturbation_incomplete=bool(perturbation and not perturbation.complete),
                         extra_mp4=tuple(_relative_mp4(c.stream.mp4_path, recordings_dir)
                                         for c in extra_clocks),
                         extra_camera_unpaired=sum(p.unpaired for p in pairings),
                         still_trim=trim_summary,
                         stall_mask=stall.to_dict() if stall is not None else None)


def _pair_extra_cameras(conn: Any, episode_id: int, clock: FrameClock, spec: ExportSpec, *,
                        max_lag_sec: float) -> tuple:
    """`spec.extra_camera_topics` 마다 그 카메라의 frame clock 과 기준 프레임과의 짝.

    **데이터셋의 모든 에피소드가 같은 카메라를 가져야 한다** — 한 에피소드라도 없으면 멈춘다.
    빼고 가면 정책 입력의 모양이 에피소드마다 달라진다.
    """
    clocks, pairings = [], []
    for topic in spec.extra_camera_topics:
        try:
            other = load_frame_clock(conn, episode_id, topic=topic)
        except FrameClockError as exc:
            raise ExportError(f'episode {episode_id}: extra camera {topic!r}: {exc}') from exc
        clocks.append(other)
        pairings.append(pair_frames(clock, other, max_lag_sec=max_lag_sec))
    return tuple(clocks), tuple(pairings)


def resolve_extra_cameras(conn: Any, episode_id: int, camera_topic: str, extra: Any) -> tuple:
    """`--extra-cameras` 값을 토픽 목록으로 푼다.

    ``'all'`` 이면 첫 에피소드의 카메라 중 기준(``camera_topic``)이 아닌 것 전부(이름순),
    ``'none'`` 이면 빈 튜플, 그 밖에는 준 토픽 그대로다.
    """
    if extra in (None, '', 'none'):
        return ()
    if extra == 'all':
        return tuple(t for t in available_clock_topics(conn, episode_id) if t != camera_topic)
    topics = tuple(extra)
    if camera_topic in topics:
        raise ExportError(f'extra camera {camera_topic!r} is already the frame clock')
    return topics


def _stream_path(conn: Any, episode_id: int, camera_topic: str) -> str:
    """그 에피소드 · 카메라의 `image_streams.mp4_path` (출력 루트 기준 상대)."""
    return load_frame_clock(conn, episode_id, topic=camera_topic or None).stream.mp4_path


def _session_metadata(conn: Any, episode_id: int) -> dict:
    """`sessions.metadata` 를 **통째로** 가져온다.

    키를 골라 옮기지 않는 이유는 에피소드 metadata 규약(R4)이 아직 자라는 중이라서다
    — 골라서 옮기면 R4 가 바뀔 때마다 여기를 고쳐야 한다(설계 §6.1).
    """
    with conn.cursor() as cur:
        cur.execute('SELECT metadata FROM sessions WHERE id = %s', (episode_id,))
        row = cur.fetchone()
    meta = (row or [None])[0]
    return dict(meta) if isinstance(meta, dict) else {}


# ----- 데이터셋 -----------------------------------------------------------

def export_dataset(conn: Any, episode_ids: Iterable[int], *, out_dir: str,
                   label: str = LABEL_PLAN, delta_sec: float = 0.1,
                   step_sec: float = 0.1, chunk_len: int = 20,
                   arm_joints: Sequence[str] = (), camera_topic: str = '',
                   joint_topic: str = DEFAULT_JOINT_TOPIC,
                   command_topic: str = DEFAULT_COMMAND_TOPIC,
                   recordings_dir: Optional[str] = None,
                   skip_untrustworthy: bool = True,
                   copy_media: bool = False,
                   media_roots: Sequence[str] = (),
                   media_filter: Optional[Any] = None,
                   selection: Optional[dict] = None,
                   extra_cameras: Any = 'none',
                   max_extra_lag_sec: float = DEFAULT_MAX_EXTRA_LAG_SEC,
                   still_trim: Optional[StillTrim] = None) -> tuple:
    """에피소드 여러 개를 하나의 데이터셋 트리로 내보낸다.

    `still_trim` 을 주면 시연의 정지 구간을 시간축에서 잘라낸다(:mod:`.still_trim`) —
    설정이 `manifest.still_trim` 에, 에피소드별 요약이 `episodes.jsonl` 의 ``still_trim`` 에 남는다.

    `extra_cameras` 는 기준 카메라 말고 함께 실을 카메라다 — ``'none'``(기본) · ``'all'`` · 토픽
    목록(:func:`resolve_extra_cameras`). 실으면 `.npz` 에 ``extra_frame_index`` 가, `episodes.jsonl`
    에 ``extra_mp4`` 가, 규약에 ``extra_camera_topics`` 가 생긴다.

    **`skip_untrustworthy` 는 파일을 안 쓰는 것이 아니라 통계와 목록에서 뺀다** —
    이미 쓴 `.npz` 는 남겨 둬야 왜 뺐는지 들여다볼 수 있다.

    **원자적으로 게시한다** (:func:`staged_output`) — 끝까지 성공해야 `out_dir` 가 생기고,
    `manifest.json` 에 파일별 sha256 이 남는다. `copy_media` 면 mp4 를 트리 안 `videos/` 로
    복사하고 `episodes.jsonl` 의 `mp4` 가 트리 기준이 된다(`manifest.media_root = 'dataset'`) —
    학습 기계로 옮길 때 recordings 디렉터리를 따로 챙기지 않아도 된다.

    `media_filter`(예: :class:`~.sim2real.FloorMedia`)를 주면 mp4 를 복사하는 대신 그것으로
    변환한 사본을 `videos/` 에 쓴다 — 그래서 `copy_media` 를 켠 것과 같고, `manifest.sim2real` 에
    변환 내용(`media_filter.describe()`)이 남는다. 변환본은 프레임 수가 원본과 같아야 한다
    (`frame_index` 가 그대로 쓰인다).

    `selection` 은 에피소드를 고른 조건(`--result` · `--demonstration-source` 와 출처별 건수)이다
    — `manifest.selection` 에 그대로 남아, 데이터셋만 보고도 무엇을 빼고 만들었는지 안다.

    Returns:
        `(DatasetMetadata, [EpisodeExport])`. 뒤엣것은 **뺀 것까지 전부**이고 각
        줄의 `trustworthy` 로 구분한다.
    """
    ids = list(episode_ids)
    if not ids:
        raise ExportError('no episodes to export')
    roots = [r for r in (*media_roots, recordings_dir) if r]
    copy_media = copy_media or media_filter is not None
    with staged_output(out_dir) as staging:
        meta, lines = _export_into(conn, ids, staging, label=label, delta_sec=delta_sec,
                                   step_sec=step_sec, chunk_len=chunk_len,
                                   arm_joints=arm_joints, camera_topic=camera_topic,
                                   joint_topic=joint_topic, command_topic=command_topic,
                                   recordings_dir=recordings_dir,
                                   skip_untrustworthy=skip_untrustworthy,
                                   copy_media=copy_media, media_roots=roots,
                                   media_filter=media_filter, extra_cameras=extra_cameras,
                                   max_extra_lag_sec=max_extra_lag_sec, still_trim=still_trim)
        write_manifest(staging, fmt='rdfp_npz',
                       media_root=MEDIA_ROOT_DATASET if copy_media else MEDIA_ROOT_RECORDINGS,
                       requested=ids, kept=meta.episodes,
                       excluded=[{'episode_id': e.episode_id, 'reason': e.exclusion_reason}
                                 for e in lines if e.episode_id not in meta.episodes],
                       extra=_manifest_extra(media_filter, selection, lines, meta.episodes,
                                             still_trim=still_trim))
    return meta, lines


def _manifest_extra(media_filter: Optional[Any], selection: Optional[dict],
                    lines: Sequence[EpisodeExport] = (), kept: Sequence[int] = (),
                    still_trim: Optional[StillTrim] = None) -> dict:
    """`manifest.json` 에 덧붙일 것 — 영상 변환 · 에피소드 선택 조건 · 바로잡기 가림 규칙.

    가림 규칙(`perturbation_mask`)은 `perturbation` 이 있는 에피소드가 하나라도 있을 때만 남긴다
    — 규칙이 바뀌면 값이 달라져, 다른 규칙으로 만든 데이터셋을 섞었는지 학습 쪽에서 알 수 있다.
    """
    extra: dict = {}
    if media_filter is not None:
        extra['sim2real'] = media_filter.describe()
    if selection:
        extra['selection'] = selection
    if still_trim is not None:
        included = [e for e in lines if e.episode_id in set(kept) and e.still_trim]
        extra['still_trim'] = {
            **still_trim.describe(),
            'removed_sec': round(sum(e.still_trim['removed_sec'] for e in included), 3),
            'dropped_rows': sum(e.still_trim['dropped_rows'] for e in included)}
    recorded = [e for e in lines if e.perturbation_mask is not None]
    if recorded:
        included = [e for e in recorded if e.episode_id in set(kept)]
        extra['perturbation_mask'] = {
            **MASK_RULE,
            'episodes_with_metadata': len(included),
            'perturbed_episodes': sum(1 for e in included
                                      if e.perturbation_mask['masked_operations']),
            'masked_elements': sum(e.perturbation_mask['masked_elements'] for e in included)}
    stalled = [e for e in lines if e.stall_mask is not None and e.episode_id in set(kept)]
    if stalled:
        extra['stall_mask'] = {**STALL_MASK_RULE, 'episodes': len(stalled),
                               'operations': sum(e.stall_mask['operations'] for e in stalled),
                               'masked_elements': sum(e.stall_mask['masked_elements'] for e in stalled)}
    return extra


def _export_into(conn: Any, ids: list, out_dir: str, *, label: str, delta_sec: float,
                 step_sec: float, chunk_len: int, arm_joints: Sequence[str], camera_topic: str,
                 joint_topic: str, command_topic: str, recordings_dir: Optional[str],
                 skip_untrustworthy: bool, copy_media: bool, media_roots: Sequence[str],
                 media_filter: Optional[Any] = None, extra_cameras: Any = 'none',
                 max_extra_lag_sec: float = DEFAULT_MAX_EXTRA_LAG_SEC,
                 still_trim: Optional[StillTrim] = None) -> tuple:
    """`export_dataset` 의 본문 — `out_dir` 는 임시 디렉터리다."""

    first = load_frame_clock(conn, ids[0], topic=camera_topic or None)
    extra_topics = resolve_extra_cameras(conn, ids[0], first.stream.topic, extra_cameras)
    if extra_topics and media_filter is not None:
        # 바닥 보정은 기준 카메라 시점을 전제로 만든 것이라 손목 영상에 같은 보정을 걸어도
        # 되는지 모른다 — 조용히 한쪽만 보정하지 않는다.
        raise ExportError('--floor-ref with extra cameras is not supported yet '
                          '(pass --extra-cameras none)')
    arm = tuple(arm_joints) or dataset_arm_joints(
        conn, ids, label=label, command_topic=command_topic)
    hz = (first.interval_stats() or {}).get('hz', 0.0)
    spec = ExportSpec(label=label, delta_sec=delta_sec, step_sec=step_sec,
                      chunk_len=chunk_len, arm_joints=arm,
                      gripper_symbols=GRIPPER_SYMBOLS,
                      camera_topic=camera_topic or first.stream.topic,
                      camera_hz=hz, backend=episode_backend(conn, ids[0]),
                      extra_camera_topics=extra_topics)

    qpos_stats = RunningStats(dim=len(arm) + 1)
    action_stats = RunningStats(dim=len(arm))
    lines, kept, samples = [], [], 0
    for episode_id in ids:
        # 통계는 에피소드마다 따로 모았다가 **포함한 에피소드만** 합친다 — 신뢰성은
        # 에피소드를 다 읽은 뒤에야 알 수 있으므로, 바로 누적하면 제외한 에피소드가
        # 정규화 통계에 섞인다.
        ep_qpos = RunningStats(dim=qpos_stats.dim)
        ep_action = RunningStats(dim=action_stats.dim)
        line = export_episode(conn, episode_id, out_dir=out_dir, spec=spec,
                              qpos_stats=ep_qpos, action_stats=ep_action,
                              joint_topic=joint_topic, command_topic=command_topic,
                              recordings_dir=recordings_dir,
                              max_extra_lag_sec=max_extra_lag_sec, still_trim=still_trim)
        if copy_media:
            src = resolve_media(_stream_path(conn, episode_id, spec.camera_topic), media_roots)
            rel = os.path.join('videos', f'{episode_id}.mp4')
            os.makedirs(os.path.join(out_dir, 'videos'), exist_ok=True)
            if media_filter is not None:
                media_filter.apply(src, os.path.join(out_dir, rel), episode_id)
            else:
                shutil.copyfile(src, os.path.join(out_dir, rel))
            extra_rel = []
            for j, topic in enumerate(spec.extra_camera_topics, start=1):
                src = resolve_media(_stream_path(conn, episode_id, topic), media_roots)
                extra_rel.append(os.path.join('videos', f'{episode_id}.cam{j}.mp4'))
                shutil.copyfile(src, os.path.join(out_dir, extra_rel[-1]))
            line = dataclasses.replace(line, mp4=rel, extra_mp4=tuple(extra_rel))
        lines.append(line)
        if line.trustworthy or not skip_untrustworthy:
            kept.append(line.episode_id)
            samples += line.samples
            qpos_stats.merge(ep_qpos)
            action_stats.merge(ep_action)

    meta = build_metadata(spec, qpos_stats, action_stats, episodes=tuple(kept),
                          samples=samples)
    dropped: dict = {}
    for e in lines:
        if e.episode_id not in kept:
            dropped.setdefault(e.exclusion_reason, []).append(e.episode_id)
    for reason, episode_ids in dropped.items():
        meta = dataclasses.replace(meta, notes=meta.notes + (
            f'{len(episode_ids)} episode(s) excluded ({reason}): {episode_ids}',))
    if label == LABEL_COMMAND:
        meta = dataclasses.replace(meta, notes=meta.notes + (
            'joint_command label: do not mix backends — interpolation differs and '
            'FunctionBay commands carry a gravity-compensation offset that this spec '
            'does not record (E7 Q13-prime)',))

    with open(os.path.join(out_dir, 'metadata.json'), 'w', encoding='utf-8') as fp:
        json.dump(meta.to_dict(), fp, ensure_ascii=False, indent=2)
        fp.write('\n')
    with open(os.path.join(out_dir, 'episodes.jsonl'), 'w', encoding='utf-8') as fp:
        for line in lines:
            fp.write(json.dumps(line.to_dict(), ensure_ascii=False) + '\n')
    return meta, lines


def load_episode(path: str) -> EpisodeArrays:
    """내보낸 `.npz` 를 다시 읽는다. 시험과 검증이 쓴다."""
    with np.load(path) as z:
        return EpisodeArrays(frame_index=z['frame_index'], t=z['t'], qpos=z['qpos'],
                             action_arm=z['action_arm'],
                             action_gripper=z['action_gripper'], is_pad=z['is_pad'],
                             extra_frame_index=(z['extra_frame_index']
                                                if 'extra_frame_index' in z.files else None))


__all__ = ['BuiltLabel', 'DEFAULT_COMMAND_TOPIC', 'DEFAULT_JOINT_TOPIC',
           'DEFAULT_MAX_EXTRA_LAG_SEC', 'EXCLUDE_ASSUMED_FULL_DURATION',
           'EXCLUDE_EXTRA_CAMERA_UNPAIRED', 'EXCLUDE_MIXED_COMMAND_SOURCES',
           'EXCLUDE_NO_USABLE_OPERATION', 'EpisodeArrays',
           'EpisodeExport', 'ExportError', 'LABEL_COMMAND', 'LABEL_PLAN', 'MANIFEST_NAME',
           'MEDIA_ROOT_DATASET', 'MEDIA_ROOT_RECORDINGS', 'dataset_arm_joints',
           'default_arm_joints', 'export_dataset', 'export_episode', 'load_episode',
           'plan_joint_names', 'resolve_extra_cameras',
           'resolve_media', 'sha256_file', 'staged_output', 'trajectory_joint_names',
           'write_manifest']
