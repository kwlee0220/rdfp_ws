"""E7 저장 형식 writer 시험.

**실 PostgreSQL 을 쓴다** — 스키마의 GENERATED 컬럼과 CHECK 제약이 실제로 도는지가
이 계층의 위험이고, 스텁으로는 그것이 안 드러난다. `psql` 로 scratch DB 를 만들 수
없으면 모듈 전체를 건너뛴다.
"""

from __future__ import annotations

import itertools
import json
import os
import subprocess
import uuid

import numpy as np
import pytest

psycopg = pytest.importorskip('psycopg')

from rdfp.dataset.export import (  # noqa: E402
    ExportSpec, GRIPPER_SYMBOLS, LABEL_COMMAND, LABEL_PLAN, load_episode)
from rdfp.dataset.export.writer import (  # noqa: E402
    ExportError, _relative_mp4, export_dataset, export_episode)

SCHEMA = os.path.join(os.path.dirname(__file__), '..', '..', 'sql', 'schema.sql')
NS = 1_000_000_000
ARM = ['panda_joint1', 'panda_joint2']
#: 에피소드는 `(start_sec, start_nanosec)` 로 유일하다 — 시험마다 timestamp를 벌린다.
_EPOCH = itertools.count(1000, 1000)


def _psql(db: str, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(['psql', '-w', '-d', db, '-v', 'ON_ERROR_STOP=1', '-q', *args],
                          capture_output=True, text=True)


@pytest.fixture(scope='module')
def dsn():
    """scratch DB 하나를 만들어 모듈이 끝나면 지운다."""
    if subprocess.run(['which', 'psql'], capture_output=True).returncode != 0:
        pytest.skip('psql not available')
    name = f'rdfp_e7_{uuid.uuid4().hex[:10]}'
    if subprocess.run(['createdb', '-w', name], capture_output=True).returncode != 0:
        pytest.skip('cannot create a scratch database (peer auth unavailable?)')
    try:
        out = _psql(name, '-f', os.path.abspath(SCHEMA))
        if out.returncode != 0:
            pytest.skip(f'schema load failed: {out.stderr[:200]}')
        yield f'postgresql:///{name}'
    finally:
        subprocess.run(['dropdb', '-w', '--if-exists', name], capture_output=True)


@pytest.fixture()
def conn(dsn):
    with psycopg.connect(dsn) as c:
        yield c
        c.rollback()


# ----- 합성 에피소드 -------------------------------------------------------

def _topic(conn, name: str, type_name: str = 'x/Msg') -> int:
    with conn.cursor() as cur:
        cur.execute('INSERT INTO topics (topic_name, topic_type) VALUES (%s, %s) '
                    'ON CONFLICT (topic_name) DO UPDATE SET topic_type = EXCLUDED.topic_type '
                    'RETURNING id', (name, type_name))
        return cur.fetchone()[0]


def _episode(conn, *, start: float, stop: float, metadata=None) -> int:
    with conn.cursor() as cur:
        cur.execute(
            'INSERT INTO sessions (start_sec, start_nanosec, stop_sec, stop_nanosec, '
            'task_label, metadata) VALUES (%s, %s, %s, %s, %s, %s) RETURNING id',
            (int(start), int(start % 1 * NS), int(stop), int(stop % 1 * NS),
             'pick', json.dumps(metadata or {})))
        return cur.fetchone()[0]


def _frames(conn, ep: int, *, t0: float, n: int, dt: float, topic='/camera/image_raw'):
    tid = _topic(conn, topic, 'sensor_msgs/msg/Image')
    with conn.cursor() as cur:
        cur.execute(
            'INSERT INTO image_streams (episode_id, topic_id, mp4_path, codec, '
            'pixel_format, container_fps, width, height, frame_count) '
            'VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s)',
            (ep, tid, '/data/rdfp/recordings/cam_100_video.mp4', 'h264', 'yuv420p',
             int(round(1 / dt)), 640, 480, n))
        for i in range(n):
            t = t0 + i * dt
            cur.execute('INSERT INTO image_frames (episode_id, topic_id, frame_index, '
                        'stamp_sec, stamp_nanosec) VALUES (%s, %s, %s, %s, %s)',
                        (ep, tid, i, int(t), int(round(t % 1 * NS))))


def _joint_states(conn, ep: int, *, t0: float, n: int, dt: float,
                  topic='/joint_states', base=0.0):
    tid = _topic(conn, topic, 'sensor_msgs/msg/JointState')
    with conn.cursor() as cur:
        for i in range(n):
            t = t0 + i * dt
            cur.execute('INSERT INTO joint_states (episode_id, topic_id, stamp_sec, '
                        'stamp_nanosec, joint_names, position, velocity, effort) '
                        'VALUES (%s, %s, %s, %s, %s, %s, %s, %s)',
                        (ep, tid, int(t), int(round(t % 1 * NS)), ARM,
                         [base + i * 0.01, base + i * 0.02], [0.0, 0.0], [0.0, 0.0]))


def _trajectory(conn, ep: int, *, t0: float, op_id: str, points, duration: float):
    tid = _topic(conn, '/motion/trajectory', 'rdfp_msgs/msg/MotionTrajectory')
    with conn.cursor() as cur:
        cur.execute('INSERT INTO motion_trajectories (episode_id, topic_id, stamp_sec, '
                    'stamp_nanosec, operation_id, velocity_scaling, time_scaling, '
                    'joint_names, points) VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s)',
                    (ep, tid, int(t0), int(round(t0 % 1 * NS)), op_id, 1.0, 1.0, ARM,
                     json.dumps(points)))


def _event(conn, ep: int, *, t: float, op_id: str, result: str, truncated: float):
    tid = _topic(conn, '/motion/event', 'rdfp_msgs/msg/MotionEvent')
    with conn.cursor() as cur:
        cur.execute('INSERT INTO motion_events (episode_id, topic_id, stamp_sec, '
                    'stamp_nanosec, operation_id, operation, result, truncated_at_sec, '
                    'target_kind) VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s)',
                    (ep, tid, int(t), int(round(t % 1 * NS)), op_id, 'joints', result,
                     truncated, 'joints'))


def _gripper(conn, ep: int, *, t0: float, n: int, dt: float):
    st = _topic(conn, '/gripper_states', 'rdfp_msgs/msg/GripperState')
    cm = _topic(conn, '/gripper_cmds', 'rdfp_msgs/msg/GripperCommand')
    with conn.cursor() as cur:
        for i in range(n):
            t = t0 + i * dt
            cur.execute('INSERT INTO gripper_states (episode_id, topic_id, stamp_sec, '
                        'stamp_nanosec, width, at_goal, stalled, goal) '
                        'VALUES (%s, %s, %s, %s, %s, %s, %s, %s)',
                        (ep, st, int(t), int(round(t % 1 * NS)), 0.04, True, False, 'open'))
        # ⚠️ 초와 나노초를 나눠 넣는다 — `int(t0 + 0.5)` 로 적으면 소수부가 잘려
        # 명령이 t0 로 가고, "첫 명령 이전 구간" 시험이 통째로 무의미해진다.
        cur.execute('INSERT INTO gripper_cmds (episode_id, topic_id, stamp_sec, '
                    'stamp_nanosec, goal) VALUES (%s, %s, %s, %s, %s)',
                    (ep, cm, int(t0), int(0.5 * NS), 'close'))


def _make_episode(conn, *, truncate=False, with_event=True, n_frames=10, dt=0.1,
                  with_trajectory=True):
    """카메라 n 프레임 + 관절 + 그리퍼 + 연산 하나짜리 에피소드.

    Returns:
        `(episode_id, t0)`. `t0` 는 뒤에 명령 계열을 더 넣을 때 쓴다.
    """
    t0 = float(next(_EPOCH))
    ep = _episode(conn, start=t0, stop=t0 + n_frames * dt, metadata={'scene': 'r2'})
    _frames(conn, ep, t0=t0, n=n_frames, dt=dt)
    _joint_states(conn, ep, t0=t0, n=n_frames * 5, dt=dt / 5)
    _gripper(conn, ep, t0=t0, n=n_frames, dt=dt)
    # 2 초 궤적: 0 → 2 → 4 (관절1), 0 → 4 → 8 (관절2)
    points = [{'t': 0.0, 'positions': [0.0, 0.0], 'velocities': [0.0, 0.0]},
              {'t': 1.0, 'positions': [2.0, 4.0], 'velocities': [0.0, 0.0]},
              {'t': 2.0, 'positions': [4.0, 8.0], 'velocities': [0.0, 0.0]}]
    if not with_trajectory:
        # servo · teleop 에피소드 — 팔은 움직였을 수 있지만 R1 · R2 가 한 건도 없다.
        conn.commit()
        return ep, t0
    _trajectory(conn, ep, t0=t0, op_id='op-1', points=points, duration=2.0)
    if with_event:
        _event(conn, ep, t=t0 + 2.0, op_id='op-1',
               result='aborted' if truncate else 'succeeded',
               truncated=1.0 if truncate else 2.0)
    conn.commit()
    return ep, t0


def _spec(**kw) -> ExportSpec:
    base = dict(label=LABEL_PLAN, delta_sec=0.1, step_sec=0.1, chunk_len=4,
                arm_joints=tuple(ARM), gripper_symbols=GRIPPER_SYMBOLS,
                camera_topic='/camera/image_raw', camera_hz=10.0)
    base.update(kw)
    return ExportSpec(**base)


# ----- 모양 ---------------------------------------------------------------

def test_npz_has_the_shapes_the_design_declares(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    line = export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    arrays = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    n, k = len(ARM), 4
    assert arrays.frame_index.shape == (10,)
    assert arrays.t.shape == (10,)
    assert arrays.qpos.shape == (10, n + 1)
    assert arrays.action_arm.shape == (10, k, n)
    assert arrays.action_gripper.shape == (10, k, 3)
    assert arrays.is_pad.shape == (10, k)
    assert line.samples == 10


def test_dtypes_follow_the_design(conn, tmp_path):
    """`t` 만 float64 다 — 초 단위 절대 timestamp라 float32 로는 밀리초를 잃는다."""
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert a.frame_index.dtype == np.int32
    assert a.t.dtype == np.float64
    assert a.qpos.dtype == np.float32
    assert a.action_arm.dtype == np.float32
    assert a.is_pad.dtype == bool


def test_float32_would_have_lost_milliseconds(conn, tmp_path):
    """`t` 를 float32 로 두면 안 되는 이유를 수치로 박아 둔다."""
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    lost = np.abs(a.t - a.t.astype(np.float32).astype(np.float64)).max()
    assert lost > 1e-5, '이 timestamp 범위에서는 float32 손실이 밀리초급이어야 한다'


def test_frame_index_matches_the_mp4_frames(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert list(a.frame_index) == list(range(10))


# ----- 레이블이 제대로 옮겨졌는가 -------------------------------------------

def test_action_matches_the_label_function(conn, tmp_path):
    """저장이 계산을 그대로 옮겼는가 (설계 §7)."""
    from rdfp.dataset.export import PlanLabel, load_frame_clock, load_operations
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))

    clock = load_frame_clock(conn, ep, topic='/camera/image_raw')
    ops, _ = load_operations(conn, ep)
    label = PlanLabel(ops, joint_names=ARM, initial_positions=(0.0, 0.0),
                      episode_end=clock.episode_end)
    for i, frame in enumerate(clock.frames):
        values, is_pad = label.chunk(frame.t, k=4, step=0.1, delta=0.1)
        assert np.allclose(a.action_arm[i], np.array(values, dtype=np.float32))
        assert list(a.is_pad[i]) == list(is_pad)


def test_truncated_operation_holds_the_stop_value(conn, tmp_path):
    """**R1/R2 가 존재하는 이유가 여기서 보인다.**

    2 초 궤적을 1 초에 중단하면 레이블은 **멈춘 자리(2.0)** 를 유지해야 하고
    궤적 끝점(4.0)으로 가면 안 된다 — 팔이 가지 않은 자리이기 때문이다.

    **에피소드가 궤적보다 길어야 뜻이 있다** — 짧으면 정상 종료라도 끝점에 닿지
    못해 두 경우가 구분되지 않는다(2.5 s 로 둔 이유다).
    """
    ep, t0 = _make_episode(conn, truncate=True, n_frames=25)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    tail = a.action_arm[-1, -1, 0]
    assert tail == pytest.approx(2.0, abs=1e-5)
    assert tail != pytest.approx(4.0, abs=0.5)


def test_untruncated_operation_reaches_the_endpoint(conn, tmp_path):
    """대조군 — 정상 종료면 끝점(4.0)까지 간다."""
    ep, t0 = _make_episode(conn, truncate=False, n_frames=25)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert a.action_arm[-1, -1, 0] == pytest.approx(4.0, abs=1e-5)


def test_gripper_action_is_one_hot_on_the_same_grid(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec())
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert np.all(a.action_gripper.sum(axis=2) == 1.0)
    # 첫 명령은 t0+0.5 의 `close` 이고 그 전은 `open`(GRIPPER_PRIOR)이다.
    assert a.action_gripper[0, 0, GRIPPER_SYMBOLS.index('open')] == 1.0
    assert a.action_gripper[-1, -1, GRIPPER_SYMBOLS.index('close')] == 1.0


# ----- 통계와 metadata -----------------------------------------------------

def test_metadata_and_episodes_jsonl_are_written(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path),
                                 arm_joints=ARM, camera_topic='/camera/image_raw',
                                 chunk_len=4)
    written = json.loads((tmp_path / 'metadata.json').read_text(encoding='utf-8'))
    assert written['spec']['label'] == LABEL_PLAN
    assert written['spec']['arm_joints'] == ARM
    assert written['spec']['chunk_len'] == 4
    assert written['samples'] == 10
    rows = [json.loads(x) for x in
            (tmp_path / 'episodes.jsonl').read_text(encoding='utf-8').splitlines()]
    assert len(rows) == 1 and rows[0]['episode_id'] == ep
    assert rows[0]['samples'] == 10
    assert meta.spec.camera_hz == pytest.approx(10.0, rel=0.02)


def test_session_metadata_passes_through_whole(conn, tmp_path):
    """키를 골라 옮기지 않는다 — R4 가 자라도 여기를 안 고치려는 것이다."""
    ep, t0 = _make_episode(conn)
    _, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                              camera_topic='/camera/image_raw', chunk_len=4)
    assert lines[0].metadata == {'scene': 'r2'}


def test_stats_are_raw_values_not_normalised(conn, tmp_path):
    """저장은 원값, 정규화는 학습 때 (설계 §6.4)."""
    ep, t0 = _make_episode(conn)
    meta, _ = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                             camera_topic='/camera/image_raw', chunk_len=4)
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert a.qpos[:, 0].mean() == pytest.approx(np.mean(a.qpos[:, 0]))
    # 통계가 원값 분포와 같다 — 저장본에 정규화를 걸지 않았다는 뜻이다.
    assert meta.qpos.mean[0] == pytest.approx(float(a.qpos[:, 0].mean()), rel=1e-4)


def test_action_stats_use_the_first_step_only(conn, tmp_path):
    """chunk 는 이웃끼리 겹치므로 전부 세면 겹치는 구간에 가중치가 실린다."""
    ep, t0 = _make_episode(conn)
    meta, _ = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                             camera_topic='/camera/image_raw', chunk_len=4)
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    assert meta.arm_action.mean[0] == pytest.approx(
        float(a.action_arm[:, 0, 0].mean()), rel=1e-4)


# ----- LabelStats 가 파일에 남는가 ------------------------------------------

def test_missing_event_is_counted_and_excluded(conn, tmp_path):
    """이벤트가 없으면 **정상 종료로 가정**하고, 그 사실을 파일에 남긴다.

    남기지 않으면 가정으로 만든 레이블이 정상 레이블과 구분 없이 학습에 들어간다.
    """
    ep, t0 = _make_episode(conn, with_event=False)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    assert lines[0].assumed_full_duration == 1
    assert lines[0].trustworthy is False
    assert meta.episodes == ()          # 통계에서 빠졌다
    assert meta.samples == 0
    assert any('excluded' in n for n in meta.notes)
    # 그래도 파일은 남는다 — 왜 뺐는지 들여다볼 수 있어야 한다.
    assert (tmp_path / 'episodes' / f'{ep}.npz').exists()


def test_excluded_episode_stays_out_of_the_stats(conn, tmp_path):
    """제외한 에피소드는 목록뿐 아니라 **정규화 통계에서도** 빠진다.

    길이가 다른 두 에피소드라 통계가 섞이면 평균 · 표본 수가 달라진다.
    """
    good, _ = _make_episode(conn)
    bad, _ = _make_episode(conn, with_event=False, n_frames=30)
    alone, _ = export_dataset(conn, [good], out_dir=str(tmp_path / 'alone'), arm_joints=ARM,
                              camera_topic='/camera/image_raw', chunk_len=4)
    both, _ = export_dataset(conn, [good, bad], out_dir=str(tmp_path / 'both'),
                             arm_joints=ARM, camera_topic='/camera/image_raw', chunk_len=4)
    assert both.episodes == (good,)
    assert both.qpos.mean == pytest.approx(alone.qpos.mean)
    assert both.qpos.std == pytest.approx(alone.qpos.std)
    assert both.arm_action.mean == pytest.approx(alone.arm_action.mean)
    kept, _ = export_dataset(conn, [good, bad], out_dir=str(tmp_path / 'kept'),
                             arm_joints=ARM, camera_topic='/camera/image_raw', chunk_len=4,
                             skip_untrustworthy=False)
    assert kept.qpos.mean != pytest.approx(alone.qpos.mean)   # 포함하면 섞인다


def test_keeping_untrustworthy_is_opt_in(conn, tmp_path):
    ep, t0 = _make_episode(conn, with_event=False)
    meta, _ = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                             camera_topic='/camera/image_raw', chunk_len=4,
                             skip_untrustworthy=False)
    assert meta.episodes == (ep,)
    assert meta.samples == 10


# ----- 쓸 수 있는 연산이 없는 에피소드 ---------------------------------------

def test_episode_without_trajectories_is_excluded_even_with_arm_joints_given(conn, tmp_path):
    """**`--arm-joints` 를 주면 관절 순서 추론을 건너뛰어 R1 없는 에피소드가 통과했다.**

    그 레이블은 내내 시작 자세라 "아무것도 하지 말라"를 가르친다 — 에피소드마다 거른다.
    """
    good, _ = _make_episode(conn)
    bare, _ = _make_episode(conn, with_trajectory=False)
    meta, lines = export_dataset(conn, [good, bare], out_dir=str(tmp_path / 'out'),
                                 arm_joints=ARM, camera_topic='/camera/image_raw', chunk_len=4)
    assert meta.episodes == (good,)
    by_id = {e.episode_id: e for e in lines}
    assert by_id[bare].usable_operations == 0
    assert by_id[bare].exclusion_reason == 'no_usable_operation'
    assert by_id[good].usable_operations == 1 and by_id[good].trustworthy
    assert any('no_usable_operation' in n for n in meta.notes)
    manifest = json.loads((tmp_path / 'out' / 'manifest.json').read_text())
    assert manifest['excluded'] == [{'episode_id': bare, 'reason': 'no_usable_operation'}]
    jsonl = [json.loads(x) for x in
             (tmp_path / 'out' / 'episodes.jsonl').read_text().splitlines()]
    assert {x['episode_id']: x['usable_operations'] for x in jsonl} == {good: 1, bare: 0}


def test_a_later_episode_without_trajectories_is_excluded(conn, tmp_path):
    """관절 순서는 첫 에피소드에서 정해지므로 **뒤 에피소드의 R1 부재가 안 보였다.**"""
    good, _ = _make_episode(conn)
    bare, _ = _make_episode(conn, with_trajectory=False)
    meta, _ = export_dataset(conn, [good, bare], out_dir=str(tmp_path),
                             camera_topic='/camera/image_raw', chunk_len=4)
    assert meta.episodes == (good,)


def test_a_first_episode_without_trajectories_no_longer_aborts(conn, tmp_path):
    """관절 순서는 **R1 이 있는 첫 에피소드**에서 가져온다 — 목록 맨 앞이라고 멈추지 않는다."""
    bare, _ = _make_episode(conn, with_trajectory=False)
    good, _ = _make_episode(conn)
    meta, _ = export_dataset(conn, [bare, good], out_dir=str(tmp_path),
                             camera_topic='/camera/image_raw', chunk_len=4)
    assert meta.episodes == (good,)
    assert meta.spec.arm_joints == tuple(ARM)


def test_no_episode_with_trajectories_is_an_error(conn, tmp_path):
    bare, _ = _make_episode(conn, with_trajectory=False)
    with pytest.raises(ExportError, match='motion_trajectories'):
        export_dataset(conn, [bare], out_dir=str(tmp_path / 'out'),
                       camera_topic='/camera/image_raw', chunk_len=4)
    assert not (tmp_path / 'out').exists()


def test_only_unusable_trajectories_count_as_no_operation(conn, tmp_path):
    """기준은 R1 행 수가 아니라 **레이블이 쓸 수 있는 궤적**이다 — 경유점 없는 R1 만 있으면 0."""
    ep, t0 = _make_episode(conn, with_trajectory=False)
    _trajectory(conn, ep, t0=t0 + 0.2, op_id='empty', points=[], duration=0.0)
    _event(conn, ep, t=t0 + 0.2, op_id='empty', result='aborted', truncated=0.0)
    conn.commit()
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    assert lines[0].usable_operations == 0
    assert lines[0].skipped_failed == 1
    assert meta.episodes == ()


def test_keeping_untrustworthy_also_keeps_episodes_without_operations(conn, tmp_path):
    bare, _ = _make_episode(conn, with_trajectory=False)
    meta, _ = export_dataset(conn, [bare], out_dir=str(tmp_path), arm_joints=ARM,
                             camera_topic='/camera/image_raw', chunk_len=4,
                             skip_untrustworthy=False)
    assert meta.episodes == (bare,)


def test_command_label_has_no_operation_count(conn, tmp_path):
    """관절-명령에는 연산이 없다 — 이 검사로 빠지면 안 된다."""
    ep, t0 = _make_episode(conn, with_trajectory=False)
    _joint_states(conn, ep, t0=t0, n=50, dt=0.02, topic='/target_joint_cmds')
    conn.commit()
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), label=LABEL_COMMAND,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    assert lines[0].usable_operations is None
    assert meta.episodes == (ep,)


# ----- k 를 잘라 쓰기 (설계 §5) ---------------------------------------------

def test_a_longer_chunk_can_be_truncated_to_a_shorter_one(conn, tmp_path):
    """**k 를 바꿔도 재export 가 필요 없다** — τ_j 가 k 와 무관하기 때문이다.

    이것이 성립해야 ACT 문서 §9 의 1(1 s 대 2 s 비교)을 한 벌로 할 수 있다.
    """
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path / 'k8'), spec=_spec(chunk_len=8))
    export_episode(conn, ep, out_dir=str(tmp_path / 'k4'), spec=_spec(chunk_len=4))
    long_ = load_episode(str(tmp_path / 'k8' / 'episodes' / f'{ep}.npz'))
    short = load_episode(str(tmp_path / 'k4' / 'episodes' / f'{ep}.npz'))
    assert np.array_equal(long_.action_arm[:, :4, :], short.action_arm)
    assert np.array_equal(long_.action_gripper[:, :4, :], short.action_gripper)
    assert np.array_equal(long_.is_pad[:, :4], short.is_pad)


# ----- 결정론 -------------------------------------------------------------

def test_exporting_twice_gives_identical_arrays(conn, tmp_path):
    """다시 뽑아도 같은 값이어야 한다 (설계 §7). 다르면 순서 의존이 있다는 뜻이다."""
    ep, t0 = _make_episode(conn)
    export_episode(conn, ep, out_dir=str(tmp_path / 'a'), spec=_spec())
    export_episode(conn, ep, out_dir=str(tmp_path / 'b'), spec=_spec())
    a = load_episode(str(tmp_path / 'a' / 'episodes' / f'{ep}.npz'))
    b = load_episode(str(tmp_path / 'b' / 'episodes' / f'{ep}.npz'))
    for name in ('frame_index', 't', 'qpos', 'action_arm', 'action_gripper', 'is_pad'):
        assert np.array_equal(getattr(a, name), getattr(b, name)), name


# ----- mp4 경로 -----------------------------------------------------------

def test_mp4_is_relative_to_recordings_dir(conn, tmp_path):
    """절대 경로로 적으면 학습 기계로 옮길 때 깨진다 (설계 §6.1)."""
    ep, t0 = _make_episode(conn)
    line = export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec(),
                          recordings_dir='/data/rdfp/recordings')
    assert line.mp4 == 'cam_100_video.mp4'


def test_mp4_outside_recordings_dir_keeps_its_path(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    line = export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec(),
                          recordings_dir='/somewhere/else')
    assert line.mp4 == '/data/rdfp/recordings/cam_100_video.mp4'


def test_relative_mp4_helper_handles_no_recordings_dir():
    assert _relative_mp4('/a/b.mp4', None) == '/a/b.mp4'
    assert _relative_mp4('/a/b.mp4', '') == '/a/b.mp4'


# ----- 거부 ---------------------------------------------------------------

def test_unknown_label_is_rejected(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    with pytest.raises(ExportError, match='unknown label'):
        export_episode(conn, ep, out_dir=str(tmp_path), spec=_spec(label='tcp_plan'))


def test_empty_episode_list_is_rejected(conn, tmp_path):
    with pytest.raises(ExportError, match='no episodes'):
        export_dataset(conn, [], out_dir=str(tmp_path))


# ----- 두 레이블 비교 (E5 의 목적) -------------------------------------------

def test_command_label_exports_with_the_same_shape(conn, tmp_path):
    """`CommandLabel` 은 `PlanLabel` 과 **같은 인터페이스**라 바꿔 끼워진다."""
    ep, t0 = _make_episode(conn)
    _joint_states(conn, ep, t0=t0, n=50, dt=0.02, topic='/target_joint_cmds',
                  base=0.5)
    conn.commit()
    plan = export_episode(conn, ep, out_dir=str(tmp_path / 'plan'), spec=_spec())
    cmd = export_episode(conn, ep, out_dir=str(tmp_path / 'cmd'),
                         spec=_spec(label=LABEL_COMMAND))
    a = load_episode(str(tmp_path / 'plan' / 'episodes' / f'{ep}.npz'))
    b = load_episode(str(tmp_path / 'cmd' / 'episodes' / f'{ep}.npz'))
    assert a.action_arm.shape == b.action_arm.shape
    assert plan.samples == cmd.samples
    # 값은 달라야 한다 — 그 차이를 보는 것이 E5 의 목적이다.
    assert not np.allclose(a.action_arm, b.action_arm)


def test_command_label_warns_about_the_gravity_offset_gap(conn, tmp_path):
    """오프셋 포함 여부가 spec 에 없다는 것을 note 로라도 남긴다 (E7 Q13′)."""
    ep, t0 = _make_episode(conn)
    _joint_states(conn, ep, t0=t0, n=50, dt=0.02, topic='/target_joint_cmds')
    conn.commit()
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4,
                                 label=LABEL_COMMAND)
    assert any('gravity' in n for n in meta.notes)
    assert any('gravity-offset' in n for n in lines[0].notes)


# ----- 원자적 게시 · manifest · 영상 복사 (2026-11-23) ------------------------------

def test_export_writes_a_checksummed_manifest(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    out = tmp_path / 'ds'
    export_dataset(conn, [ep], out_dir=str(out), arm_joints=ARM, chunk_len=4)
    manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
    assert manifest['format'] == 'rdfp_npz'
    assert manifest['media_root'] == 'recordings_dir'
    assert manifest['requested_episodes'] == [ep] and manifest['kept_episodes'] == [ep]
    from rdfp.dataset.export.writer import sha256_file
    assert manifest['files']['metadata.json'] == sha256_file(str(out / 'metadata.json'))
    assert f'episodes/{ep}.npz' in manifest['files']
    # 임시 디렉터리가 남지 않는다.
    assert [p.name for p in tmp_path.iterdir()] == ['ds']


def test_non_empty_output_is_refused(conn, tmp_path):
    """덮어쓰면 이전 결과와 섞인다 — 새 경로를 고르게 한다."""
    ep, t0 = _make_episode(conn)
    (tmp_path / 'old.txt').write_text('x')
    with pytest.raises(ExportError, match='not empty'):
        export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM)


def test_failed_export_leaves_nothing_behind(conn, tmp_path, monkeypatch):
    """중간에 죽으면 반쪽 데이터셋이 남지 않는다 — 예전에는 일부 `.npz` 가 남았다."""
    ep, t0 = _make_episode(conn)
    ep2, _ = _make_episode(conn)
    import rdfp.dataset.export.writer as writer_mod

    real = writer_mod.export_episode
    calls = []

    def boom(conn_, episode_id, **kw):
        calls.append(episode_id)
        if len(calls) == 2:
            raise RuntimeError('disk full')
        return real(conn_, episode_id, **kw)

    monkeypatch.setattr(writer_mod, 'export_episode', boom)
    out = tmp_path / 'ds'
    with pytest.raises(RuntimeError, match='disk full'):
        export_dataset(conn, [ep, ep2], out_dir=str(out), arm_joints=ARM)
    assert not out.exists()
    assert list(tmp_path.iterdir()) == []


def test_copy_media_puts_videos_inside_the_tree(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    rec = tmp_path / 'recordings'
    rec.mkdir()
    (rec / 'cam.mp4').write_bytes(b'\x00\x01video')
    with conn.cursor() as cur:
        cur.execute('UPDATE image_streams SET mp4_path = %s WHERE episode_id = %s',
                    ('cam.mp4', ep))
    out = tmp_path / 'ds'
    _, lines = export_dataset(conn, [ep], out_dir=str(out), arm_joints=ARM,
                              recordings_dir=str(rec), copy_media=True)
    assert lines[0].mp4 == f'videos/{ep}.mp4'
    assert (out / 'videos' / f'{ep}.mp4').read_bytes() == b'\x00\x01video'
    manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
    assert manifest['media_root'] == 'dataset'
    assert f'videos/{ep}.mp4' in manifest['files']


def test_copy_media_without_the_file_fails_cleanly(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    with conn.cursor() as cur:
        cur.execute('UPDATE image_streams SET mp4_path = %s WHERE episode_id = %s',
                    ('missing.mp4', ep))
    out = tmp_path / 'ds'
    with pytest.raises(ExportError, match='mp4 not found'):
        export_dataset(conn, [ep], out_dir=str(out), arm_joints=ARM,
                       recordings_dir=str(tmp_path), copy_media=True)
    assert not out.exists()


class _MarkFilter:
    """변환 대신 원본 앞에 표시를 붙인다."""

    def __init__(self):
        self.calls = []

    def apply(self, src, dst, episode_id):
        self.calls.append(episode_id)
        with open(src, 'rb') as fp, open(dst, 'wb') as out:
            out.write(b'floor:' + fp.read())
        return 1

    def describe(self):
        return {'method': 'fake', 'seed': 1}


def test_media_filter_writes_the_converted_video_into_the_tree(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    rec = tmp_path / 'recordings'
    rec.mkdir()
    (rec / 'cam.mp4').write_bytes(b'video')
    with conn.cursor() as cur:
        cur.execute('UPDATE image_streams SET mp4_path = %s WHERE episode_id = %s',
                    ('cam.mp4', ep))
    out = tmp_path / 'ds'
    media = _MarkFilter()
    # copy_media 를 안 줘도 트리 안 videos/ 에 쓴다 — 변환본은 recordings 에 없으니까.
    _, lines = export_dataset(conn, [ep], out_dir=str(out), arm_joints=ARM,
                              recordings_dir=str(rec), media_filter=media)
    assert media.calls == [ep]
    assert lines[0].mp4 == f'videos/{ep}.mp4'
    assert (out / 'videos' / f'{ep}.mp4').read_bytes() == b'floor:video'
    assert (rec / 'cam.mp4').read_bytes() == b'video'          # 원본은 그대로다
    manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
    assert manifest['media_root'] == 'dataset'
    assert manifest['sim2real'] == {'method': 'fake', 'seed': 1}


# ----- servo 설정값 스트림 (teleop 레이블 통일 P1b) ------------------------------

SERVO_TOPIC = '/servo_setpoints'


def _servo(conn, ep: int, *, t0: float, n: int = 29, dt: float = 0.034, base: float = 0.0):
    """설정값 기록 노드의 출력 — `JointState`, `header.stamp` = 목표 timestamp(선택지 C)."""
    _joint_states(conn, ep, t0=t0, n=n, dt=dt, topic=SERVO_TOPIC, base=base)
    conn.commit()


def test_a_servo_only_episode_is_labelled_from_its_setpoints(conn, tmp_path):
    """R1 이 없어도 설정값 스트림이 있으면 레이블이 선다 — 값은 설정값 그대로다."""
    from rdfp.dataset.export import PlanLabel, load_frame_clock, stream_to_operations
    from rdfp.dataset.export.observation import load_joint_series
    ep, t0 = _make_episode(conn, with_trajectory=False)
    _servo(conn, ep, t0=t0 + 0.05)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path / 'out'),
                                 camera_topic='/camera/image_raw', chunk_len=4)
    assert meta.episodes == (ep,)
    line = lines[0]
    assert (line.usable_operations, line.twin_operations, line.servo_operations) == (1, 0, 1)
    assert line.cross_source_overlap == 0 and line.trustworthy
    assert any('servo stream' in n for n in line.notes)

    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))
    clock = load_frame_clock(conn, ep, topic='/camera/image_raw')
    ops, _ = stream_to_operations(load_joint_series(conn, ep, SERVO_TOPIC, joint_names=ARM))
    initial = load_joint_series(conn, ep, '/joint_states', joint_names=ARM).at(t0)
    label = PlanLabel(ops, joint_names=ARM, initial_positions=initial,
                      episode_end=clock.episode_end)
    for i, frame in enumerate(clock.frames):
        values, _ = label.chunk(frame.t, k=4, step=0.1, delta=0.1)
        assert np.allclose(a.action_arm[i], np.array(values, dtype=np.float32))
    jsonl = json.loads((tmp_path / 'out' / 'episodes.jsonl').read_text().splitlines()[0])
    assert (jsonl['twin_operations'], jsonl['servo_operations'],
            jsonl['cross_source_overlap']) == (0, 1, 0)


def test_a_servo_only_dataset_takes_the_joint_order_from_the_setpoints(conn, tmp_path):
    """R1 이 어디에도 없으면 관절 순서를 `/servo_setpoints` 에서 가져온다 (`--arm-joints` 없이)."""
    bare, _ = _make_episode(conn, with_trajectory=False)
    ep, t0 = _make_episode(conn, with_trajectory=False)
    _servo(conn, ep, t0=t0 + 0.05)
    meta, lines = export_dataset(conn, [bare, ep], out_dir=str(tmp_path),
                                 camera_topic='/camera/image_raw', chunk_len=4)
    assert meta.spec.arm_joints == tuple(ARM)
    assert meta.episodes == (ep,)
    assert {e.episode_id: e.exclusion_reason for e in lines}[bare] == 'no_usable_operation'


def test_twin_and_servo_driving_together_is_excluded(conn, tmp_path):
    """트윈 연산(0~2 s) 도중 servo 가 명령했다 — 어느 명령이 반영됐는지 레이블이 보장 못 한다."""
    ep, t0 = _make_episode(conn)
    _servo(conn, ep, t0=t0 + 0.5, n=10)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path / 'out'), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    line = lines[0]
    assert line.cross_source_overlap == 1
    assert line.overlapping == 0            # 트윈끼리 겹침과 섞지 않는다
    assert line.exclusion_reason == 'mixed_command_sources'
    assert meta.episodes == ()
    manifest = json.loads((tmp_path / 'out' / 'manifest.json').read_text())
    assert manifest['excluded'] == [{'episode_id': ep, 'reason': 'mixed_command_sources'}]


def test_twin_then_servo_taking_turns_is_kept(conn, tmp_path):
    """트윈 연산이 끝난 뒤(2 s) servo 가 이어받으면 겹침이 아니다 — 두 출처가 한 레이블에 이어진다."""
    ep, t0 = _make_episode(conn, n_frames=40)
    _servo(conn, ep, t0=t0 + 2.5, n=20, base=10.0)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    line = lines[0]
    assert (line.twin_operations, line.servo_operations, line.cross_source_overlap) == (1, 1, 0)
    assert meta.episodes == (ep,)
    a = load_episode(str(tmp_path / 'episodes' / f'{ep}.npz'))
    # 2.0~2.5 s 사이는 트윈 끝점(4, 8)을 쥐고, servo 시작부터는 설정값(10.0, 10.0)이다.
    t = a.t - a.t[0]
    hold = (t > 2.0 - 0.1 - 1e-6) & (t < 2.4 - 0.1 - 1e-6)
    assert np.allclose(a.action_arm[hold, 0], [4.0, 8.0])
    # 경계(τ = 2.5)는 부동소수점에 따라 어느 쪽에도 설 수 있어 한 프레임 뒤(τ = 2.6)를 본다 —
    # 설정값 사이의 선형 보간이라 (10.0, 10.0) 에서 몇 센티라디안 안이다.
    after = np.argmax(t >= 2.5 - 1e-6)
    assert np.allclose(a.action_arm[after, 0], [10.0, 10.0], atol=0.06)


def test_keeping_untrustworthy_also_keeps_mixed_sources(conn, tmp_path):
    ep, t0 = _make_episode(conn)
    _servo(conn, ep, t0=t0 + 0.5, n=10)
    meta, _ = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                             camera_topic='/camera/image_raw', chunk_len=4,
                             skip_untrustworthy=False)
    assert meta.episodes == (ep,)


# ----- 바로잡기 시연 — 섭동 연산의 레이블 가림 --------------------------------
#
# above(0~0.5) → P(1.0~1.5, 공백 1.5~2.0) → C(2.0~2.5). P 의 시작부터 C 의 시작 직전까지 가린다.

def _perturbed_episode(conn, *, perturbation, n_frames=30, dt=0.1):
    t0 = float(next(_EPOCH))
    ep = _episode(conn, start=t0, stop=t0 + n_frames * dt,
                  metadata={'scene': 'two_objects', 'perturbation': perturbation})
    _frames(conn, ep, t0=t0, n=n_frames, dt=dt)
    _joint_states(conn, ep, t0=t0, n=n_frames * 5, dt=dt / 5)
    _gripper(conn, ep, t0=t0, n=n_frames, dt=dt)
    for op_id, start, goal in (('op-a', 0.0, 1.0), ('op-p', 1.0, 5.0), ('op-c', 2.0, 1.5)):
        points = [{'t': 0.0, 'positions': [goal - 0.5, goal], 'velocities': [0.0, 0.0]},
                  {'t': 0.5, 'positions': [goal, goal], 'velocities': [0.0, 0.0]}]
        _trajectory(conn, ep, t0=t0 + start, op_id=op_id, points=points, duration=0.5)
        _event(conn, ep, t=t0 + start + 0.5, op_id=op_id, result='succeeded', truncated=0.5)
    conn.commit()
    return ep, t0


def _perturbation(masked=('op-p',), **kw) -> dict:
    return {'version': 1, 'masked_operations': list(masked), 'complete': True, **kw}


def _export_one(conn, tmp_path, ep, **kw):
    return export_dataset(conn, [ep], out_dir=str(tmp_path / 'out'), arm_joints=ARM,
                          camera_topic='/camera/image_raw', chunk_len=4, **kw)


def test_perturbation_masks_from_p_start_to_the_next_operation(conn, tmp_path):
    """P 의 실행 구간만이 아니라 C 가 시작하기 전 공백까지 가린다."""
    ep, t0 = _perturbed_episode(conn, perturbation=_perturbation())
    _, lines = _export_one(conn, tmp_path, ep)
    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))

    taus = a.t[:, None] + 0.1 + np.arange(4)[None, :] * 0.1 - t0
    # 경계에 정확히 걸린 원소(τ = 1.0 · 2.0)는 부동소수 반올림에 따라 갈리므로 판정에서 뺀다.
    on_edge = (np.abs(taus - 1.0) < 1e-6) | (np.abs(taus - 2.0) < 1e-6)
    in_window = (taus > 1.0) & (taus < 2.0) & ~on_edge
    beyond_end = taus > 3.0 - 1e-6
    assert (a.is_pad[in_window]).all()
    assert not (a.is_pad[~in_window & ~beyond_end & ~on_edge]).any()
    # 공백(1.5~2.0)에 떨어진 원소가 실제로 있고, 가려졌다 — 실행 구간만 가리는 구현을 잡는다.
    gap = (taus >= 1.55) & (taus < 1.95)
    assert gap.any() and a.is_pad[gap].all()
    info = lines[0].perturbation_mask
    assert info['masked_operations'] == 1 and info['unmatched'] == []
    assert int(in_window.sum()) <= info['masked_elements'] <= int((in_window | on_edge).sum())
    assert lines[0].trustworthy


def test_rows_whose_first_step_is_masked_stay_out_of_the_action_stats(conn, tmp_path):
    ep, t0 = _perturbed_episode(conn, perturbation=_perturbation())
    meta, _ = _export_one(conn, tmp_path, ep)
    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))
    keep = ~a.is_pad[:, 0]                    # 이 에피소드는 끝 뒤 패딩이 첫 스텝까지 오지 않는다
    assert not keep.all()
    assert meta.arm_action.mean[0] == pytest.approx(float(a.action_arm[keep, 0, 0].mean()),
                                                    rel=1e-4)


def test_manifest_and_episode_line_record_the_mask(conn, tmp_path):
    ep, _ = _perturbed_episode(conn, perturbation=_perturbation())
    _export_one(conn, tmp_path, ep)
    manifest = json.loads((tmp_path / 'out' / 'manifest.json').read_text())
    assert manifest['perturbation_mask']['window'] == 'p_start_to_next_start'
    assert manifest['perturbation_mask']['perturbed_episodes'] == 1
    line = json.loads((tmp_path / 'out' / 'episodes.jsonl').read_text().splitlines()[0])
    assert line['perturbation_mask']['masked_operations'] == 1


def test_clean_episode_from_a_perturbed_run_is_kept_unmasked(conn, tmp_path):
    """확률로 섭동하지 않게 뽑힌 에피소드 — 키는 있고 가릴 것은 없다."""
    ep, _ = _perturbed_episode(conn, perturbation=_perturbation(masked=()))
    _, lines = _export_one(conn, tmp_path, ep)
    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))
    assert lines[0].perturbation_mask['masked_elements'] == 0
    assert lines[0].trustworthy
    assert not a.is_pad[:20].any()


def test_episode_without_the_key_has_no_mask_record(conn, tmp_path):
    ep, _ = _make_episode(conn)
    _, lines = _export_one(conn, tmp_path, ep)
    assert lines[0].perturbation_mask is None
    assert 'perturbation_mask' not in lines[0].to_dict()
    assert 'perturbation_mask' not in json.loads((tmp_path / 'out' / 'manifest.json').read_text())


@pytest.mark.parametrize('masked', [('op-ghost',), ('op-c',)])
def test_unmatched_mask_excludes_the_episode(conn, tmp_path, masked):
    """없는 연산이거나 마지막 연산이라 구간을 닫을 수 없으면 섭동 동작을 가렸다고 장담할 수 없다."""
    ep, _ = _perturbed_episode(conn, perturbation=_perturbation(masked=masked))
    meta, lines = _export_one(conn, tmp_path, ep)
    assert lines[0].exclusion_reason == 'perturbation_unmatched'
    assert meta.episodes == ()


def test_incomplete_record_excludes_the_episode(conn, tmp_path):
    ep, _ = _perturbed_episode(conn, perturbation=_perturbation(complete=False))
    _, lines = _export_one(conn, tmp_path, ep)
    assert lines[0].exclusion_reason == 'perturbation_incomplete'


def test_unknown_perturbation_version_stops_the_export(conn, tmp_path):
    ep, _ = _perturbed_episode(conn, perturbation={'version': 99, 'masked_operations': []})
    with pytest.raises(ExportError, match='version 99'):
        _export_one(conn, tmp_path, ep)
    assert not (tmp_path / 'out').exists()


# ----- 추가 카메라 (손목 카메라, 2026-12-15) --------------------------------

WRIST = '/isaac/wrist_camera/image_raw'


def _make_two_camera_episode(conn, *, wrist_offset=0.0, wrist_frames=10, dt=0.1):
    """기준 카메라 10 프레임 + 손목 카메라(``wrist_offset`` 만큼 늦거나 이른 timestamp)."""
    ep, t0 = _make_episode(conn, n_frames=10, dt=dt)
    _frames(conn, ep, t0=t0 + wrist_offset, n=wrist_frames, dt=dt, topic=WRIST)
    conn.commit()
    return ep, t0


def test_extra_camera_frames_pair_on_identical_stamps(conn, tmp_path):
    """Isaac 처럼 timestamp 가 같으면 프레임 번호가 그대로 짝이 된다."""
    ep, _ = _make_two_camera_episode(conn)
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'),
                                 camera_topic='/camera/image_raw', extra_cameras='all')
    arrays = load_episode(str(tmp_path / 'd' / 'episodes' / f'{ep}.npz'))

    assert meta.spec.extra_camera_topics == (WRIST,)
    assert arrays.extra_frame_index.shape == (10, 1)
    assert arrays.extra_frame_index[:, 0].tolist() == arrays.frame_index.tolist()
    assert lines[0].extra_mp4 and lines[0].trustworthy
    saved = json.loads((tmp_path / 'd' / 'metadata.json').read_text())
    assert saved['spec']['extra_camera_topics'] == [WRIST]


def test_extra_camera_never_uses_a_future_frame(conn, tmp_path):
    """손목 프레임이 30 ms 늦으면 직전 프레임을 쓴다 — 배치 때는 미래 프레임을 볼 수 없다."""
    ep, _ = _make_two_camera_episode(conn, wrist_offset=0.03, wrist_frames=11)
    _, lines = export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'),
                              camera_topic='/camera/image_raw', extra_cameras='all')
    arrays = load_episode(str(tmp_path / 'd' / 'episodes' / f'{ep}.npz'))

    # 첫 기준 프레임 앞에는 손목 프레임이 없다 — 짝 실패로 세고 기본 제외한다.
    assert arrays.extra_frame_index[1:, 0].tolist() == list(range(0, 9))
    assert lines[0].extra_camera_unpaired == 1
    assert lines[0].exclusion_reason == 'extra_camera_unpaired'


def test_extra_camera_lag_beyond_the_limit_is_unpaired(conn, tmp_path):
    """허용 시차를 넘는 행은 짝 실패다."""
    ep, _ = _make_two_camera_episode(conn, wrist_offset=-0.07)
    _, lines = export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'),
                              camera_topic='/camera/image_raw', extra_cameras='all',
                              max_extra_lag_sec=0.05)
    assert lines[0].extra_camera_unpaired == 10


def test_single_camera_output_is_unchanged(conn, tmp_path):
    """카메라가 하나면 새 키가 어디에도 안 생긴다 — 옛 데이터셋과 모양이 같다."""
    ep, _ = _make_episode(conn)
    export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'), extra_cameras='all')
    saved = json.loads((tmp_path / 'd' / 'metadata.json').read_text())
    line = json.loads((tmp_path / 'd' / 'episodes.jsonl').read_text().splitlines()[0])
    with np.load(tmp_path / 'd' / 'episodes' / f'{ep}.npz') as z:
        assert 'extra_frame_index' not in z.files
    assert 'extra_camera_topics' not in saved['spec']
    assert 'extra_mp4' not in line


def test_extra_cameras_none_leaves_the_wrist_out(conn, tmp_path):
    ep, _ = _make_two_camera_episode(conn)
    meta, _ = export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'),
                             camera_topic='/camera/image_raw', extra_cameras='none')
    assert meta.spec.extra_camera_topics == ()


def test_an_episode_missing_the_extra_camera_stops_the_export(conn, tmp_path):
    """한 에피소드라도 손목 영상이 없으면 멈춘다 — 빼고 가면 입력 모양이 에피소드마다 다르다."""
    ep1, _ = _make_two_camera_episode(conn)
    ep2, _ = _make_episode(conn)
    with pytest.raises(ExportError, match='extra camera'):
        export_dataset(conn, [ep1, ep2], out_dir=str(tmp_path / 'd'),
                       camera_topic='/camera/image_raw', extra_cameras='all')


def test_clock_camera_cannot_also_be_an_extra_camera(conn, tmp_path):
    ep, _ = _make_two_camera_episode(conn)
    with pytest.raises(ExportError, match='already the frame clock'):
        export_dataset(conn, [ep], out_dir=str(tmp_path / 'd'), camera_topic=WRIST,
                       extra_cameras=(WRIST,))


def test_spec_round_trip_and_camera_count_check():
    """규약은 추가 카메라 수까지 대조한다 — 수가 다르면 정책 입력의 모양이 다르다."""
    train = _spec(extra_camera_topics=(WRIST,))
    assert ExportSpec.from_dict(train.to_dict()) == train
    assert 'extra_camera_topics' not in _spec().to_dict()
    with pytest.raises(Exception, match='extra_camera_topics'):
        train.assert_compatible(_spec())
    train.assert_compatible(_spec(extra_camera_topics=('/remapped/wrist',)))


# ----- 정지 구간 잘라내기 ---------------------------------------------------

def _paused_episode(conn, *, n_frames=50, dt=0.1):
    """0~1 s 이동, 1~3 s 정지, 3~4 s 이동, 4 s 뒤 끝까지 정지하는 에피소드."""
    from rdfp.dataset.export.still_trim import StillTrim  # noqa: F401 (모듈이 있는지)
    t0 = float(next(_EPOCH))
    ep = _episode(conn, start=t0, stop=t0 + n_frames * dt, metadata={'scene': 'r2'})
    _frames(conn, ep, t0=t0, n=n_frames, dt=dt)
    tid = _topic(conn, '/joint_states', 'sensor_msgs/msg/JointState')
    with conn.cursor() as cur:
        for i in range(n_frames * 5):
            rel = i * dt / 5
            pos = rel if rel < 1.0 else (1.0 if rel < 3.0 else min(rel - 2.0, 2.0))
            t = t0 + rel
            cur.execute('INSERT INTO joint_states (episode_id, topic_id, stamp_sec, '
                        'stamp_nanosec, joint_names, position, velocity, effort) '
                        'VALUES (%s, %s, %s, %s, %s, %s, %s, %s)',
                        (ep, tid, int(t), int(round(t % 1 * NS)), ARM, [pos, pos],
                         [0.0, 0.0], [0.0, 0.0]))
    _gripper(conn, ep, t0=t0, n=n_frames, dt=dt)
    for op_id, start, a, b in (('op-1', 0.0, 0.0, 1.0), ('op-2', 3.0, 1.0, 2.0)):
        points = [{'t': 0.0, 'positions': [a, a]}, {'t': 1.0, 'positions': [b, b]}]
        _trajectory(conn, ep, t0=t0 + start, op_id=op_id, points=points, duration=1.0)
        _event(conn, ep, t=t0 + start + 1.0, op_id=op_id, result='succeeded', truncated=1.0)
    conn.commit()
    return ep, t0


def test_still_trim_drops_the_pause_and_points_the_chunk_at_the_next_motion(conn, tmp_path):
    from rdfp.dataset.export.still_trim import StillTrim
    ep, t0 = _paused_episode(conn)
    meta, lines = _export_one(conn, tmp_path, ep, still_trim=StillTrim(keep_sec=0.25))
    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))
    rel = a.t - t0
    # 1.3~3.0 s 의 18 행이 빠지고, 끝의 정지(4 s 뒤)는 남는다.
    assert len(a.t) == 50 - 18 == meta.samples
    assert not ((rel > 1.26) & (rel < 3.01)).any()
    assert (rel > 3.95).sum() == 10
    # 프레임 번호는 mp4 번호 그대로 — 빠진 자리만 건너뛴다.
    assert list(a.frame_index[10:14]) == [10, 11, 12, 31]
    # 정지에 들어간 직후(1.2 s) 행의 chunk 는 1.0 에 머물지 않고 곧바로 op-2 를 따라간다.
    row = int(np.argmin(np.abs(rel - 1.2)))
    np.testing.assert_allclose(a.action_arm[row, :, 0], [1.05, 1.15, 1.25, 1.35], atol=1e-4)
    info = lines[0].to_dict()['still_trim']
    assert info['cuts'] == 1 and info['dropped_rows'] == 18
    assert info['removed_sec'] == pytest.approx(1.75, abs=1e-3)
    manifest = json.loads((tmp_path / 'out' / 'manifest.json').read_text())
    assert manifest['still_trim']['keep_sec'] == 0.25
    assert manifest['still_trim']['dropped_rows'] == 18


def test_without_still_trim_nothing_changes(conn, tmp_path):
    ep, t0 = _paused_episode(conn)
    meta, lines = _export_one(conn, tmp_path, ep)
    a = load_episode(str(tmp_path / 'out' / 'episodes' / f'{ep}.npz'))
    assert len(a.t) == 50
    assert 'still_trim' not in lines[0].to_dict()
    assert 'still_trim' not in json.loads((tmp_path / 'out' / 'manifest.json').read_text())


# ----- 실행 중 멈춤 가림 (2026-12-18) ---------------------------------------------

def test_a_late_operation_is_masked_after_it_stalled(conn, tmp_path):
    """이벤트가 계획상 끝보다 1 s 늦으면 연산 시작부터 이벤트까지의 목표를 가린다.

    카메라 공백이 없으므로 멈춤 시작을 모른다 — 연산 시작부터 가린다. 에피소드는 빼지 않는다.
    """
    ep, t0 = _make_episode(conn, with_event=False, n_frames=40)
    _event(conn, ep, t=t0 + 3.0, op_id='op-1', result='succeeded', truncated=2.0)
    conn.commit()
    meta, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                                 camera_topic='/camera/image_raw', chunk_len=4)
    line = lines[0]
    assert line.trustworthy
    assert line.stall_mask['operations'] == 1
    assert line.stall_mask['delays_sec'] == [1.0]
    z = np.load(tmp_path / 'episodes' / f'{ep}.npz')
    taus = z['t'][:, None] + 0.1 + np.arange(4)[None, :] * 0.1
    inside = (taus >= t0) & (taus < t0 + 3.0 - 1e-6)
    assert z['is_pad'][inside].all()
    after = taus > t0 + 3.0 + 1e-6
    assert not z['is_pad'][after & (taus <= t0 + 3.9)].any()
    manifest = json.loads((tmp_path / 'manifest.json').read_text())
    assert manifest['stall_mask']['episodes'] == 1
    row = json.loads((tmp_path / 'episodes.jsonl').read_text().splitlines()[0])
    assert row['stall_mask']['operations'] == 1


def test_an_on_time_operation_has_no_stall_mask(conn, tmp_path):
    ep, _ = _make_episode(conn, n_frames=40)
    _, lines = export_dataset(conn, [ep], out_dir=str(tmp_path), arm_joints=ARM,
                              camera_topic='/camera/image_raw', chunk_len=4)
    assert lines[0].stall_mask is None
    assert 'stall_mask' not in json.loads((tmp_path / 'manifest.json').read_text())
