"""LeRobot v3 export 의 격자 샘플링 — `lerobot` 없이 도는 부분만 본다.

writer · loader 를 통한 끝까지의 검증은 `lerobot==0.4.4` 가 있는 파이썬(`rdfp-train` venv)에서
돌린다 — 그 환경에는 ROS 도 이 워크스페이스의 테스트 픽스처도 없다 (설계안 §6.5).
"""

from __future__ import annotations

import json
import os
import types

import numpy as np
import pytest

from rdfp.dataset.export.frame_clock import FrameClock, FrameRef, ImageStream
from rdfp.dataset.export import lerobot_v3
from rdfp.dataset.export.lerobot_v3 import ImageGapError, export_lerobot_v3, grid_frames
from rdfp.dataset.export.writer import BuiltLabel, ExportError

NS = 1_000_000_000


def _clock(stamps_s, *, start=0.0, end=None):
    frames = tuple(FrameRef(index=i, stamp_ns=int(round(t * NS))) for i, t in enumerate(stamps_s))
    stream = ImageStream(topic='/cam', mp4_path='x.mp4', codec='h264', pixel_format='rgb8',
                         fps=10, width=4, height=4, frame_count=len(frames))
    end = end if end is not None else stamps_s[-1] + 0.1
    return FrameClock(episode_id=1, stream=stream, frames=frames,
                      episode_start_ns=int(start * NS),
                      episode_end_ns=int(end * NS))


def test_grid_picks_the_latest_frame_at_or_before_each_tick():
    # 실제 카메라가 9.6 Hz 로 흔들린다 — 10 Hz 격자에 얹으면 가끔 같은 프레임을 두 번 쓴다.
    clock = _clock([0.0, 0.104, 0.209, 0.313, 0.418])
    picks = list(grid_frames(clock, fps=10, max_skew_sec=0.2))
    assert [i for _, i, _ in picks] == [0, 0, 1, 2, 3]
    assert all(skew < 0.2 for _, _, skew in picks)
    assert picks[0][0] == 0 and picks[1][0] == NS // 10


def test_a_gap_beyond_max_skew_is_refused_not_filled():
    clock = _clock([0.0, 0.1, 0.9])
    with pytest.raises(ExportError, match='video gap'):
        list(grid_frames(clock, fps=10, max_skew_sec=0.2))


def test_non_increasing_stamps_are_refused():
    clock = _clock([0.0, 0.1, 0.1])
    with pytest.raises(ExportError, match='strictly increasing'):
        list(grid_frames(clock, fps=10, max_skew_sec=0.2))


def test_bad_arguments_fail_before_touching_the_db():
    with pytest.raises(ExportError, match='no episodes'):
        export_lerobot_v3(None, [], out_dir='/tmp/x', fps=10)
    with pytest.raises(ExportError, match='fps'):
        export_lerobot_v3(None, [1], out_dir='/tmp/x', fps=0)


def test_a_gap_is_an_image_gap_error_and_still_an_export_error():
    clock = _clock([0.0, 0.1, 0.6, 0.7])
    with pytest.raises(ImageGapError) as info:
        list(grid_frames(clock, fps=10, max_skew_sec=0.2))
    assert isinstance(info.value, ExportError)
    assert info.value.skew_sec > 0.2


# ----- 시차 초과 에피소드만 빼고 계속한다 --------------------------------------
# lerobot · DB 없이 export 루프만 돌린다 — 데이터 접근 함수와 writer 를 가짜로 바꾼다.

class _FakeDataset:
    created = None

    def __init__(self, *_a, **_kw):          # 재읽기 — 쓴 행 수를 그대로 돌려준다
        self._n = _FakeDataset.created.meta.total_frames

    @classmethod
    def create(cls, *_a, **kw):
        ds = cls.__new__(cls)
        ds.features = kw.get('features')
        ds.states = []
        ds.meta = types.SimpleNamespace(total_frames=0, total_episodes=0)
        ds.frames_by_episode = []
        ds._pending = 0
        cls.created = ds
        return ds

    def add_frame(self, frame):
        self.states.append(tuple(frame['observation.state']))
        self._pending += 1
        self.meta.total_frames += 1

    def save_episode(self):
        self.frames_by_episode.append(self._pending)
        self._pending = 0
        self.meta.total_episodes += 1

    def finalize(self):
        pass

    def __len__(self):
        return self._n

    def __getitem__(self, i):
        return {}


class _FakeDecoder:
    def __init__(self, _path):
        pass

    def get(self, _index):
        return np.zeros((4, 4, 3), dtype=np.uint8)

    def close(self):
        pass


@pytest.fixture
def fake_env(monkeypatch):
    clocks = {1: _clock([0.0, 0.1, 0.6, 0.7]),            # 0.5 s 공백 — 제외 대상
              2: _clock([0.0, 0.1, 0.2, 0.3, 0.4])}
    label = types.SimpleNamespace(at=lambda t: (0.0, 0.0))
    grip = types.SimpleNamespace(one_hot=lambda t: (1.0, 0.0, 0.0))
    m = lerobot_v3
    monkeypatch.setattr(m, '_lerobot', lambda: _FakeDataset)
    monkeypatch.setattr(m, 'load_frame_clock', lambda conn, ep, topic=None: clocks[ep])
    monkeypatch.setattr(m, 'dataset_arm_joints', lambda *a, **kw: ('j1', 'j2'))
    monkeypatch.setattr(m, 'default_arm_joints', lambda *a, **kw: ('j1', 'j2'))
    monkeypatch.setattr(m, 'trajectory_joint_names', lambda conn, ep: ('j1', 'j2'))
    monkeypatch.setattr(m, 'episode_backend', lambda conn, ep: None)
    monkeypatch.setattr(m, 'load_joint_series', lambda *a, **kw: None)
    monkeypatch.setattr(m, '_build_label', lambda *a, **kw: BuiltLabel(label, 0, 0, 0, 1, ()))
    monkeypatch.setattr(m, 'load_gripper_width', lambda conn, ep: None)
    monkeypatch.setattr(m, 'gripper_width_known', lambda conn, ids: True)
    monkeypatch.setattr(m, 'load_gripper_commands', lambda conn, ep: grip)
    monkeypatch.setattr(m, 'qpos', lambda joints, widths, t: (0.0, 0.0, 0.04))
    monkeypatch.setattr(m, '_task_label', lambda conn, ep: 'task')
    monkeypatch.setattr(m, '_session_metadata', lambda conn, ep: {})
    monkeypatch.setattr(m, 'resolve_media', lambda path, roots: path)
    monkeypatch.setattr(m, '_ForwardDecoder', _FakeDecoder)
    monkeypatch.setattr(m.importlib.metadata, 'version', lambda name: '0.4.4')
    return clocks


def test_an_episode_over_the_skew_limit_is_excluded_and_the_rest_exported(fake_env, tmp_path):
    out = tmp_path / 'lr'
    result = export_lerobot_v3(None, [1, 2], out_dir=str(out), fps=10, max_skew_sec=0.2)
    assert result['kept'] == [2]
    assert [e['episode_id'] for e in result['excluded']] == [1]
    assert result['excluded'][0]['reason'] == 'image_gap'
    assert result['excluded'][0]['skew_sec'] > 0.2
    # 제외한 에피소드의 행은 한 줄도 들어가지 않았다.
    assert _FakeDataset.created.frames_by_episode == [result['frames']]
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['excluded'][0]['reason'] == 'image_gap'


def test_an_episode_without_usable_operations_is_excluded(fake_env, tmp_path, monkeypatch):
    """R1 이 없는 에피소드(servo · teleop)는 export 전체를 멈추지 않고 **그것만** 빠진다.

    남겨 두면 레이블이 내내 시작 자세라 "아무것도 하지 말라"를 정상처럼 가르친다.
    """
    label = types.SimpleNamespace(at=lambda t: (0.0, 0.0))
    monkeypatch.setattr(lerobot_v3, 'trajectory_joint_names',
                        lambda conn, ep: () if ep == 3 else ('j1', 'j2'))
    monkeypatch.setattr(lerobot_v3, '_build_label', lambda conn, ep, *a, **kw: BuiltLabel(
        label, 0, 0, 0, 0 if ep == 3 else 1, ()))
    fake_env[3] = _clock([0.0, 0.1, 0.2, 0.3, 0.4])
    out = tmp_path / 'lr'
    result = export_lerobot_v3(None, [3, 2], out_dir=str(out), fps=10, max_skew_sec=0.2)
    assert result['kept'] == [2]
    assert result['excluded'] == [{'episode_id': 3, 'reason': 'no_usable_operation'}]
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['excluded'][0]['reason'] == 'no_usable_operation'


def test_every_episode_over_the_limit_leaves_nothing(fake_env, tmp_path):
    with pytest.raises(ExportError, match='nothing to export'):
        export_lerobot_v3(None, [1], out_dir=str(tmp_path / 'lr'), fps=10, max_skew_sec=0.2)
    assert not (tmp_path / 'lr').exists()


class _CopyFilter:
    """변환 대신 표시를 붙여 쓴다 — 어디에 무엇을 썼는지 기록한다."""

    def __init__(self):
        self.calls = []

    def apply(self, src, dst, episode_id):
        self.calls.append((src, dst, episode_id))
        with open(dst, 'wb') as fp:
            fp.write(b'converted')
        return 1

    def describe(self):
        return {'method': 'fake'}


def test_media_filter_decodes_a_converted_copy_outside_the_tree(fake_env, tmp_path, monkeypatch):
    opened = []

    class _Recording(_FakeDecoder):
        def __init__(self, path):
            opened.append((path, open(path, 'rb').read()))

    monkeypatch.setattr(lerobot_v3, '_ForwardDecoder', _Recording)
    media = _CopyFilter()
    out = tmp_path / 'lr'
    result = export_lerobot_v3(None, [1, 2], out_dir=str(out), fps=10, max_skew_sec=0.2, media_filter=media)
    assert result['kept'] == [2]
    # 제외된 에피소드(1)는 변환하지 않는다 — 격자 검사가 먼저다.
    assert [c[2] for c in media.calls] == [2]
    assert opened == [(media.calls[0][1], b'converted')]
    # 변환본은 트리 밖에 만들었다가 지운다 — 데이터셋에도 manifest 에도 없다.
    assert not os.path.exists(media.calls[0][1])
    assert not str(media.calls[0][1]).startswith(str(out))
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['sim2real'] == {'method': 'fake'}
    assert not any(n.startswith('.rdfp-sim2real-') for n in os.listdir(tmp_path))


def test_without_media_filter_the_manifest_has_no_sim2real(fake_env, tmp_path):
    out = tmp_path / 'lr'
    export_lerobot_v3(None, [2], out_dir=str(out), fps=10, max_skew_sec=0.2)
    assert 'sim2real' not in json.loads((out / 'manifest.json').read_text())


def test_width_stays_in_the_state_when_known(fake_env, tmp_path):
    out = tmp_path / 'lr'
    export_lerobot_v3(None, [2], out_dir=str(out), fps=10, max_skew_sec=0.2)
    feature = _FakeDataset.created.features['observation.state']
    assert feature['names'] == ['j1', 'j2', 'gripper_width_m'] and feature['shape'] == (3,)
    assert all(len(s) == 3 for s in _FakeDataset.created.states)
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['state_names'] == ['j1', 'j2', 'gripper_width_m']
    assert 'state_notes' not in manifest


def test_width_is_dropped_when_no_episode_knows_it(fake_env, tmp_path, monkeypatch):
    """펑션베이 — 폭이 전부 NaN 이면 상태는 팔 관절만이고, 뺀 사실을 manifest 에 남긴다 (O-7)."""
    monkeypatch.setattr(lerobot_v3, 'gripper_width_known', lambda conn, ids: False)
    monkeypatch.setattr(lerobot_v3, 'qpos', lambda joints, widths, t: (0.1, 0.2, float('nan')))
    out = tmp_path / 'lr'
    result = export_lerobot_v3(None, [2], out_dir=str(out), fps=10, max_skew_sec=0.2)
    assert result['kept'] == [2]
    feature = _FakeDataset.created.features['observation.state']
    assert feature['names'] == ['j1', 'j2'] and feature['shape'] == (2,)
    assert set(_FakeDataset.created.states) == {(np.float32(0.1), np.float32(0.2))}
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['state_names'] == ['j1', 'j2']
    assert 'gripper_width_m omitted' in manifest['state_notes'][0]


def test_a_partly_unknown_width_still_stops_the_export(fake_env, tmp_path, monkeypatch):
    """일부 에피소드만 폭을 알면 차원을 유지하고, NaN 샘플은 지금처럼 거부한다."""
    monkeypatch.setattr(lerobot_v3, 'qpos', lambda joints, widths, t: (0.1, 0.2, float('nan')))
    with pytest.raises(ExportError, match='non-finite'):
        export_lerobot_v3(None, [2], out_dir=str(tmp_path / 'lr'), fps=10, max_skew_sec=0.2)


class _Cursor:
    def __init__(self, result):
        self.result, self.sql = result, None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def execute(self, sql, args):
        self.sql, self.args = sql, args

    def fetchone(self):
        return (self.result,)


def test_gripper_width_known_compares_against_nan_explicitly():
    cursor = _Cursor(False)
    conn = types.SimpleNamespace(cursor=lambda: cursor)
    assert lerobot_v3.gripper_width_known(conn, (3, 4)) is False
    # PostgreSQL 은 NaN = NaN 을 참으로 본다 — `width = width` 같은 관용구로는 못 거른다.
    assert "'NaN'::float8" in cursor.sql and cursor.args == ([3, 4],)


def test_an_episode_with_mixed_command_sources_is_excluded(fake_env, tmp_path, monkeypatch):
    """트윈 연산과 servo 가 같은 시간에 팔을 몬 에피소드는 NPZ 와 같은 사유로 빠진다 (P1b)."""
    label = types.SimpleNamespace(at=lambda t: (0.0, 0.0))
    monkeypatch.setattr(lerobot_v3, '_build_label', lambda conn, ep, *a, **kw: BuiltLabel(
        label, 0, 0, 0, 2, (), cross_source_overlap=1 if ep == 3 else 0))
    fake_env[3] = _clock([0.0, 0.1, 0.2, 0.3, 0.4])
    result = export_lerobot_v3(None, [3, 2], out_dir=str(tmp_path / 'lr'), fps=10,
                               max_skew_sec=0.2)
    assert result['kept'] == [2]
    assert result['excluded'] == [{'episode_id': 3, 'reason': 'mixed_command_sources',
                                   'count': 1}]


@pytest.mark.parametrize('perturbation, excluded', [
    ({'version': 1, 'masked_operations': ['op-p'], 'complete': True}, True),
    ({'version': 1, 'masked_operations': [], 'complete': False}, True),
    ({'version': 1, 'masked_operations': [], 'complete': True}, False)])
def test_a_perturbed_episode_cannot_go_into_lerobot(fake_env, tmp_path, monkeypatch,
                                                    perturbation, excluded):
    """프레임마다 행동 하나뿐이라 섭동 연산을 가릴 수 없다 — 그대로 넣으면 빗나간 동작이 학습된다.

    가릴 것이 없는 에피소드(확률로 깨끗하게 뽑힌 회차)는 그대로 들어간다.
    """
    fake_env[3] = _clock([0.0, 0.1, 0.2, 0.3, 0.4])
    monkeypatch.setattr(lerobot_v3, '_session_metadata',
                        lambda conn, ep: {'perturbation': perturbation} if ep == 3 else {})
    result = export_lerobot_v3(None, [3, 2], out_dir=str(tmp_path / 'lr'), fps=10,
                               max_skew_sec=0.2)
    if excluded:
        assert result['kept'] == [2]
        assert result['excluded'][0]['reason'] == 'perturbation_unsupported_by_format'
    else:
        assert result['kept'] == [3, 2]
