"""에피소드 metadata 규약 — 기본값 합치기와 프로파일 값 (열린_결정.md R4).

ROS 없이 돈다 — 세션 노드 · launch · export 가 함께 쓰는 순수 함수다.
"""

from __future__ import annotations

import json

import pytest

from rdfp.episode_metadata import (DEMONSTRATION_SOURCES, merge_metadata, missing_keys, parse_object,
                                   profile_metadata)
from rdfp.dataset.export.writer import _manifest_extra


def test_caller_wins_and_defaults_fill_the_rest():
    merged = merge_metadata('{"scene": "a", "backend": "mine"}', {'backend': 'panda_isaac', 'host': 'h'})
    assert json.loads(merged) == {'scene': 'a', 'backend': 'mine', 'host': 'h'}


def test_without_defaults_the_caller_string_is_kept_byte_for_byte():
    assert merge_metadata('{"b":1,  "a":2}', {}) == '{"b":1,  "a":2}'
    assert merge_metadata('', {}) == ''


def test_empty_caller_gets_the_defaults():
    assert json.loads(merge_metadata('', {'backend': 'panda_mock'})) == {'backend': 'panda_mock'}


@pytest.mark.parametrize('bad', ['[]', '3', 'null', '{'])
def test_parse_object_rejects_non_objects(bad):
    with pytest.raises(ValueError, match='default_metadata'):
        parse_object(bad, what='default_metadata')


def test_missing_keys_lists_what_export_would_read_as_unknown():
    assert missing_keys('{"backend": "x"}') == ['demonstration_source']
    assert missing_keys('') == ['backend', 'demonstration_source']
    assert missing_keys('not json') == ['backend', 'demonstration_source']


def test_profile_without_backend_still_records_host_and_source():
    assert profile_metadata('', demonstration_source='leader_follower', host='h') == {
        'host': 'h', 'demonstration_source': 'leader_follower'}


def test_unknown_source_is_refused_at_launch_time():
    with pytest.raises(ValueError, match='demonstration_source'):
        profile_metadata('', demonstration_source='teleop', host='h')
    assert 'twin' in DEMONSTRATION_SOURCES


def test_functionbay_profile_carries_rate_scene_and_compensation():
    """펑션베이는 `publish_rate` · `sim_scene` · 그 씬의 보상 블록을 싣는다 — 속도 배율은 안 싣는다(R1 이 갖는다)."""
    pytest.importorskip('robot_control.backends')
    meta = profile_metadata('panda_functionbay', host='h')
    assert meta['backend'] == 'panda_functionbay'
    assert meta['publish_rate'] > 0
    assert meta['sim_scene']
    assert 'gravity_compensation' in meta
    assert 'velocity_scaling' not in meta


def test_jtc_profile_has_no_streaming_or_scene_keys():
    pytest.importorskip('robot_control.backends')
    meta = profile_metadata('panda_isaac', host='h')
    assert meta == {'host': 'h', 'backend': 'panda_isaac'}


def test_legacy_backend_name_is_recorded_under_its_current_name():
    pytest.importorskip('robot_control.backends')
    with pytest.warns(FutureWarning):
        assert profile_metadata('isaac', host='h')['backend'] == 'panda_isaac'


def test_manifest_extra_carries_the_selection():
    selection = {'result': None, 'demonstration_source': {'allowed': ['twin'], 'counts_before': {'twin': 1}}}
    assert _manifest_extra(None, selection) == {'selection': selection}
    assert _manifest_extra(None, None) == {}
