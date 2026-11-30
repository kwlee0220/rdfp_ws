"""레코더 mp4 자리(`image_recorder.output_dir`) 검증 테스트.

**빈 값이 조용히 지나가는 길을 막은 것을 고정한다.** `output_dir:` 처럼 값만 비면
`as_launch_str(None)` 이 문자열 `"None"` 을 만들어 레코더가 실행 위치의 `./None/` 에
녹화했고, `""` 은 레코더 노드만 기동에 실패했다 — 둘 다 launch 는 오류 없이 떴다.
"""

from __future__ import annotations

import copy
import pathlib

import pytest

pytest.importorskip('launch')

from launch import LaunchContext                                     # noqa: E402
from launch.utilities import perform_substitutions                   # noqa: E402

from robot_control.launch_helpers.image_pipeline import (            # noqa: E402
    declare_image_recorder_arguments,
    load_config,
    recorder_output_dir,
)

# robot_control/robot_control/tests/<this> -> 패키지 루트의 config/
SHIPPED_YAML = pathlib.Path(__file__).resolve().parents[2] / 'config' / 'image_pipeline.yaml'


@pytest.fixture
def shipped_config() -> dict:
    return load_config(str(SHIPPED_YAML))


def _with_output_dir(config: dict, value) -> dict:
    changed = copy.deepcopy(config)
    changed['image_recorder']['output_dir'] = value
    return changed


def _default_of(args, name: str) -> str:
    arg = next(a for a in args if a.name == name)
    return perform_substitutions(LaunchContext(), arg.default_value)


def test_shipped_yaml_has_a_usable_output_dir(shipped_config):
    assert recorder_output_dir(shipped_config).startswith('/')


def test_launch_default_is_the_validated_value(shipped_config):
    args = declare_image_recorder_arguments(shipped_config, include_auto_start=False)
    assert _default_of(args, 'image_recorder_output_dir') == recorder_output_dir(shipped_config)


def test_surrounding_whitespace_is_stripped(shipped_config):
    assert recorder_output_dir(_with_output_dir(shipped_config, '  /data/x  ')) == '/data/x'


def test_missing_key_raises_key_error(shipped_config):
    del shipped_config['image_recorder']['output_dir']
    with pytest.raises(KeyError):
        recorder_output_dir(shipped_config)


@pytest.mark.parametrize('value', [None, '', '   ', 123])
def test_empty_or_non_string_value_is_rejected(shipped_config, value):
    with pytest.raises(ValueError, match='output_dir'):
        recorder_output_dir(_with_output_dir(shipped_config, value))


def test_launch_does_not_turn_null_into_a_none_directory(shipped_config):
    # 고치기 전에는 여기서 기본값 "None" 이 만들어졌다.
    with pytest.raises(ValueError):
        declare_image_recorder_arguments(_with_output_dir(shipped_config, None))
