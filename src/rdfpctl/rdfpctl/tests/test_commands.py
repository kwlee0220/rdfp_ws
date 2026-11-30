"""명령 표가 실제 워크스페이스와 맞는지 본다 — 하위 명령 이름이 바뀌었는데 표가 낡는 것을 막는다 (rdfpctl 가이드 10.3절)."""
from __future__ import annotations

import os
import re
from pathlib import Path

import pytest

from rdfpctl.commands import BACKENDS, BUILTINS, TARGETS, TWIN_IDS, Positional
from rdfpctl.workspace import find_workspace

WS = find_workspace(Path(__file__))
pytestmark = pytest.mark.skipif(WS is None, reason='rdfp workspace not found')


def _expansions(action):
    """위치 인자 선택지의 모든 조합으로 argv 를 편다 (선택지가 없는 인자는 표본 값)."""
    combos = [{'ws': str(WS)}]
    for pos in action.positionals:
        nxt = []
        for base in combos:
            if pos.choices is None:
                nxt.append(dict(base, **{pos.name: '1'}))
            else:
                for value, extra in pos.choices.items():
                    nxt.append(dict(base, **extra, **{pos.name: value}))
        combos = nxt
    return [[part.format(**values) for part in action.argv] for values in combos]


def _all_argvs():
    for target in TARGETS:
        for action in target.actions:
            for argv in _expansions(action):
                yield f'{target.name} {action.label}'.strip(), argv


def _console_scripts(pkg: str) -> set[str]:
    text = (WS / 'src' / pkg / 'setup.py').read_text(encoding='utf-8')
    return set(re.findall(r"['\"]([A-Za-z0-9_-]+)\s*=\s*[A-Za-z0-9_.]+:[A-Za-z0-9_]+['\"]", text))


def test_every_forwarded_target_exists():
    problems = []
    for label, argv in _all_argvs():
        head = argv[0]
        if head == 'ros2' and argv[1] == 'run':
            if argv[3] not in _console_scripts(argv[2]):
                problems.append(f'{label}: no console script {argv[2]}/{argv[3]}')
        elif head == 'ros2' and argv[1] == 'launch':
            if not (WS / 'src' / argv[2] / 'launch' / argv[3]).is_file():
                problems.append(f'{label}: no launch file {argv[2]}/{argv[3]}')
        elif head in ('python3', 'bash'):
            if not Path(argv[1]).is_file():
                problems.append(f'{label}: no file {argv[1]}')
        else:
            path = Path(head)
            if not path.is_file():
                problems.append(f'{label}: no file {head}')
            elif not os.access(path, os.X_OK):
                problems.append(f'{label}: {head} is not executable (run it through bash/python3 in the table)')
    assert not problems, '\n'.join(problems)


def test_rosbag_subcommands_are_known_to_rosbag_sh():
    text = (WS / 'scripts' / 'rosbag.sh').read_text(encoding='utf-8')
    for label, argv in _all_argvs():
        if argv[0].endswith('/rosbag.sh'):
            assert re.search(rf'(^|[\s|(]){re.escape(argv[1])}([|)])', text, re.M), f'{label}: rosbag.sh {argv[1]}'


def test_backends_have_profiles():
    for name in BACKENDS:
        assert (WS / 'src' / 'robot_control' / 'config' / 'backends' / f'{name}.yaml').is_file(), name


def test_twin_ids_are_shipped():
    for twin_id in TWIN_IDS:
        assert (WS / 'src' / 'robot_twin' / 'config' / 'twins' / f'{twin_id}.yaml').is_file(), twin_id


def test_mock_is_not_a_target():
    # 수집은 Isaac · 펑션베이만 한다 (rdfpctl 가이드 9.3절).
    assert not [b for b in BACKENDS if 'mock' in b]
    assert not [t for t in TWIN_IDS if 'mock' in t]


def test_names_are_unique_and_hyphenated():
    names = [t.name for t in TARGETS]
    assert len(names) == len(set(names))
    assert not set(names) & set(BUILTINS)
    for target in TARGETS:
        actions = target.action_names
        assert len(actions) == len(set(actions)), target.name
        assert sum(a.name is None for a in target.actions) <= 1, target.name
        for word in [target.name] + actions:
            assert '_' not in word, f'{word}: use hyphens (rdfpctl 가이드 9.2절)'


def test_templates_only_use_known_fields():
    for target in TARGETS:
        for action in target.actions:
            fields = {'ws'} | {p.name for p in action.positionals}
            for pos in action.positionals:
                if pos.choices:
                    for extra in pos.choices.values():
                        fields |= set(extra)
            for part in list(action.argv) + list(action.environ.values()):
                used = set(re.findall(r'{(\w+)}', part))
                assert used <= fields, f'{target.name} {action.label}: {used - fields}'


def test_positional_type():
    assert Positional('x', 'h').choices is None


def test_forwarded_ros2_run_commands_are_hyphenated():
    """rdfpctl 이 넘기는 `ros2 run` 명령도 하이픈 이름이다 (rdfpctl 가이드 9.2절). 패키지 이름은 예외다."""
    for label, argv in _all_argvs():
        if argv[:2] == ['ros2', 'run']:
            assert '_' not in argv[3], f'{label}: {argv[2]} {argv[3]}'


def test_legacy_underscore_names_stay_as_aliases():
    """옛 밑줄 이름은 지우지 않는다 — 별칭 진입점으로 남아 있어야 옛 스크립트 · 습관이 안 깨진다."""
    for pkg, new, old in (('rdfp', 'replay-gui', 'replay_gui'), ('rdfp_gui', 'dataset-gui', 'dataset_gui')):
        scripts = _console_scripts(pkg)
        assert {new, old} <= scripts, (pkg, scripts)
