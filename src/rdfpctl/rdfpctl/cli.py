"""rdfpctl — 학습 데이터 작업의 통합 진입점.

구현을 다시 쓰지 않는다. 명령 표(`commands.py`)에서 넘기는 대상을 찾아 환경을 준비하고
`exec` 로 자기 자신을 그것으로 교체한다 — 그래서 PID 가 최종 프로세스(예: `ros2 bag record`)까지
유지되어 그 PID 로 보낸 SIGINT 가 녹화 프로세스에 닿고, 종료 코드도 그것의 것이다 (rdfpctl 가이드 8.2절).
"""
from __future__ import annotations

from typing import Optional

import os
import shlex
import sys
from dataclasses import dataclass, field
from pathlib import Path

from rdfpctl.commands import BUILTINS, ENV_WS, TARGETS, Action, Target, find_target
from rdfpctl.workspace import RC_NAME, find_workspace

PROG = 'rdfpctl'

# `ws` 환경의 실행 틀. `.rdfprc` 를 인자 없이 source 해야 한다 — bash 의 `source` 는 인자를 안 주면
# 지금 위치 인자를 넘기므로, 넘길 명령을 배열에 옮기고 `set --` 로 비운 뒤 부른다
# (안 비우면 `.ros2rc` 가 넘길 명령의 첫 인자를 ROS 배포판 이름으로 읽는다).
# `rdfp_env` 함수(`~/development/.devrc`)는 쓰지 않는다 — 같은 파일을 source 한 뒤 워크스페이스로 cd 하는데,
# rdfpctl 은 사용자의 작업 디렉터리를 지킨다 (상대 경로 인자가 그 디렉터리 기준이다).
WS_EXEC_SCRIPT = 'rc="$1"; shift; args=("$@"); set --; source "$rc" >/dev/null || exit $?; exec "${args[@]}"'


class UsageError(Exception):
    """사용법 오류 — 메시지를 내고 종료 코드 2 로 끝난다."""


@dataclass
class Invocation:
    """해석이 끝난 명령 하나 — 무엇을 어떤 환경에서 넘기는가."""

    target: Target
    action: Action
    argv: list[str]
    environ: dict[str, str] = field(default_factory=dict)

    @property
    def env(self) -> str:
        return self.action.env


def _format(template: str, values: dict[str, str]) -> str:
    return template.format(**values)


def resolve(target: Target, action: Action, rest: list[str], ws: Path) -> Invocation:
    """위치 인자를 고르고 넘길 argv 를 만든다. 나머지 인자는 손대지 않고 붙인다."""
    values: dict[str, str] = {'ws': str(ws)}
    rest = list(rest)
    for pos in action.positionals:
        if not rest or rest[0].startswith('-'):
            raise UsageError(f'{_usage(target, action)}\n  missing <{pos.name}>' + _choices_hint(pos))
        value = rest.pop(0)
        if pos.choices is not None:
            if value not in pos.choices:
                raise UsageError(f"unknown {pos.name} '{value}'" + _choices_hint(pos))
            values.update(pos.choices[value])
        values[pos.name] = value
    if rest and rest[0] == '--':
        rest.pop(0)
    argv = [_format(part, values) for part in action.argv] + rest
    environ = {key: _format(val, values) for key, val in action.environ.items()}
    return Invocation(target, action, argv, environ)


def _choices_hint(pos) -> str:
    if pos.choices is None:
        return ''
    return f" (choices: {', '.join(pos.choices)})"


def _usage(target: Target, action: Action) -> str:
    words = [PROG, target.name] + ([action.name] if action.name else [])
    words += [f'<{pos.name}>' for pos in action.positionals]
    return 'usage: ' + ' '.join(words) + ' [args…]'


def exec_argv(inv: Invocation, ws: Path) -> list[str]:
    """`execvp` 에 줄 argv. `ws` 환경이면 bash 를 거쳐 `.rdfprc` 를 켠 뒤 다시 exec 한다."""
    if inv.env == ENV_WS:
        return ['bash', '-c', WS_EXEC_SCRIPT, PROG, str(ws / RC_NAME)] + inv.argv
    return list(inv.argv)


def describe(inv: Invocation, ws: Path) -> str:
    """`--dry-run` 출력. 환경 변수의 값은 표에서 만든 것만 보인다 — 셸의 비밀 값(DSN 등)은 읽지도 않는다."""
    lines = [f'command : {shlex.join(inv.argv)}']
    if inv.environ:
        lines.append('environ : ' + ' '.join(f'{k}={shlex.quote(v)}' for k, v in inv.environ.items()))
    env = f'ws (source {ws / RC_NAME})' if inv.env == ENV_WS else '- (no setup)'
    lines.append(f'env     : {env}')
    lines.append(f'cwd     : {os.getcwd()}')
    return '\n'.join(lines)


def general_help() -> str:
    lines = [f'usage: {PROG} [--dry-run] <target> [<action>] [args…]', '', 'targets:']
    width = max(len(n) for n in [t.name for t in TARGETS] + list(BUILTINS)) + 2
    for target in TARGETS:
        actions = ' | '.join(target.action_names)
        if target.default is not None:
            actions = ('(default)' + (' | ' + actions if actions else ''))
        lines.append(f'  {target.name:<{width}}{target.summary} — {actions}')
    for name, summary in BUILTINS.items():
        lines.append(f'  {name:<{width}}{summary}')
    lines += ['', f"'{PROG} <target> --help' lists its actions. "
              f"'{PROG} <target> <action> --help' is the subcommand's own help.",
              "Options after the action belong to the subcommand; '--' passes the rest verbatim."]
    return '\n'.join(lines)


def target_help(target: Target, ws: Optional[Path]) -> str:
    lines = [f'{PROG} {target.name} — {target.summary}', '']
    root = ws or Path('<ws>')
    for act in target.actions:
        head = ' '.join([PROG, target.name] + ([act.name] if act.name else [])
                        + [f'<{p.name}>' for p in act.positionals])
        lines.append(f'  {head} [args…]')
        lines.append(f'      {act.summary}')
        sample = {'ws': str(root)}
        for pos in act.positionals:
            sample[pos.name] = f'<{pos.name}>'
            if pos.choices:
                lines.append(f"      <{pos.name}>: {', '.join(pos.choices)}")
                first = next(iter(pos.choices.values()))
                sample.update({k: f'<{k}>' for k in first})
        lines.append(f"      → {' '.join(_format(part, sample) for part in act.argv)}"
                     + ('' if act.env == ENV_WS else '   (no env setup)'))
    return '\n'.join(lines)


def parse(args: list[str]) -> tuple[bool, list[str]]:
    """전역 옵션(`--dry-run`)을 떼어 낸다. 대상 이름 앞에서만 읽는다 (rdfpctl 가이드 6.5절)."""
    dry_run = False
    while args and args[0] == '--dry-run':
        dry_run = True
        args = args[1:]
    return dry_run, args


def select(target: Target, rest: list[str]) -> tuple[Optional[Action], list[str]]:
    """동작을 고른다. 첫 인자가 동작 이름이면 그것, 아니면 기본 동작이다 (예약어 규칙, rdfpctl 가이드 6.3절)."""
    if rest and rest[0] in target.action_names:
        return target.action(rest[0]), rest[1:]
    if target.default is not None:
        return target.default, rest
    if rest:
        raise UsageError(f"unknown action '{rest[0]}' for '{target.name}' "
                         f"(actions: {', '.join(target.action_names)})")
    return None, rest


def main(argv: Optional[list[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    try:
        return _main(args)
    except UsageError as exc:
        print(f'{PROG}: {exc}', file=sys.stderr)
        return 2


def _main(args: list[str]) -> int:
    dry_run, args = parse(args)
    if not args or args[0] in ('-h', '--help'):
        print(general_help())
        return 0 if args else 2
    name, rest = args[0], args[1:]
    ws = find_workspace()

    if name == 'help':
        if rest and find_target(rest[0]) is not None:
            print(target_help(find_target(rest[0]), ws))
        else:
            print(general_help())
        return 0
    if name == '__complete':
        from rdfpctl.completion import candidates
        print('\n'.join(candidates(rest)))
        return 0
    if name == 'completion':
        from rdfpctl.completion import bash_script
        if rest != ['bash']:
            raise UsageError('usage: rdfpctl completion bash')
        print(bash_script())
        return 0
    if name == 'doctor':
        from rdfpctl.doctor import run_doctor
        return run_doctor(rest, ws)

    target = find_target(name)
    if target is None:
        names = [t.name for t in TARGETS] + list(BUILTINS)
        raise UsageError(f"unknown target '{name}' (targets: {', '.join(names)})")
    if rest and rest[0] in ('-h', '--help'):
        print(target_help(target, ws))
        return 0
    action, rest = select(target, rest)
    if action is None:
        print(target_help(target, ws), file=sys.stderr)
        return 2
    # 위치 인자를 받기 전의 --help 는 rdfpctl 이 답한다 — 넘길 대상이 아직 정해지지 않았다.
    if action.positionals and rest and rest[0] in ('-h', '--help'):
        print(target_help(target, ws))
        return 0
    if ws is None:
        print(f'{PROG}: workspace not found — run scripts/rdfpctl from the rdfp workspace '
              'or set RDFP_HOME', file=sys.stderr)
        return 1
    inv = resolve(target, action, rest, ws)
    if dry_run:
        print(describe(inv, ws))
        return 0
    if inv.env == ENV_WS and not (ws / RC_NAME).is_file():
        print(f'{PROG}: {ws / RC_NAME} not found — it sets up ROS and the data paths', file=sys.stderr)
        return 1
    argv = exec_argv(inv, ws)
    environ = dict(os.environ, **inv.environ)
    sys.stdout.flush()
    sys.stderr.flush()
    try:
        os.execvpe(argv[0], argv, environ)
    except OSError as exc:
        print(f'{PROG}: cannot run {argv[0]}: {exc}', file=sys.stderr)
        return 127
    return 0  # 도달하지 않는다
