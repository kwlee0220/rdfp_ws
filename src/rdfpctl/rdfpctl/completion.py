"""bash 자동 완성 (rdfpctl 가이드 8.5절).

완성 스크립트는 후보를 박아 두지 않고 매번 `rdfpctl __complete` 에 묻는다 — 명령 표가 바뀌어도 낡지 않는다.
위치 인자 뒤는 하위 명령의 옵션이라 rdfpctl 이 모르므로 후보를 내지 않고, bash 가 파일 이름 완성으로 떨어진다
(`complete -o default`).
"""
from __future__ import annotations

from rdfpctl.commands import BUILTINS, TARGETS, find_target

_BASH = r'''# rdfpctl bash 자동 완성 — `source <(rdfpctl completion bash)`
_rdfpctl_complete() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    local IFS=$'\n'
    local words
    words=$(command rdfpctl __complete "${COMP_WORDS[@]:1:COMP_CWORD-1}" 2>/dev/null) || return 0
    COMPREPLY=($(compgen -W "$words" -- "$cur"))
}
complete -o default -F _rdfpctl_complete rdfpctl
'''


def bash_script() -> str:
    return _BASH


def candidates(words: list[str]) -> list[str]:
    """이미 친 단어(`rdfpctl` 다음부터, 지금 치는 단어는 빼고)에 이어질 후보."""
    words = list(words)
    while words and words[0] == '--dry-run':
        words.pop(0)
    if not words:
        return [t.name for t in TARGETS] + list(BUILTINS) + ['--dry-run', '--help']
    name, rest = words[0], words[1:]
    if name == 'help':
        return [t.name for t in TARGETS] if not rest else []
    if name == 'completion':
        return ['bash'] if not rest else []
    if name == 'doctor':
        return ['--db']
    target = find_target(name)
    if target is None:
        return []

    if rest and rest[0] in target.action_names:
        action, rest = target.action(rest[0]), rest[1:]
        head: list[str] = []
    elif target.default is not None:
        action = target.default
        # 아직 아무것도 안 쳤으면 동작 이름도 후보다 (`import` 다음의 `check`).
        head = target.action_names + ['--help'] if not rest else []
    else:
        return target.action_names + ['--help'] if not rest else []

    if len(rest) < len(action.positionals):
        pos = action.positionals[len(rest)]
        return head + (list(pos.choices) if pos.choices else [])
    return head
