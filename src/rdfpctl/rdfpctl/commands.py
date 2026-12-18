"""명령 표 — `rdfpctl <대상> [<동작>] [<위치 인자>…] [<넘길 인자>…]` 가 무엇으로 넘어가는가.

도움말 · `--dry-run` · 자동 완성 · 시험이 모두 이 표 하나를 읽는다 (rdfpctl 가이드 9.4절).
표에 없는 일은 하지 않는다 — 인자를 다시 정의하지 않고, 위치 인자 뒤는 하위 명령에 그대로 넘긴다.

`argv` 의 각 조각은 `str.format` 틀이다. 쓸 수 있는 이름은 `ws`(워크스페이스 루트)와
위치 인자의 이름, 그리고 위치 인자 값이 고른 치환표(`Positional.choices` 의 값)의 키다.
"""
from __future__ import annotations

from typing import Optional

from dataclasses import dataclass, field

# 환경 종류 (rdfpctl 가이드 8.1.1절). `ws` 는 `.rdfprc` 를 source 한 뒤 넘기고, `-` 는 그대로 넘긴다.
ENV_WS = 'ws'
ENV_NONE = '-'

# 백엔드 · 트윈마다 ROS 도메인 프로파일 — `.ros2rc` 의 `ROS2_DOMAIN_PROFILE` 로 넘긴다(2026-12-17).
# 빈 값은 배포판 기본(Humble 31)이고, `functionbay` 는 41 이다. **명령이 백엔드를 고르면 도메인도
# 함께 고른다** — 셸에 남은 값이 아니라 명령이 정하므로, 펑션베이를 같은 LAN 의 다른 PC 가 쓰는
# 31 에 실수로 띄우지 않는다(rdfpctl 가이드 8.1.3절).
DOMAIN_PROFILE_ENV = 'ROS2_DOMAIN_PROFILE'

# 수집 백엔드 — mock 은 대상이 아니다 (rdfpctl 가이드 9.3절). 이름은 `config/backends/<이름>.yaml` 과 같다.
BACKENDS: dict[str, dict[str, str]] = {
    'panda_isaac': {'collect_script': 'run_collect_isaac.sh', 'domain_profile': ''},
    'panda_functionbay': {'collect_script': 'run_collect_functionbay.sh', 'domain_profile': 'functionbay'},
}

# 트윈 id — `config/twins/<id>.yaml` 과 같다. 도메인 프로파일은 그 트윈의 백엔드를 따른다.
TWIN_IDS: dict[str, dict[str, str]] = {
    'panda01': {'domain_profile': ''},
    'rdfp01': {'domain_profile': 'functionbay'},
}

_DOMAIN = {DOMAIN_PROFILE_ENV: '{domain_profile}'}

MAPPING_ACTIONS: dict[str, dict[str, str]] = {name: {} for name in ('list', 'register', 'unregister', 'drop')}


@dataclass(frozen=True)
class Positional:
    """동작이 받는 위치 인자 하나.

    `choices` 가 있으면 그 값만 받고, 값마다 `argv` 틀에 넣을 치환표를 갖는다.
    `None` 이면 무엇이든 받는다 (에피소드 id 처럼).
    """

    name: str
    help: str
    choices: Optional[dict[str, dict[str, str]]] = None


@dataclass(frozen=True)
class Action:
    """대상 아래 동작 하나. `name` 이 `None` 이면 대상의 기본 동작이다 (rdfpctl 가이드 6.3절)."""

    name: Optional[str]
    argv: tuple[str, ...]
    env: str
    summary: str
    positionals: tuple[Positional, ...] = ()
    # 넘기는 대상에 더할 환경 변수 (틀 — `argv` 와 같은 이름을 쓴다).
    environ: dict[str, str] = field(default_factory=dict)

    @property
    def label(self) -> str:
        return self.name or ''


@dataclass(frozen=True)
class Target:
    name: str
    summary: str
    actions: tuple[Action, ...]

    def action(self, name: Optional[str]) -> Optional[Action]:
        for act in self.actions:
            if act.name == name:
                return act
        return None

    @property
    def default(self) -> Optional[Action]:
        return self.action(None)

    @property
    def action_names(self) -> list[str]:
        return [act.name for act in self.actions if act.name is not None]


def _script(name: str) -> str:
    return '{ws}/scripts/' + name


BACKEND = Positional('backend', '수집 백엔드', BACKENDS)
TWIN_ID = Positional('id', '트윈 id', TWIN_IDS)

TARGETS: tuple[Target, ...] = (
    Target('sim', '시뮬레이터', (
        Action('isaac', (_script('run_isaac_sim.sh'),), ENV_WS, 'Isaac Sim 을 시작한다 (--gui | --headless)'),
    )),
    Target('stack', '로봇 스택', (
        Action('up', (_script('run_{backend}.sh'),), ENV_WS, '로봇 스택을 시작한다', (BACKEND,), environ=_DOMAIN),
        Action('down', (_script('kill_stack.sh'),), ENV_NONE, '스택을 종료한다 (--dry-run | --isaac | --ros)'),
        Action('nodes', (_script('list_rdfp_nodes.sh'),), ENV_WS, '실행 중인 rdfp 노드 목록'),
        Action('topics', (_script('list_rdfp_topics.sh'),), ENV_WS, '실행 중인 rdfp 토픽 목록'),
    )),
    Target('twin', '로봇 트윈 (REST 게이트웨이)', (
        Action('up', (_script('run_robot_twin.sh'), '--twin', '{id}'), ENV_WS, '트윈을 시작한다', (TWIN_ID,),
               environ=_DOMAIN),
    )),
    Target('collect', '수집', (
        Action('start', (_script('{collect_script}'),), ENV_WS,
               '수집 계층 + rosbag 녹화 (--with-stack 이면 스택까지)', (BACKEND,), environ=_DOMAIN),
        Action('layer', ('ros2', 'launch', 'rdfp', 'rdfp_collect.launch.py', 'backend:={backend}'), ENV_WS,
               '수집 계층만 (rosbag 없이)', (BACKEND,), environ=_DOMAIN),
    )),
    Target('teleop', '텔레오퍼레이션', (
        Action('keyboard', (_script('run_teleop_keyboard.sh'),), ENV_WS, '키보드 텔레오퍼레이션', (BACKEND,),
               environ={'TELEOP_BACKEND': '{backend}', **_DOMAIN}),
        Action('mirror', ('ros2', 'launch', 'rdfp', 'teleop_mirror.launch.py'), ENV_WS, '리더–팔로워 미러링'),
    )),
    Target('bag', 'rosbag', (
        Action('record', (_script('rosbag.sh'), 'record'), ENV_WS, '녹화한다 (Ctrl+C 로 끝낸다)'),
        Action('episodes', (_script('rosbag.sh'), 'list-episodes'), ENV_WS, 'bag 의 에피소드 목록'),
        Action('import', (_script('rosbag.sh'), 'export'), ENV_WS, 'bag 목록에서 선택한 에피소드만 DB 에 적재한다'),
        Action('topics', (_script('rosbag.sh'), 'list-topics'), ENV_WS, 'bag 의 토픽 목록'),
        Action('delete', (_script('rosbag.sh'), 'delete'), ENV_WS, '선택한 에피소드를 bag 에서 삭제한다'),
        Action('clear', (_script('rosbag.sh'), 'clear'), ENV_WS, '녹화가 끝난 bag 을 전부 삭제한다'),
    )),
    Target('import', '적재 (bag → DB)', (
        Action(None, (_script('rosbag.sh'), 'import'), ENV_WS, '적재 대기 중인 bag 전체를 적재한다'),
        Action('check', ('python3', _script('check_import.py')), ENV_WS, '적재 한 번의 결과를 점검한다'),
    )),
    Target('db', '데이터셋 DB', (
        Action('init', ('ros2', 'run', 'rdfp', 'init-db'), ENV_WS, '스키마를 만든다'),
        Action('stats', ('ros2', 'run', 'rdfp', 'stats'), ENV_WS, '테이블별 행 수'),
        Action('episodes', ('ros2', 'run', 'rdfp', 'list'), ENV_WS, '적재된 에피소드 목록'),
        Action('delete', ('ros2', 'run', 'rdfp', 'episode-delete'), ENV_WS, '에피소드를 삭제한다'),
        Action('mapping', ('ros2', 'run', 'rdfp', 'mapping', '{command}'), ENV_WS, '동적 매핑 관리',
               (Positional('command', '매핑 명령', MAPPING_ACTIONS),)),
        Action('clear', (_script('clear_dataset.sh'),), ENV_WS, 'DB 스키마를 비운다'),
    )),
    Target('recordings', '레코더 영상', (
        Action('prune', ('ros2', 'run', 'rdfp', 'recordings-prune'), ENV_WS,
               'DB 와 bag 어디에도 대응하지 않는 레코더 mp4 를 삭제한다'),
        Action('coverage', ('ros2', 'run', 'rdfp', 'coverage-check'), ENV_WS,
               '물체(scene_objects)가 영상 화면 안에 담겼는지 에피소드마다 잰다'),
    )),
    Target('data', '수집 데이터 전체', (
        Action('reset', ('bash', _script('reset_dataset.sh')), ENV_WS, 'DB · bag · 레코더 mp4 · 학습 샘플을 전부 삭제한다'),
    )),
    Target('export', '학습 샘플 내보내기', (
        Action(None, ('ros2', 'run', 'rdfp', 'export'), ENV_WS, '학습 샘플 트리를 만든다'),
    )),
    Target('replay', '에피소드 재생', (
        Action(None, ('ros2', 'run', 'rdfp', 'replay', '{episode_id}'), ENV_WS, '에피소드를 재생한다',
               (Positional('episode_id', '에피소드 id'),)),
    )),
    Target('gui', 'GUI', (
        Action('dataset', (_script('run_dataset_gui.sh'),), ENV_WS, '데이터셋 관리 GUI'),
        Action('replay', ('ros2', 'run', 'rdfp', 'replay-gui'), ENV_WS, '재생 GUI'),
    )),
)

# rdfpctl 이 직접 답하는 대상 — 표의 대상과 이름이 겹치면 안 된다.
BUILTINS: dict[str, str] = {
    'doctor': '환경 점검 (--db 면 DB 접속까지)',
    'completion': '자동 완성 스크립트를 출력한다 (bash)',
    'help': '명령 목록 · 대상별 동작',
}


def find_target(name: str) -> Optional[Target]:
    for target in TARGETS:
        if target.name == name:
            return target
    return None
