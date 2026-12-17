"""에피소드 metadata 규약 — 시스템 기본값과 호출자 값을 합친다 (열린_결정.md R4).

`stop_episode` 의 ``metadata`` 는 호출자가 채운다. 그런데 호출자마다 넣는 것이 달라
(트윈 클라이언트는 `scene` · `seed`, `teleop_keyboard` 는 아무것도) 녹화 시점에만 알 수
있는 값이 teleop 에피소드에서 통째로 빠졌다. 그래서 **시스템이 기본값을 들고 있다가
종료 메시지에 합친다** — `session_control_node` 가 launch 파라미터 ``default_metadata``
로 받고, `rdfp_collect` 가 백엔드 프로파일에서 그 값을 만든다.

규칙 셋:

* **호출자가 이긴다**(`setdefault`). 사람이 일부러 덮어쓴 값을 시스템이 되돌리면 안 된다.
* **거부하지 않는다.** 에피소드는 이미 녹화됐으므로 종료를 막으면 고칠 방법이 없다 —
  빠진 키는 경고만 남긴다(R4.5 (다)).
* **없는 키는 '모름'이다.** 읽는 쪽이 기본값으로 바꾸면 안 된다(R4.6).

이 모듈은 ROS 를 import 하지 않는다 — 노드 · launch · export 가 함께 쓴다. `rdfp.session` 이 아니라
패키지 바로 아래에 두는 것도 그래서다(그 패키지는 `rclpy` 를 끌어온다).
"""

from __future__ import annotations

from typing import Any, Optional

import json
import socket

#: 시연 출처 키. `source` 는 robot-twin-client `collect.py` 가 '쌓을 물체 이름'으로 이미 쓴다.
DEMONSTRATION_SOURCE_KEY = 'demonstration_source'

#: 시연 출처 값. 트윈 연산 · 키보드 servo teleop · leader-follower 미러.
SOURCE_TWIN = 'twin'
SOURCE_TELEOP_KEYBOARD = 'teleop_keyboard'
SOURCE_LEADER_FOLLOWER = 'leader_follower'
DEMONSTRATION_SOURCES: tuple[str, ...] = (SOURCE_TWIN, SOURCE_TELEOP_KEYBOARD, SOURCE_LEADER_FOLLOWER)

#: 시연이 아닌 출처. 학습된 정책의 평가 롤아웃(robot-twin-client `robot-twin-eval --record`)이
#: 싣는다. 같은 키에 담는 것은 export 가 한 곳에서 거를 수 있게 하려는 것이다 — **export 는 이
#: 출처를 이름으로 적지 않으면 뺀다**(평가 롤아웃은 학습 데이터가 아니다). `rdfp_collect` 의
#: `demonstration_source` 기본값으로는 받지 않는다(이 노드가 붙는 수집 스택의 기본값이 아니다).
SOURCE_POLICY = 'policy'
NON_DEMONSTRATION_SOURCES: tuple[str, ...] = (SOURCE_POLICY,)

#: 키가 없는 에피소드를 export 필터에서 가리키는 이름. 실제 값으로는 쓰지 않는다.
SOURCE_UNKNOWN = 'unknown'

#: 중력 보상 주체 키 — 값은 `robot_control.functionbay.gravity_owner.OWNERS`.
GRAVITY_COMPENSATION_BY_KEY = 'gravity_compensation_by'


#: 종료 메시지에 없으면 경고하는 키. 없어도 종료는 성공한다.
EXPECTED_KEYS: tuple[str, ...] = ('backend', DEMONSTRATION_SOURCE_KEY)


def parse_object(text: str, *, what: str = 'metadata') -> dict:
    """JSON object 문자열을 dict 로. 빈 문자열은 빈 dict 다.

    Raises:
        ValueError: object 가 아닐 때 (배열 · 스칼라 · 깨진 JSON).
    """
    if not text:
        return {}
    try:
        value = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{what} is not valid JSON: {exc}') from None
    if not isinstance(value, dict):
        raise ValueError(f'{what} must be a JSON object, got {type(value).__name__}')
    return value


def merge_metadata(caller: str, defaults: dict) -> str:
    """호출자 metadata(JSON object 문자열)에 기본값을 `setdefault` 로 합친다.

    기본값이 없으면 호출자 문자열을 **그대로** 돌려준다 — 바이트까지 같아야 기존
    기록과 비교가 된다. 호출자 문자열은 이미 검증된 JSON object 여야 한다.
    """
    if not defaults:
        return caller
    merged = parse_object(caller)
    for key, value in defaults.items():
        merged.setdefault(key, value)
    return json.dumps(merged, ensure_ascii=False)


def missing_keys(metadata: str, expected: tuple[str, ...] = EXPECTED_KEYS) -> list[str]:
    """`expected` 중 metadata 에 없는 키. 깨진 JSON 이면 전부."""
    try:
        present = parse_object(metadata)
    except ValueError:
        present = {}
    return [key for key in expected if key not in present]


def profile_metadata(backend_name: str, *, demonstration_source: str = '',
                     host: Optional[str] = None) -> dict[str, Any]:
    """백엔드 프로파일에서 '녹화 시점에만 알 수 있는' 값을 뽑는다 (R4.4).

    * ``backend`` — 지금 이름(옛 이름을 주면 바꾼다).
    * ``host`` — 수집 호스트. 재현과 추적용.
    * ``publish_rate`` — JGPC 명령 스트리밍 주기(Hz). 프로파일에 있을 때만(펑션베이).
    * ``sim_scene`` · ``gravity_compensation`` — 씬을 고르는 백엔드(펑션베이)만. 보상
      블록은 그 씬의 **우리** 보상 설정을 그대로 싣는다(우리가 보상하지 않으면 ``None``).
    * ``gravity_compensation_by`` — 같은 백엔드만. **누가 보상했는가** — ``rdfp``(우리 스택) ·
      ``simulator``(벤더 솔버) · ``both``(이중 보상) · ``none``. ``gravity_compensation: None`` 만으로는
      "벤더가 보상했다"와 "아무도 안 했다"가 구분되지 않아 더했다(2026-12-14, Crisp 솔버도 벤더 보상이
      생겼다). 시뮬레이터 설정 DB 를 못 읽으면 **키를 싣지 않는다** — 없는 키는 '모름'이다(R4.6).
      이 키 이전의 에피소드도 '모름'이다(`r2` 는 그때도 벤더 보상이었다).

    **속도 배율은 싣지 않는다** — R1(`motion_trajectories.velocity_scaling`)이 연산마다
    갖고 있어 중복이면서 입도가 거칠다. 계획 파이프라인도 싣지 않는다 — 연산마다 다를
    수 있고 launch 는 모른다.

    `backend_name` 이 비면 백엔드 값 없이 ``host`` · 출처만 담는다.
    """
    meta: dict[str, Any] = {'host': host if host is not None else socket.gethostname()}
    if demonstration_source:
        if demonstration_source not in DEMONSTRATION_SOURCES:
            raise ValueError(f'unknown demonstration_source {demonstration_source!r}; '
                             f'expected one of {list(DEMONSTRATION_SOURCES)}')
        meta[DEMONSTRATION_SOURCE_KEY] = demonstration_source
    if not backend_name:
        return meta

    # 늦게 import 한다 — export 처럼 이 모듈의 상수만 쓰는 곳이 robot_control 을 끌어오지 않게.
    from robot_control.backends import get_backend

    backend = get_backend(backend_name)
    meta['backend'] = backend.name
    if backend.arm_command_publish_rate is not None:
        meta['publish_rate'] = backend.arm_command_publish_rate
    if backend.sim_scene:
        meta['sim_scene'] = backend.sim_scene
        meta['gravity_compensation'] = backend.value('motion', 'gravity_compensation')
        owner = gravity_owner_or_none(backend.name)
        if owner is not None:
            meta[GRAVITY_COMPENSATION_BY_KEY] = owner
    return meta


def gravity_owner_or_none(backend_name: str) -> Optional[str]:
    """중력 보상 주체. 시뮬레이터 설정 DB 를 못 읽으면 `None`(모름)."""
    from robot_control.functionbay import gravity_owner

    try:
        return gravity_owner.inspect(backend_name).owner
    except (OSError, ValueError):
        return None


__all__ = ['DEMONSTRATION_SOURCES', 'DEMONSTRATION_SOURCE_KEY', 'EXPECTED_KEYS', 'GRAVITY_COMPENSATION_BY_KEY',
           'SOURCE_LEADER_FOLLOWER', 'SOURCE_TELEOP_KEYBOARD', 'SOURCE_TWIN', 'SOURCE_UNKNOWN',
           'gravity_owner_or_none', 'merge_metadata', 'missing_keys', 'parse_object', 'profile_metadata']
