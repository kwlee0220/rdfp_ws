"""펑션베이 **중력 보상의 주체**를 판정한다 — 우리 스택인가, 시뮬레이터(벤더 솔버)인가.

`MMR-Build_261214` 부터 Crisp 솔버(`t1`)도 벤더가 보상한다(씬 `Gravity_Compensation.Use`). 벤더 모델은
우리 모델과 τ_g 가 같아(최대 차 1.8e-6 N·m) **둘 중 하나만** 켜면 결과가 같다. 문제는 짝이 어긋날 때다:

=============  ==================  =========================================================
주체            우리 프로파일 보상    씬 `Use`
=============  ==================  =========================================================
``rdfp``        블록                 false (또는 블록 없음)
``simulator``   ``null``             true
``both``        블록                 true  — **이중 보상**. 잔차 부호가 뒤집혀 horizontal j2 +0.0026 rad
``none``        ``null``             false — 처짐이 그대로 남는다(작업 영역 도달 오차 수 mm)
=============  ==================  =========================================================

`both` · `none` 은 **에러도 경고도 없이** "팔이 몇 mm 어긋난 곳에 선다"로만 나타난다(2026-12-14 인수에서
배포본 그대로 + 기존 프로파일이 `both` 였다). 그래서 기동 게이트(`readiness_gate`)와 게인 점검
(`fb_gains.py`)이 이 판정으로 거부하고, 에피소드 metadata 가 주체를 적는다(`rdfp.episode_metadata`).

**이 모듈은 `rclpy` 를 import 하지 않는다** — metadata 를 만드는 launch 와 스크립트가 쓴다.
"""

from __future__ import annotations

from typing import Optional

from dataclasses import dataclass

from robot_control.functionbay import sim_db

#: 주체 값. 에피소드 metadata `gravity_compensation_by` 에 그대로 실린다.
OWNER_RDFP = 'rdfp'
OWNER_SIMULATOR = 'simulator'
OWNER_BOTH = 'both'
OWNER_NONE = 'none'
OWNERS: tuple[str, ...] = (OWNER_RDFP, OWNER_SIMULATOR, OWNER_BOTH, OWNER_NONE)

#: 정상인 주체 — 정확히 한 쪽만 보상한다.
VALID_OWNERS: tuple[str, ...] = (OWNER_RDFP, OWNER_SIMULATOR)


def owner_of(ours: bool, simulator: bool) -> str:
    """두 설정에서 주체를 정한다."""
    if ours and simulator:
        return OWNER_BOTH
    if ours:
        return OWNER_RDFP
    if simulator:
        return OWNER_SIMULATOR
    return OWNER_NONE


@dataclass(frozen=True)
class GravityOwner:
    """판정 결과. `ok` 가 거짓이면 `message` 가 고치는 법까지 말한다."""

    owner: str
    scene: str
    database: str
    ours: bool
    simulator: bool

    @property
    def ok(self) -> bool:
        return self.owner in VALID_OWNERS

    @property
    def message(self) -> str:
        where = (f"scene {self.scene!r} solver Gravity_Compensation Use="
                 f"{'true' if self.simulator else 'false'} (simulator database {self.database}), "
                 f"profile sim_scenes.{self.scene}.motion.gravity_compensation "
                 f"{'set' if self.ours else 'null'}")
        if self.owner == OWNER_BOTH:
            return (f'Double gravity compensation: both the simulator solver and our stack compensate — '
                    f'{where}. Turn one off: set the scene Use to "false", or set the profile block '
                    'to null, then restart')
        if self.owner == OWNER_NONE:
            return (f'No gravity compensation: neither the simulator solver nor our stack compensates — '
                    f'{where}. Turn exactly one on, then restart')
        owner = 'our stack' if self.owner == OWNER_RDFP else 'the simulator solver'
        return f'Gravity compensation by {owner} — {where}'


def profile_compensates(backend: str = sim_db.BACKEND) -> bool:
    """우리 프로파일이 지금 씬에서 보상하는가 (`motion.gravity_compensation` 이 블록인가)."""
    from robot_control.backend_profiles import BACKEND_PROFILES

    profile = BACKEND_PROFILES.get(backend) or {}
    return bool((profile.get('motion') or {}).get('gravity_compensation'))


def inspect(backend: str = sim_db.BACKEND, database: Optional[str] = None,
            scene: Optional[str] = None) -> GravityOwner:
    """프로파일과 시뮬레이터 설정 DB 를 읽어 주체를 판정한다.

    `scene` 을 안 주면 프로파일 `sim_scene` 이다 — 시뮬레이터가 다른 씬으로 떴는지는 여기서 보지 않는다
    (그것은 `readiness_gate` 의 그리퍼 축 수 대조 몫이다).

    Raises:
        FileNotFoundError · ValueError: DB 가 없거나(드라이브 미장착 · 경로 오설정) 씬 파일을 못 읽을 때.
            **모름을 `none` 이나 `rdfp` 로 바꾸지 않는다** — 호출자가 경고하거나 키를 비운다.
    """
    from robot_control.backend_profiles import BACKEND_PROFILES

    profile = BACKEND_PROFILES.get(backend) or {}
    scene = scene or profile.get('sim_scene')
    if not scene:
        raise ValueError(f'{backend}: the profile selects no sim_scene — nothing to check')
    root = database or sim_db.database_root(backend)
    simulator = sim_db.solver_gravity_compensation(root, scene)
    ours = profile_compensates(backend)
    return GravityOwner(owner_of(ours, simulator), scene, root, ours, simulator)


__all__ = ['GravityOwner', 'OWNERS', 'OWNER_BOTH', 'OWNER_NONE', 'OWNER_RDFP', 'OWNER_SIMULATOR',
           'VALID_OWNERS', 'inspect', 'owner_of', 'profile_compensates']
