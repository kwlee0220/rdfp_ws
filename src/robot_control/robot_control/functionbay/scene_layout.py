"""`/scene/reset` 요청을 **시뮬레이터 설정 파일에 쓸 배치**로 바꾸고 검증한다 — ROS 없이.

펑션베이에는 런타임으로 물체를 옮기는 API 가 없어서, 리셋은 씬 설정의 floating 조인트 `origin`
(`<씬>_ms.json` · 옛 빌드는 `<씬>__floating_*_vm.xml`)을 고친 뒤 씬을 다시 시작하는 것이다
(`scene_state_node`). 그 파일에 쓴 값이 그대로
물리 배치가 되므로 **쓰기 전에 여기서 거른다** — 틀린 배치는 에러가 아니라 "구멍이 엉뚱한 데
있다"나 "peg 가 탁자를 뚫고 떨어진다"로 나타난다.

**높이는 노드가 정한다.** 고정물은 지금 높이(탁자 위)에 두고, peg 는 꽂힌 고정물의 바닥에
세운다(`바닥 + peg 높이/2`). 그래서 요청에서 쓰는 것은 xy 뿐이다 — 요청 z 가 0 이 아니면서
노드가 정한 값과 다르면, 호출자가 무언가를 띄우거나 묻을 수 있다고 믿는 것이므로 거부한다.

설계: `docs/backends/functionbay/펑션베이_고정물_배치_설계.md` §3.
"""

from __future__ import annotations

from typing import Optional

from dataclasses import dataclass
import math

#: peg 를 고정물 바닥에서 이만큼 띄워 놓는다 — 시뮬레이터 원본 배치(`0.028001`)와 같다.
#: 정확히 닿게 놓으면 첫 스텝에서 접촉을 풀며 튈 수 있다.
PEG_CLEARANCE = 1e-6
#: 요청 peg xy 가 고정물 중심에서 이만큼 안이면 그 고정물에 꽂는다 — 그 밖이면 거부한다.
PEG_SNAP_TOLERANCE = 0.001
#: 요청 z 를 "노드가 정한 높이와 같다"고 볼 허용치.
Z_TOLERANCE = 0.005
#: 자세는 회전 없음만 받는다(`|w| ≈ 1`).
ORIENTATION_TOLERANCE = 1e-6


class LayoutError(ValueError):
    """요청한 배치를 쓸 수 없다. 메시지가 그대로 서비스 응답이 된다."""


@dataclass(frozen=True)
class Limits:
    """노드가 받는 배치의 상한 — 레시피 범위와 별도로 노드가 갖는다(설계서 §4).

    2026-12-06 t1 실측: 네 모서리 모두 위에서 집고 꽂혔고 카메라 1 에 들어온다. x 0.65 는
    카메라 화면 윗변에 걸려 잘리므로 0.60 에서 끊는다. y 상한은 2026-12-07 새 카메라(베이스
    옆 +y 쪽에서 내려다본다)에 맞춰 0.40 으로 넓혔다 — x 0.35–0.52 · z 0.06–0.15 에서 닿았다.
    """

    x: tuple = (0.35, 0.60)
    y: tuple = (-0.25, 0.40)
    #: 고정물 발자국 사이에 남겨야 할 틈(m) — 손가락이 내려갈 자리.
    fixture_gap: float = 0.02


@dataclass(frozen=True)
class Requested:
    """요청 물체 하나 — `SceneObject` 에서 쓰는 값만."""

    name: str
    xyz: tuple
    quat: tuple          # (x, y, z, w)


def plan_layout(requested: list, fixtures, peg_name: str, peg_height: float,
                limits: Optional[Limits] = None) -> dict:
    """요청을 검증하고 `이름 → 쓸 xyz` 를 돌려준다.

    Args:
        requested: :class:`Requested` 목록 — **씬 전체**다(`ResetScene` 은 통째 교체).
        fixtures: 지금 고정물(`robot_control.scene.fixtures.FixtureSet`) — 형상과 지금 높이.
        peg_name: 조작 대상 이름(`peg`).
        peg_height: peg 높이(m) — 고정물 바닥 위에 세울 중심 높이를 정한다.

    Raises:
        LayoutError: 이름이 모자라거나 남거나, 기울었거나, 작업 영역 밖이거나, 고정물이
            겹치거나, peg 가 어느 고정물에도 꽂히지 않을 때.
    """
    limits = limits or Limits()
    expected = set(fixtures) | {peg_name}
    names = [r.name for r in requested]
    if not names:
        raise LayoutError('FunctionBay cannot clear the scene; send the full layout '
                          f'({sorted(expected)})')
    duplicates = sorted({n for n in names if names.count(n) > 1})
    if duplicates:
        raise LayoutError(f'object(s) listed twice: {duplicates}')
    unknown, missing = sorted(set(names) - expected), sorted(expected - set(names))
    if unknown:
        raise LayoutError(f'unknown object(s) {unknown}; this scene has {sorted(expected)}')
    if missing:
        raise LayoutError(f'missing object(s) {missing} — a reset replaces the whole scene, '
                          f'so every object must be placed')
    by_name = {r.name: r for r in requested}

    for r in requested:
        if not _is_identity(r.quat):
            raise LayoutError(f'{r.name}: only an upright placement (no rotation) is supported, '
                              f'got quaternion {tuple(round(v, 6) for v in r.quat)}')
        if not all(math.isfinite(v) for v in r.xyz):
            raise LayoutError(f'{r.name}: position must be finite, got {r.xyz}')

    plan: dict = {}
    for name in sorted(fixtures):
        r = by_name[name]
        x, y = r.xyz[0], r.xyz[1]
        if not (limits.x[0] <= x <= limits.x[1] and limits.y[0] <= y <= limits.y[1]):
            raise LayoutError(f'{name} at ({x:.3f}, {y:.3f}) is outside the workspace '
                              f'x {list(limits.x)} y {list(limits.y)}')
        z = float(fixtures[name].xyz[2])
        _check_z(name, r.xyz[2], z)
        plan[name] = (float(x), float(y), z)

    _check_gaps(plan, fixtures, limits.fixture_gap)

    peg = by_name[peg_name]
    host = _host_fixture(peg, plan)
    hx, hy, hz = plan[host]
    # 고정물이 옮겨 간 자리에서의 바닥. `floor_z` 는 부품 원점 기준 상대값이다.
    floor = hz + float(fixtures[host].geometry['floor_z'])
    z = floor + peg_height / 2.0 + PEG_CLEARANCE
    _check_z(peg_name, peg.xyz[2], z)
    plan[peg_name] = (hx, hy, z)
    return plan


def host_of(plan: dict, peg_name: str) -> Optional[str]:
    """계획에서 peg 가 꽂힌 고정물 이름."""
    px, py, _ = plan[peg_name]
    return next((n for n, (x, y, _) in plan.items()
                 if n != peg_name and abs(x - px) < 1e-12 and abs(y - py) < 1e-12), None)


def _is_identity(quat: tuple) -> bool:
    x, y, z, w = (float(v) for v in quat)
    return (abs(x) <= ORIENTATION_TOLERANCE and abs(y) <= ORIENTATION_TOLERANCE
            and abs(z) <= ORIENTATION_TOLERANCE and abs(abs(w) - 1.0) <= ORIENTATION_TOLERANCE)


def _check_z(name: str, requested: float, decided: float) -> None:
    """요청 z 는 0(정하지 않음)이거나 노드가 정한 높이여야 한다."""
    if requested != 0.0 and abs(requested - decided) > Z_TOLERANCE:
        raise LayoutError(f'{name}: z={requested:.4f} was requested but the height is fixed '
                          f'here ({decided:.4f}) — send 0 or that value')


def _check_gaps(plan: dict, fixtures, gap: float) -> None:
    """고정물 발자국(축 정렬 사각형) 사이에 `gap` 이상의 틈이 있는지 본다."""
    names = sorted(plan)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ea, eb = _extent(fixtures[a]), _extent(fixtures[b])
            dx, dy = abs(plan[a][0] - plan[b][0]), abs(plan[a][1] - plan[b][1])
            need_x, need_y = (ea[0] + eb[0]) / 2.0 + gap, (ea[1] + eb[1]) / 2.0 + gap
            if dx < need_x and dy < need_y:
                raise LayoutError(f'{a} and {b} are too close: centers {math.hypot(dx, dy):.3f} m '
                                  f'apart, need |dx| >= {need_x:.3f} or |dy| >= {need_y:.3f} '
                                  f'(footprints + {gap:.3f} m for the fingers)')


def _extent(fixture) -> tuple:
    extent = fixture.value('outer_extent_xy')
    if extent is None:
        # 발자국을 모르면 겹침을 판정할 수 없다 — 통과시키지 않는다.
        raise LayoutError(f'{fixture.name}: outer_extent_xy is unknown, cannot check overlap')
    return float(extent[0]), float(extent[1])


def _host_fixture(peg: Requested, plan: dict) -> str:
    """peg 요청 xy 가 가리키는 고정물. 어느 것의 중심에도 없으면 거부한다."""
    px, py = peg.xyz[0], peg.xyz[1]
    best = min(plan, key=lambda n: math.hypot(plan[n][0] - px, plan[n][1] - py))
    distance = math.hypot(plan[best][0] - px, plan[best][1] - py)
    if distance > PEG_SNAP_TOLERANCE:
        raise LayoutError(f'{peg.name} at ({px:.4f}, {py:.4f}) is not in a fixture — it can only '
                          f'start inside one (nearest {best} is {distance * 1000:.1f} mm away). '
                          'Starting on the table is not supported yet')
    return best


__all__ = ['LayoutError', 'Limits', 'PEG_CLEARANCE', 'Requested', 'host_of', 'plan_layout']
