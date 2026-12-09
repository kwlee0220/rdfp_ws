#!/usr/bin/env python3

"""고정물(fixture) — **TF 에 없는, 안 움직이는 작업 대상물**의 위치와 형상.

    from robot_control.scene.fixtures import load_fixtures

    fixtures = load_fixtures('panda_functionbay')
    hole = fixtures['peg_hole']
    x, y, z = hole.entry_point()        # 구멍 입구 (panda_link0 기준)

**왜 `/scene/objects` 가 아닌가.** 그 채널은 **조작 대상 전용**이고 `SceneObject` 에는
고정물을 구분할 필드가 없다 (`fixture` 는 2026-09-01 에 삭제됐다). 여기 것을 실으면
모든 소비자에게 peg 과 똑같이 보인다. 게다가 값이 상수라 에피소드마다 기록할 이유가
없다 — 매 프레임 같은 숫자를 흘릴 뿐이다.

**왜 TF 가 아닌가.** 고정 프레임이므로 `/tf_static` 이 제자리처럼 보이지만, 그 토픽은
녹화 목록에 없어 **데이터셋에 안 남는다.** 넣으려면 로봇 링크 13개가 딸려 온다.

**위치와 형상의 출처가 다르다** (2026-12-06). 위치(`pose`)는 시뮬레이터가 실제로 읽는
씬 설정의 floating 조인트(`<씬>_ms.json` · 옛 빌드는 `<씬>__floating_*_vm.xml`)에서
(`robot_control.functionbay.sim_db`), 형상(`geometry`)은 메시에서
잰 값을 담은 JSON(`scene.fixtures_file`)에서 온다. 예전에는 위치도 JSON 에 옮겨 적었는데,
시뮬레이터 배치를 바꾸고 JSON 을 안 고치면 **팔이 옛 자리로 가서 peg 를 탁자에 놓았다.**
그래서 `load_fixtures()` 는 JSON 에 `pose` 가 있으면 거부한다(출처가 둘이 된다).

**이 모듈은 `rclpy` 를 import 하지 않는다** — 값만 읽는 도구와 launch 에서도 쓸 수 있어야
한다. 설계 근거: `docs/control/scene_objects_guide.md` ·
`docs/backends/functionbay/펑션베이_고정물_배치_설계.md`, 측정 출처는 JSON 의 `_comment`.
"""

from __future__ import annotations

from typing import Optional

import json
import math
import os

from robot_control.backend_profiles import BACKEND_PROFILES


class Fixture:
    """고정물 하나. **`geometry` 값은 부품 원점 기준 상대값**이라 여기서 합성한다."""

    def __init__(self, entry: dict, frame: str) -> None:
        self.name: str = entry['name']
        self.type: str = entry.get('type', '')
        self.source_body: Optional[str] = entry.get('source_body')
        self.frame = frame
        pose = entry.get('pose') or {}
        self.xyz: tuple = tuple(float(v) for v in pose.get('xyz', (0.0, 0.0, 0.0)))
        self.rpy: tuple = tuple(float(v) for v in pose.get('rpy', (0.0, 0.0, 0.0)))
        self._geometry: dict = {k: v for k, v in (entry.get('geometry') or {}).items()
                                if not k.startswith('_')}

    def __repr__(self) -> str:
        return f'Fixture({self.name!r}, xyz={self.xyz})'

    @property
    def geometry(self) -> dict:
        """부품 원점 기준 형상값. **절대 좌표가 아니다** — `absolute_z()` 로 옮긴다."""
        return dict(self._geometry)

    def value(self, key: str, default=None):
        return self._geometry.get(key, default)

    def absolute_z(self, key: str) -> float:
        """`geometry` 의 z 값을 `frame` 기준 절대 높이로.

        Raises:
            KeyError: 그 키가 없을 때. **0 으로 떨어뜨리지 않는다** — 없는 값을 바닥
                높이로 쓰면 팔이 탁자로 내려간다.
        """
        if key not in self._geometry:
            raise KeyError(f'{self.name}: geometry.{key} 가 없다 '
                           f'(있는 것: {sorted(self._geometry)})')
        if any(abs(angle) > 1e-9 for angle in self.rpy):
            # 지금 고정물은 전부 rpy=0 이다. 기울어진 것이 생기면 z 만 더하는 것이
            # 틀리므로, 조용히 틀리는 대신 여기서 막는다.
            raise NotImplementedError(
                f'{self.name}: rpy={self.rpy} — 기울어진 고정물의 z 합성은 미구현이다')
        return self.xyz[2] + float(self._geometry[key])

    def entry_point(self) -> tuple:
        """구멍/트레이 **입구의 중심** `(x, y, z)` — `frame` 기준."""
        return (self.xyz[0], self.xyz[1], self.absolute_z('entry_z'))

    def floor_point(self) -> tuple:
        """구멍 **바닥의 중심** `(x, y, z)` — `frame` 기준."""
        return (self.xyz[0], self.xyz[1], self.absolute_z('floor_z'))

    def depth(self) -> float:
        """입구에서 바닥까지 (m)."""
        return self.absolute_z('entry_z') - self.absolute_z('floor_z')

    def radial_clearance(self, peg_diameter: float) -> float:
        """peg 지름을 주면 **한쪽 반경 여유** (m). 음수면 안 들어간다."""
        inner = self.value('inner_diameter')
        if inner is None:
            raise KeyError(f'{self.name}: geometry.inner_diameter 가 없다')
        return (float(inner) - float(peg_diameter)) / 2.0

    def top_z(self) -> float:
        """**손끝이 닿는 윗면**의 높이 — 구멍·트레이는 입구면이다.

        물체가 이 고정물에 꽂혀 있으면 물체의 바닥은 고정물 **속**에 있으므로, 손끝이
        내려갈 수 있는 한계는 물체 바닥이 아니라 이 면이다.
        """
        return self.absolute_z('entry_z')

    def covers_xy(self, x: float, y: float) -> Optional[bool]:
        """이 고정물이 `(x, y)` 를 덮는가. **발자국을 모르면 `None`** 이다.

        `None` 을 `False` 로 뭉개면 안 된다 — "안 덮는다"와 "모른다"는 다르고, 뒤를
        모르는 채로 손끝을 내리면 그대로 부딪힌다. 호출자가 경고할 수 있게 구분한다.
        """
        extent = self.value('outer_extent_xy')
        if extent is None:
            return None
        half_x, half_y = float(extent[0]) / 2.0, float(extent[1]) / 2.0
        return abs(x - self.xyz[0]) <= half_x and abs(y - self.xyz[1]) <= half_y


class FixtureSet(dict):
    """이름 → :class:`Fixture`. 모르는 이름은 **거부한다.**"""

    def __init__(self, fixtures: dict, frame: str, path: str) -> None:
        super().__init__(fixtures)
        self.frame = frame
        self.path = path

    def __missing__(self, key):
        raise KeyError(f'{key!r} 라는 고정물이 없다 — {self.path} 에 있는 것: '
                       f'{sorted(self)}')

    def floor_at(self, x: float, y: float, table_z: float = 0.0) -> tuple:
        """`(x, y)` 에서 **손끝이 닿는 실효 바닥** — `(높이, 근거 이름, 판정불가 목록)`.

        탁자면(`table_z`)에서 시작해 그 점을 덮는 고정물의 윗면 중 가장 높은 것을 쓴다.
        **물체 자체의 바닥으로 판단하면 안 된다** — 구멍에 꽂힌 peg 은 바닥이 구멍 속
        (z=+0.003)이지만 손끝이 실제로 닿는 면은 구멍 상면(z=+0.028)이라, 그대로 내리면
        칼라를 15 mm 파고든다 (2026-09-10 실측).

        세 번째 값은 **발자국을 몰라 판정하지 못한 고정물** 이름들이다. 비어 있지 않으면
        반환된 바닥이 낙관적일 수 있으므로 호출자가 경고한다.
        """
        floor_z, source, unknown = float(table_z), None, []
        for fixture in self.values():
            covered = fixture.covers_xy(x, y)
            if covered is None:
                unknown.append(fixture.name)
                continue
            if covered and fixture.top_z() > floor_z:
                floor_z, source = fixture.top_z(), fixture.name
        return floor_z, source, unknown


def as_payload(fixtures: 'FixtureSet') -> dict:
    """`FixtureSet` 을 **JSON 으로 나갈 수 있는 평범한 값**으로 편다.

    트윈의 `fixtures` 상태 변수가 이것을 그대로 싣는다. 여기 두는 것은 좌표 합성을
    아는 쪽이 이 모듈이기 때문이다 — 트윈이 `geometry` 를 직접 읽으면 부품 원점
    기준값을 절대 좌표로 착각하게 된다.

    **모르는 값은 키를 뺀다 — `null` 이나 0 을 넣지 않는다.** `peg_tray` 는 안쪽을
    아직 안 재서 `floor_point` · `depth` · `inner_diameter` 가 없는데, 0 으로 채우면
    "바닥이 탁자면"이라는 **거짓말**이 되어 손끝이 그대로 내려간다. 없는 키를 만난
    호출자는 모른다는 것을 알게 된다.
    """
    entries: dict = {}
    for name in sorted(fixtures):
        f = fixtures[name]
        item: dict = {'name': f.name, 'type': f.type,
                      'position': dict(zip('xyz', f.xyz))}
        if f.source_body:
            item['source_body'] = f.source_body
        if 'entry_z' in f.geometry:
            item['entry_point'] = dict(zip('xyz', f.entry_point()))
        if 'floor_z' in f.geometry:
            item['floor_point'] = dict(zip('xyz', f.floor_point()))
            if 'entry_z' in f.geometry:
                item['depth'] = f.depth()
        if f.value('inner_diameter') is not None:
            item['inner_diameter'] = float(f.value('inner_diameter'))
        if f.value('outer_extent_xy') is not None:
            item['outer_extent_xy'] = [float(v) for v in f.value('outer_extent_xy')]
        entries[name] = item
    return {'frame': fixtures.frame, 'fixtures': entries}


def fixtures_path(backend: str) -> Optional[str]:
    """백엔드 프로파일의 `scene.fixtures_file` 을 절대 경로로. 없으면 `None`."""
    from robot_control.backends import get_backend

    return get_backend(backend).share_path(
        (BACKEND_PROFILES[backend].get('scene') or {}).get('fixtures_file'))


def load_fixtures(backend: str) -> FixtureSet:
    """백엔드의 고정물 정의를 읽는다 — 형상은 JSON, **위치는 시뮬레이터 설정 DB** 에서.

    부를 때마다 파일을 다시 읽는다(캐시하지 않는다) — 배치는 `/scene/stop` → `/scene/start`
    사이에 바뀔 수 있다.

    Raises:
        FileNotFoundError: 프로파일에 `scene.fixtures_file` 이 없거나 파일이 없을 때, 또는
            시뮬레이터 설정 DB 를 찾지 못할 때. **빈 집합도, JSON 의 옛 위치도 돌려주지
            않는다** — 그러면 "고정물이 없는 백엔드"와 "설정이 빠진 백엔드"가 구별되지 않고,
            옛 위치는 팔을 엉뚱한 곳으로 보낸다.
        ValueError: JSON 에 `pose` 가 남아 있거나, 고정물의 `source_body` 가 씬에 없거나,
            그 물체가 `static` 이 아닐 때.
    """
    path = _definition_path(backend)
    return load_fixtures_file(path, poses=simulator_poses(backend, path))


def load_fixtures_at(backend: str, poses: dict) -> FixtureSet:
    """위치는 **주어진 값**으로, 형상은 백엔드의 정의 파일로 합친다.

    `/scene/fixtures` 를 받은 쪽(트윈)이 쓴다 — 위치는 그 토픽이 정본이고, 형상은
    배치와 무관해 토픽에 싣지 않는다. 정의 파일의 고정물마다 위치가 있어야 한다.

    Args:
        poses: `이름 → (xyz, rpy)`.

    Raises:
        FileNotFoundError: 정의 파일이 없을 때.
        ValueError: 정의 파일의 고정물 중 `poses` 에 없는 것이 있을 때 — 빠진 고정물을
            조용히 원점에 두지 않는다.
    """
    return load_fixtures_file(_definition_path(backend), poses=poses)


def _definition_path(backend: str) -> str:
    path = fixtures_path(backend)
    if not path:
        raise FileNotFoundError(
            f'{backend}: 프로파일에 scene.fixtures_file 이 없다 — 고정물 정의가 없는 '
            '백엔드이거나 아직 안 적은 것이다')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{backend}: {path} 가 없다 (colcon build 를 다시 돌렸나?)')
    return path


def simulator_poses(backend: str, path: str) -> dict:
    """정의 파일의 고정물마다 시뮬레이터 설정 DB 의 위치를 찾아 `이름 → (xyz, rpy)` 로."""
    from robot_control.functionbay import sim_db

    with open(path, encoding='utf-8') as handle:
        raw = json.load(handle)
    scene = BACKEND_PROFILES[backend].get('sim_scene')
    if not scene:
        raise ValueError(f'{backend}: 프로파일에 sim_scene 이 없다 — 어느 씬의 배치를 읽을지 모른다')
    database = sim_db.database_root(backend)
    active = sim_db.active_scene(database)
    if active and active != scene:
        # 솔버가 다른 씬을 쓰고 있으면 그 씬의 배치가 실제 배치다 — 우리 씬 파일을 읽으면
        # 틀린 위치를 그럴듯하게 돌려준다.
        raise ValueError(f'{backend}: 프로파일 sim_scene 은 {scene!r} 인데 시뮬레이터 '
                         f'SolverConfig 는 {active!r} 다 ({database})')
    joints = sim_db.read_floating_joints(database, scene)
    poses: dict = {}
    for entry in raw.get('fixtures', []):
        name, body = entry.get('name'), entry.get('source_body')
        if not body:
            raise ValueError(f'{path}: {name!r} 에 source_body 가 없다 — 시뮬레이터의 어느 '
                             '물체인지 몰라 위치를 읽을 수 없다')
        joint = joints.get(body)
        if joint is None:
            raise ValueError(f'{path}: {name!r} 의 source_body {body!r} 가 씬 {scene!r} 에 '
                             f'없다 (있는 것: {sorted(joints)})')
        if not joint.static:
            raise ValueError(f'{joint.path}: {body!r} 가 static 이 아니다 — 움직이는 물체는 '
                             '고정물이 될 수 없다(시뮬레이터가 TF 로 위치를 낸다)')
        poses[name] = (joint.xyz, joint.rpy)
    return poses


def load_fixtures_file(path: str, poses: Optional[dict] = None) -> FixtureSet:
    """정의 파일 하나를 읽는다. 프로파일을 거치지 않으므로 테스트·도구가 쓴다.

    Args:
        poses: `이름 → (xyz, rpy)`. 주면 위치를 여기서 채우고, 이때 파일에 `pose` 가 있으면
            **거부한다**(출처가 둘이 된다). 안 주면 파일의 `pose` 를 쓴다 — 합성 정의로
            시험할 때다.
    """
    with open(path, encoding='utf-8') as handle:
        raw = json.load(handle)
    frame = raw.get('frame', 'panda_link0')
    entries: dict = {}
    for entry in raw.get('fixtures', []):
        if poses is not None:
            if 'pose' in entry:
                raise ValueError(f'{path}: {entry.get("name")!r} 에 pose 가 있다 — 위치는 '
                                 '시뮬레이터 설정 DB 가 정본이므로 JSON 에서 지운다')
            if entry.get('name') not in poses:
                raise ValueError(f'{path}: {entry.get("name")!r} 의 위치가 없다')
            xyz, rpy = poses[entry['name']]
            entry = {**entry, 'pose': {'xyz': list(xyz), 'rpy': list(rpy)}}
        fixture = Fixture(entry, frame)
        if fixture.name in entries:
            raise ValueError(f'{path}: 고정물 이름이 중복이다 — {fixture.name!r}')
        entries[fixture.name] = fixture
    return FixtureSet(entries, frame, path)


def describe(backend: str) -> str:
    """사람이 읽을 요약. `fb_fixtures.py` 와 테스트가 쓴다."""
    fixtures = load_fixtures(backend)
    from robot_control.functionbay import sim_db

    lines = [f'{backend} 고정물 ({fixtures.frame} 기준) — 형상 {fixtures.path}',
             f'  위치 출처: {sim_db.database_root(backend)} '
             f'(씬 {BACKEND_PROFILES[backend].get("sim_scene")})']
    for name in sorted(fixtures):
        f = fixtures[name]
        lines.append(f'  {name} ({f.type}, body={f.source_body})')
        lines.append(f'    원점  ({f.xyz[0]:+.4f}, {f.xyz[1]:+.4f}, {f.xyz[2]:+.4f})'
                     f'  rpy {tuple(round(math.degrees(a), 1) for a in f.rpy)}°')
        if 'entry_z' in f.geometry:
            x, y, z = f.entry_point()
            lines.append(f'    입구  ({x:+.4f}, {y:+.4f}, {z:+.4f})')
        if 'floor_z' in f.geometry:
            x, y, z = f.floor_point()
            lines.append(f'    바닥  ({x:+.4f}, {y:+.4f}, {z:+.4f})   깊이 '
                         f'{f.depth() * 1000:.1f} mm')
        if f.value('inner_diameter') is not None:
            lines.append(f'    안지름 {f.value("inner_diameter") * 1000:.2f} mm')
    return '\n'.join(lines)


__all__ = ['Fixture', 'FixtureSet', 'as_payload', 'describe', 'fixtures_path', 'load_fixtures',
           'load_fixtures_at', 'load_fixtures_file', 'simulator_poses']
