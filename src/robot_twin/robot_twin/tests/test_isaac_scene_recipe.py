"""Isaac 트윈 설정의 `reset_scene` 레시피가 `isaac_scene.json` 과 어긋나지 않는가.

**두 곳에 적힌 값이라 조용히 갈라진다.** 트윈은 레시피대로 배치를 뽑아 `/scene/reset`
으로 보내고, `isaac_scene_state_node` 는 `isaac_scene.json` 과 대조해 **거부**한다 —
Isaac 은 물체를 만들거나 기하를 바꿀 수 없기 때문이다
(`docs/backends/isaac/isaac_scene_reset.md` §3).

거부는 런타임에만 드러나고, 그때는 수집 루프가 이미 돌고 있다. 그래서 여기서 묶는다.

`isaac_scene.json` 은 `robot_control` 패키지에 있으므로 소스 트리에서만 이 검사가
의미가 있다 — 없으면 건너뛴다.
"""

from __future__ import annotations

import json
import pathlib

import pytest

def _table_top_z() -> float:
    """탁자 상면 z (중심 z + 두께/2). 물체는 그 위에 반높이만큼 얹힌다.

    ⚠️ **여기에 숫자를 적지 않는다 — `isaac_scene.json` 에서 읽는다.** 한때
    `TABLE_TOP_Z = 0.4` 라는 상수였는데, 그러면 같은 값이 **세 곳**(씬 JSON · 트윈
    레시피 · 이 테스트)에 있게 되어 **탁자를 낮출 때 테스트가 함께 낡는다.** 그러면
    레시피만 안 고쳐도 통과해 버리고, 어긋남은 `isaac_scene_state_node` 가 배치를
    거부하는 런타임에야 드러난다 — 이 테스트가 막으려던 바로 그것이다
    (2026-09-20 에 0.4 → 0.3 으로 낮추면서 드러났다).
    """
    with open(_isaac_scene_json(), encoding='utf-8') as handle:
        scene = json.load(handle)
    table = next(o for o in scene['objects'] if o['name'] == 'table')
    return float(table['position'][2]) + float(table['dimensions'][2]) / 2.0


def _half_height(spec) -> float:
    """안착 z 를 정하는 반높이. **`size` 순서가 타입마다 다르다.**"""
    kind = spec.get('type', 'box')
    if kind == 'box':
        return float(spec['size'][2]) / 2.0          # [x, y, z]
    if kind == 'cylinder':
        return float(spec['size'][0]) / 2.0          # [높이, 반지름]
    raise AssertionError(f'{spec["name"]}: unsupported type {kind!r}')


def _footprint_half(spec) -> tuple:
    """탁자 위에서 차지하는 x·y 반폭.

    실린더는 **반지름 하나가 x·y 양쪽 반폭**이다 — `size[1]` 을 y 전용으로 쓰면
    폭을 절반으로 잘못 보고, 그러면 겹침·이탈 검사가 통과해 버린다.
    """
    kind = spec.get('type', 'box')
    if kind == 'box':
        return float(spec['size'][0]) / 2.0, float(spec['size'][1]) / 2.0
    if kind == 'cylinder':
        r = float(spec['size'][1])
        return r, r
    raise AssertionError(f'{spec["name"]}: unsupported type {kind!r}')


def _span(raw) -> tuple:
    """축 값이 숫자(고정)면 폭 0 인 구간으로, [최소, 최대] 면 그대로."""
    if isinstance(raw, (list, tuple)):
        return float(raw[0]), float(raw[1])
    return float(raw), float(raw)


def _twin_config_dir() -> pathlib.Path:
    # robot_twin/robot_twin/tests/<this> -> src/robot_twin/config
    return pathlib.Path(__file__).resolve().parents[2] / 'config' / 'twins'


def _isaac_scene_json() -> pathlib.Path:
    # src/robot_twin/robot_twin/tests/<this> -> src/robot_control/config/isaac_scene.json
    src = pathlib.Path(__file__).resolve().parents[3]
    return src / 'robot_control' / 'config' / 'isaac_scene.json'


def _load() -> tuple:
    from robot_twin.config import load_config

    twin_path = _twin_config_dir() / 'panda01.yaml'
    scene_path = _isaac_scene_json()
    if not twin_path.is_file() or not scene_path.is_file():
        pytest.skip('배포 설정이 없는 트리 (installed)')

    config = load_config(str(twin_path))
    with open(scene_path, encoding='utf-8') as handle:
        scene = json.load(handle)
    # 발행·리셋 대상은 `dynamic: true` 인 것뿐이다.
    stage = {o['name']: o for o in scene['objects'] if o.get('dynamic', False)}
    return config, stage


def _recipes(config) -> dict:
    from robot_twin.backends import scene_recipes

    return scene_recipes(config.operation('reset_scene'))


def test_isaac_config_exposes_reset_scene():
    """노드가 `/scene/reset` 을 여는데 연산이 없으면 수집 루프가 배치를 못 바꾼다."""
    config, _ = _load()
    op = config.operation('reset_scene')
    assert op is not None
    assert op.backend.get('service') == '/scene/reset'
    assert op.backend.get('service_type') == 'rdfp_msgs/srv/ResetScene'


def test_every_recipe_names_only_stage_objects():
    """Isaac 은 물체를 **만들 수 없다** — 스테이지에 없는 이름은 거부된다."""
    config, stage = _load()
    for scene_name, recipe in _recipes(config).items():
        for spec in recipe['objects']:
            assert spec['name'] in stage, (
                f"scene {scene_name!r}: {spec['name']!r} is not in isaac_scene.json "
                f'(dynamic objects: {sorted(stage)})')


def test_every_recipe_places_all_stage_objects():
    """빠뜨린 물체는 **이전 에피소드가 남긴 자리**에 그대로 있어 배치가 새어 나간다."""
    config, stage = _load()
    for scene_name, recipe in _recipes(config).items():
        named = {spec['name'] for spec in recipe['objects']}
        assert named == set(stage), (
            f'scene {scene_name!r} places {sorted(named)}, '
            f'stage has {sorted(stage)}')


def test_recipe_geometry_matches_the_stage():
    """기하가 다르면 노드가 거부한다 — Isaac 은 크기를 바꿀 수 없다."""
    config, stage = _load()
    for scene_name, recipe in _recipes(config).items():
        for spec in recipe['objects']:
            want = stage[spec['name']]
            assert spec['type'] == want['type'], f'{scene_name}/{spec["name"]}: type'
            size = [float(v) for v in spec['size']]
            dims = [float(v) for v in want['dimensions']]
            assert size == pytest.approx(dims), f'{scene_name}/{spec["name"]}: size'


def test_recipe_z_keeps_objects_on_the_table():
    """z 를 흔들면 물체가 공중에서 떨어지거나 테이블에 박힌다.

    테이블 상단에 **반높이만큼** 얹힌다 — 상면 0.3 기준으로 5 cm 블록은 0.325,
    높이 6 cm 실린더는 0.33 이다. 범위가 아니라 **고정값**이어야 하는 유일한 축이다.
    상면 값은 씬 JSON 에서 읽는다 (`_table_top_z`).
    """
    config, _ = _load()
    table_top = _table_top_z()
    for scene_name, recipe in _recipes(config).items():
        for spec in recipe['objects']:
            z = spec['z']
            assert isinstance(z, (int, float)), (
                f'{scene_name}/{spec["name"]}: z must be fixed, got {z!r}')
            want = table_top + _half_height(spec)
            assert float(z) == pytest.approx(want), (
                f'{scene_name}/{spec["name"]}: z={z} but resting on the table '
                f'({table_top}) would be {want}')


def _footprint_radius(spec) -> float:
    """탁자 위 발자국을 덮는 원의 반지름 — 상자는 반대각선, 실린더는 반지름이다."""
    import math

    half_x, half_y = _footprint_half(spec)
    return math.hypot(half_x, half_y) if spec.get('type', 'box') == 'box' else half_x


def test_sampled_blocks_do_not_overlap():
    """5 cm 블록끼리 파고들면 물리가 밀어내 배치가 레시피와 달라진다.

    각 물체의 x·y 범위를 **최악으로** 잡아(서로 마주보는 끝) 겹치는지 본다. 한 번
    뽑아 보는 것으로는 운 좋게 통과할 수 있다.

    레시피가 ``min_separation`` 을 두면(두 물체가 영역을 공유해 자리가 바뀔 수 있는 경우)
    범위로는 떨어뜨릴 수 없으므로, 그 거리가 **어느 방향에서도** 맞닿지 않을 만큼인지 본다 —
    상자는 yaw 로 돌아가므로 반폭이 아니라 반대각선으로 센다.
    """
    config, _ = _load()
    for scene_name, recipe in _recipes(config).items():
        specs = recipe['objects']
        gap = recipe.get('min_separation')
        for i, a in enumerate(specs):
            for b in specs[i + 1:]:
                if gap is not None:
                    need = _footprint_radius(a) + _footprint_radius(b)
                    assert float(gap) >= need, (
                        f'{scene_name}: min_separation {gap} < {need:.3f} — '
                        f'{a["name"]} and {b["name"]} can touch')
                    continue
                a_half = _footprint_half(a)
                b_half = _footprint_half(b)
                for axis, k in (('x', 0), ('y', 1)):
                    need = a_half[k] + b_half[k]
                    a_lo, a_hi = _span(a[axis])
                    b_lo, b_hi = _span(b[axis])
                    # 두 구간이 가장 가까워지는 거리. 겹치면 0 이다.
                    gap = max(0.0, max(a_lo - b_hi, b_lo - a_hi))
                    if gap >= need:
                        break       # 이 축만으로 떨어져 있으면 충분하다
                else:
                    raise AssertionError(
                        f'{scene_name}: {a["name"]} and {b["name"]} can overlap '
                        f'on every axis')


def test_sampled_blocks_stay_on_the_table_footprint():
    """x·y 를 흔들면 블록이 테이블 밖으로 나가 바닥으로 떨어진다.

    z 는 위에서 고정값으로 묶었지만 **x·y 는 범위 추출이라 최악값이 테이블을 넘을 수
    있다.** 넘으면 물리가 블록을 떨어뜨리고, `/scene/objects` 는 레시피와 다른 자리를
    말한다 — 실패가 배치 시점이 아니라 파지 시점에 드러난다.

    테이블 자체는 `dynamic: false` 라 `_load()` 의 stage 에 없다. 여기서만 필요하므로
    JSON 에서 직접 읽는다.
    """
    config, _ = _load()
    with open(_isaac_scene_json(), encoding='utf-8') as handle:
        scene = json.load(handle)
    table = next(o for o in scene['objects'] if o['name'] == 'table')
    tx, ty, _tz = table['position']
    tdx, tdy, _tdz = table['dimensions']
    bounds = {'x': (tx - tdx / 2.0, tx + tdx / 2.0), 'y': (ty - tdy / 2.0, ty + tdy / 2.0)}

    for scene_name, recipe in _recipes(config).items():
        for spec in recipe['objects']:
            for axis, k in (('x', 0), ('y', 1)):
                half = _footprint_half(spec)[k]
                lo, hi = _span(spec[axis])
                low, high = bounds[axis]
                assert lo - half >= low and hi + half <= high, (
                    f'{scene_name}/{spec["name"]}: {axis} range '
                    f'[{lo - half:.3f}, {hi + half:.3f}] leaves the table '
                    f'[{low:.3f}, {high:.3f}]')


# ----- 지정 위치 레시피 (`initial`) ------------------------------------------

def _stage_yaw_deg(obj) -> float:
    """씬 JSON 물체의 z축 회전(도). 자세가 z축 회전뿐이라는 전제다(탁자 위 물체)."""
    import math

    qx, qy, qz, qw = (float(v) for v in obj.get('orientation', [0.0, 0.0, 0.0, 1.0]))
    return math.degrees(2.0 * math.atan2(qz, qw))


def test_initial_recipe_puts_objects_where_the_stage_starts():
    """`initial` 은 **처음 배치**다 — 씬 JSON 의 자리와 같아야 한다.

    같은 값이 두 파일(씬 JSON · 트윈 레시피)에 있으므로, 씬 JSON 의 배치를 옮기고 레시피를
    안 고치면 '처음 배치로 되돌렸다'는 호출이 **다른 자리에 놓는다.** 오류가 아니라 그 배치를
    전제로 고정 좌표를 쓰는 프로그램이 빈 곳을 집는 것으로 드러난다.

    정육면체는 yaw 도 맞춘다(90° 대칭이라 그 나머지로 본다). 실린더는 회전 대칭이라 yaw 를
    보지 않는다 — 레시피 규칙상 주지 않는다.
    """
    config, stage = _load()
    recipes = _recipes(config)
    assert 'initial' in recipes, f'no fixed-layout recipe; declared: {sorted(recipes)}'
    for spec in recipes['initial']['objects']:
        want = stage[spec['name']]
        for axis, k in (('x', 0), ('y', 1), ('z', 2)):
            value = spec[axis]
            assert isinstance(value, (int, float)), (
                f'initial/{spec["name"]}: {axis} must be fixed, got {value!r}')
            assert float(value) == pytest.approx(float(want['position'][k])), (
                f'initial/{spec["name"]}: {axis}={value} but the stage starts at '
                f'{want["position"][k]}')
        if spec.get('type') == 'box':
            yaw = spec.get('yaw', 0.0)
            assert isinstance(yaw, (int, float)), f'initial/{spec["name"]}: yaw must be fixed'
            diff = (float(yaw) - _stage_yaw_deg(want)) % 90.0
            assert min(diff, 90.0 - diff) == pytest.approx(0.0, abs=0.5), (
                f'initial/{spec["name"]}: yaw={yaw} but the stage starts at '
                f'{_stage_yaw_deg(want):.1f} deg')


def test_initial_recipe_ignores_the_seed():
    """지정 위치는 seed 와 무관해야 한다 — 축 하나라도 범위면 '처음 배치'가 흔들린다."""
    from robot_twin.backends import _sample_scene

    config, _ = _load()
    recipe = _recipes(config)['initial']
    assert _sample_scene(recipe, 0) == _sample_scene(recipe, 12345)


def test_random_and_fixed_recipes_are_both_declared():
    """무작위 배치와 지정 위치 배치를 **둘 다** 고를 수 있어야 한다.

    무작위 레시피는 seed 에 따라 배치가 달라져야 한다 — 그렇지 않으면 이름만 무작위다.
    """
    from robot_twin.backends import _sample_scene

    config, _ = _load()
    recipes = _recipes(config)
    random_names = [name for name, recipe in recipes.items()
                    if _sample_scene(recipe, 0) != _sample_scene(recipe, 12345)]
    assert random_names, f'no randomized recipe; declared: {sorted(recipes)}'
    assert 'initial' not in random_names
