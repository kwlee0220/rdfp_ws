"""펑션베이 시뮬레이터 **설정 DB**(`MMR_Database`)의 씬 배치를 읽고 쓴다.

    from robot_control.functionbay import sim_db

    database = sim_db.database_root()                      # 프로파일 → MMR_Database
    joints = sim_db.read_floating_joints(database, 't1')   # 링크 이름 → FloatingJoint
    joints['peg_hole_round_16'].xyz                        # (0.5, 0.0, 0.003)

**물체 배치의 정본은 여기다** — 씬 설정의 floating 조인트 `origin`(json 씬은
`ModelSystem/<씬>_ms.json`, 옛 빌드는 `VariableModel/<씬>__floating_<n>_vm.xml` 의
`<origin xyz rpy>`)이 시뮬레이터가 실제로 읽는 값이고, 고친 뒤 `/scene/stop` →
`/scene/start` 만 하면 물리와 화면에 함께 반영된다(vm.xml 2026-12-06 `MMR-Build_261002`,
json 2026-12-08 `MMR-Build_261125` 실측, 둘 다 `t1`). 예전에는 같은 값을 `config/functionbay_fixtures.json` 에 손으로 옮겨 적었고, 한쪽만
고쳐지면 팔이 옛 자리로 갔다 — 그래서 위치는 이 모듈로만 읽는다.

**`MMR-Build_261120` 부터 씬 설정이 `ModelSystem/<씬>_ms.json` 하나로 바뀌었다** —
`VariableModel/` 폴더가 없다. 이 모듈은 그 씬의 vm.xml 이 없으면 json 에서 같은 값을 읽고
쓴다(floating 조인트는 `Assembly.Joint` 의 `BlockName: floating` 블록, 게인은
`Force` 의 `JointDriver` 블록 + `ConstantModel/controls/joint_parameters_*.json`). 시뮬레이터는
json 을 **모델 로드 때** 가상 vm.xml 로 바꿔 쓰지만(`JSON → 가상 XML 변환`), floating 조인트의
`origin` 은 json 을 고친 뒤에도 `/scene/stop` → `/scene/start` 만으로 반영된다(`/scene/reset` 이
peg 착석까지 확인하고 `COMPLETED`, 약 10 s).
차트 · 카메라 같은 다른 항목이 그것만으로 다시 읽히는지는 재지 않았다.

**좌표계는 `panda_link0` 다.** `Fixed` 조인트(json 블록 · 옛 `<씬>__Fixed_1_vm.xml`)가 `panda_link0` 를 `ground` 원점에
`xyz 0 0 0 · rpy 0 0 0` 으로 고정하기 때문이다. :func:`read_floating_joints` 가 이것을
확인하고, 어긋나면 값을 돌려주지 않는다 — 조용히 쓰면 모든 고정물이 그만큼 밀린다.

**이 모듈은 `rclpy` 를 import 하지 않는다** — 고정물 로더(`robot_control.scene.fixtures`)
와 진단 스크립트(`fb_gains` · `fb_wait_chart`)가 ROS 없이 쓴다.

설계: `docs/backends/functionbay/펑션베이_고정물_배치_설계.md` §2.1.
"""

from __future__ import annotations

from typing import Optional

from dataclasses import dataclass
import json
import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET

#: `MMR_Database` 경로를 덮어쓰는 환경 변수 — 프로파일의 `simulator.database_dir` 보다 이긴다.
DATABASE_ENV = 'FB_MMR_DATABASE'
#: 백엔드 이름 — 프로파일에서 `simulator.database_dir` 을 읽는다.
BACKEND = 'panda_functionbay'
#: 로봇 베이스 링크. `Fixed` 조인트가 이 링크를 `ground` 원점에 붙여야 좌표계가 같다.
BASE_LINK = 'panda_link0'

_BOM = b'\xef\xbb\xbf'
_FLOATING_FILE = re.compile(r'^(?P<scene>.+?)__floating_(?P<index>\d+)_vm\.xml$')
_FIXED_FILE = re.compile(r'^(?P<scene>.+?)__Fixed_\d+_vm\.xml$')
_ORIGIN_TAG = re.compile(r'<origin\b[^>]*>')
_XYZ_ATTR = re.compile(r'\bxyz="[^"]*"')
_RPY_ATTR = re.compile(r'\brpy="[^"]*"')


@dataclass(frozen=True)
class FloatingJoint:
    """floating 조인트 하나 — 물체 하나를 `world` 에 놓는다. `path` 는 그 조인트가 든 파일
    (json 씬은 `<씬>_ms.json`, 옛 빌드는 `<씬>__floating_<n>_vm.xml`)이다."""

    name: str          # 조인트 이름 (`floating_1`)
    link: str          # 놓이는 물체의 링크 (`peg_hole_round_16`)
    xyz: tuple         # `panda_link0` 기준 위치 (m)
    rpy: tuple         # 자세 (rad)
    static: bool       # `true` 면 시뮬레이터가 움직이지 않고 TF 로도 내보내지 않는다
    path: str          # 파일 경로


def database_root(backend: str = BACKEND) -> str:
    """`MMR_Database` 폴더 경로. `FB_MMR_DATABASE` > 프로파일 `simulator.database_dir`.

    Raises:
        FileNotFoundError: 경로가 정해지지 않았거나 그 아래 `Database/` 가 없을 때.
            **옛 값이나 다른 빌드로 물러서지 않는다** — 그러면 다른 빌드의 배치를 읽어
            팔이 엉뚱한 자리로 간다.
    """
    root = os.environ.get(DATABASE_ENV)
    if not root:
        from robot_control.backend_profiles import BACKEND_PROFILES

        root = ((BACKEND_PROFILES.get(backend) or {}).get('simulator') or {}).get('database_dir')
    if not root:
        raise FileNotFoundError(f'{backend}: no simulator.database_dir in the profile and '
                                f'{DATABASE_ENV} is not set')
    root = os.path.expanduser(str(root))
    if not os.path.isdir(os.path.join(root, 'Database')):
        raise FileNotFoundError(f'{root} has no Database/ folder — is the simulator build '
                                f'mounted? (set {DATABASE_ENV} or simulator.database_dir)')
    return root


def active_scene(database: str) -> Optional[str]:
    """`SolverConfig.json` 의 `MsFile` 에서 지금 솔버가 쓰는 씬 이름을 얻는다. 모르면 `None`."""
    path = os.path.join(database, 'Database', 'SolverConfig', 'SolverConfig.json')
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8-sig', errors='ignore') as handle:
        config = json.load(handle)
    systems = config.get('RobotSystems') or []
    if not systems:
        return None
    ms = str(systems[0].get('MsFile', ''))
    for suffix in ('_ms.xml', '_ms.json'):
        if ms.endswith(suffix):
            return ms[:-len(suffix)]
    return ms or None


def _variable_model_dir(database: str) -> str:
    return os.path.join(database, 'Database', 'VariableModel')


def scene_json_path(database: str, scene: str) -> str:
    """json 형식 씬 파일 경로 (`ModelSystem/<씬>_ms.json`). 있는지는 보지 않는다."""
    return os.path.join(database, 'Database', 'ModelSystem', f'{scene}_ms.json')


def uses_json(database: str, scene: str) -> bool:
    """그 씬을 json 형식(`261120`~)으로 읽어야 하는가 — 씬의 vm.xml 이 없고 `_ms.json` 이 있다.

    **폴더 유무로 판별하면 안 된다** — `261120` 시뮬레이터는 실행 중에 빈 `VariableModel/`
    폴더를 만든다(2026-12-07 실측).
    """
    folder = _variable_model_dir(database)
    has_vm = os.path.isdir(folder) and any(
        name.startswith(f'{scene}__') and name.endswith('_vm.xml') for name in os.listdir(folder))
    return not has_vm and os.path.isfile(scene_json_path(database, scene))


def load_scene_json(database: str, scene: str) -> dict:
    """json 씬을 읽는다 (BOM 허용).

    Raises:
        FileNotFoundError: 파일이 없을 때 (씬 이름 오타 · 다른 빌드).
    """
    path = scene_json_path(database, scene)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{path} does not exist — wrong scene name or wrong build?')
    with open(path, encoding='utf-8-sig') as handle:
        return json.load(handle)


def _json_blocks(scene_json: dict, section: str) -> list:
    return list(((scene_json.get('Assembly') or {}).get(section)) or [])


def _json_joint(block: dict, path: str) -> tuple:
    """json 조인트 블록 하나에서 `(이름, 자식 링크, xyz, rpy, static)` 을 읽는다."""
    variables = block.get('Variables') or {}
    child = (variables.get('child') or {}).get('link')
    origin = variables.get('origin')
    if not child or not isinstance(origin, dict):
        raise ValueError(f"{path}: joint {block.get('DisplayName')!r} has no child.link / origin — "
                         f'has the simulator file format changed?')
    static = str((variables.get('General') or {}).get('static', '')).lower() == 'true'
    return (str(block.get('DisplayName', '')), child,
            _vector(origin.get('xyz'), 'xyz', path), _vector(origin.get('rpy', '0 0 0'), 'rpy', path),
            static)


def _read_floating_json(database: str, scene: str) -> dict:
    path = scene_json_path(database, scene)
    scene_json = load_scene_json(database, scene)
    joints: dict = {}
    base_checked = False
    for block in _json_blocks(scene_json, 'Joint'):
        kind = block.get('BlockName')
        if kind == 'Fixed':
            _, link, xyz, rpy, _ = _json_joint(block, path)
            if link != BASE_LINK:
                continue
            if any(abs(v) > 1e-9 for v in xyz + rpy):
                raise ValueError(f'{path}: {BASE_LINK} is placed at xyz={xyz} rpy={rpy}, not at '
                                 f'the ground origin — scene coordinates are no longer {BASE_LINK}')
            base_checked = True
        elif kind == 'floating':
            name, link, xyz, rpy, static = _json_joint(block, path)
            if link in joints:
                raise ValueError(f'{path}: link {link!r} is already placed by {joints[link].name}')
            joints[link] = FloatingJoint(name, link, xyz, rpy, static, path)
    if not joints:
        raise FileNotFoundError(f'{path}: no floating joint — wrong scene name or wrong build?')
    if not base_checked:
        raise ValueError(f'{path}: no Fixed joint attaches {BASE_LINK} — cannot tell which frame '
                         f'the scene coordinates are in')
    return joints


def joint_gains(database: str, scene: str) -> dict:
    """json 씬의 관절별 PID 게인 `{관절: (Kp, Kd)}` — `JointDriver` 블록의 모델 id 를
    `ConstantModel/controls/joint_parameters_*.json` 에서 찾는다.

    Raises:
        FileNotFoundError · ValueError: 씬 · 게인 표가 없거나 id 를 못 찾을 때.
    """
    path = scene_json_path(database, scene)
    drivers = [b for b in _json_blocks(load_scene_json(database, scene), 'Force')
               if b.get('BlockType') == 'JointDriver']
    if not drivers:
        raise ValueError(f'{path}: no JointDriver block')
    models: dict = {}
    folder = os.path.join(database, 'Database', 'ConstantModel', 'controls')
    for name in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
        if not (name.startswith('joint_parameters') and name.endswith('.json')):
            continue
        with open(os.path.join(folder, name), encoding='utf-8-sig') as handle:
            for model in json.load(handle).get('models') or []:
                pid = model.get('pid') or {}
                models[str(model.get('id'))] = (float(pid.get('Kp_Nm_per_rad', math.nan)),
                                                float(pid.get('Kd_Nms_per_rad', math.nan)))
    gains: dict = {}
    for driver in drivers:
        variables = driver.get('Variables') or {}
        names = str((variables.get('Target') or {}).get('joints', '')).split()
        ids = str((variables.get('model') or {}).get('id', '')).split()
        if len(names) != len(ids):
            raise ValueError(f'{path}: {len(names)} joints but {len(ids)} model ids')
        for joint, model_id in zip(names, ids):
            if model_id not in models:
                raise ValueError(f'{path}: model id {model_id!r} is not in {folder}')
            gains[joint] = models[model_id]
    return gains


#: 솔버의 `Gravity_Compensation.Use` 값 → bool. 이 밖의 값은 거부한다(조용히 꺼짐으로 읽지 않는다).
_USE_VALUES = {'true': True, 'false': False}


def _parse_use(value, where: str) -> bool:
    text = str(value).strip().lower()
    if text not in _USE_VALUES:
        raise ValueError(f'{where}: Gravity_Compensation Use={value!r} is neither "true" nor "false"')
    return _USE_VALUES[text]


def solver_gravity_compensation(database: str, scene: str) -> bool:
    """씬의 솔버가 **스스로 중력을 보상하는가** — `Gravity_Compensation.Use`.

    json 씬(`261120`~)은 `Assembly.Solver[*].Variables.Gravity_Compensation`, 옛 xml 씬은
    `<씬>__*_vm.xml` 의 `<Gravity_Compensation Use=... />` 를 읽는다. **블록이 없으면 `False`** 다 —
    벤더 규약이 "항목이 없으면 보상 없이 동작한다"이다(MMR-Build_261214 릴리즈노트).

    Raises:
        FileNotFoundError: 씬 파일이 없을 때.
        ValueError: `Use` 가 `true`/`false` 가 아니거나 솔버 블록끼리 값이 다를 때.
    """
    if uses_json(database, scene):
        path = scene_json_path(database, scene)
        values = []
        for block in _json_blocks(load_scene_json(database, scene), 'Solver'):
            spec = (block.get('Variables') or {}).get('Gravity_Compensation')
            if isinstance(spec, dict) and 'Use' in spec:
                values.append(_parse_use(spec['Use'], path))
    else:
        folder = _variable_model_dir(database)
        listing = os.listdir(folder) if os.path.isdir(folder) else []
        names = sorted(n for n in listing if n.startswith(f'{scene}__') and n.endswith('_vm.xml'))
        if not names:
            raise FileNotFoundError(f'{folder}: no {scene}__*_vm.xml and no {scene}_ms.json — '
                                    f'wrong scene name or wrong build?')
        path = folder
        values = []
        for name in names:
            root = ET.parse(os.path.join(folder, name)).getroot()
            for element in root.iter('Gravity_Compensation'):
                if 'Use' in element.attrib:
                    values.append(_parse_use(element.get('Use'), os.path.join(folder, name)))
    if len(set(values)) > 1:
        raise ValueError(f'{path}: solver blocks disagree on Gravity_Compensation Use ({values})')
    return bool(values and values[0])


def chart_file_name(database: str, scene: str) -> str:
    """json 씬이 시작할 때 재생하는 차트 이름 (`JointReference` 블록의 `Chart_File_Name`)."""
    path = scene_json_path(database, scene)
    for block in _json_blocks(load_scene_json(database, scene), 'Operation'):
        chart = (((block.get('Variables') or {}).get('Input') or {}).get('SignalChart') or {})
        if chart.get('Chart_File_Name'):
            return str(chart['Chart_File_Name'])
    raise ValueError(f'{path} has no Chart_File_Name')


def _vector(text: Optional[str], what: str, path: str) -> tuple:
    try:
        values = tuple(float(v) for v in (text or '').split())
    except ValueError as exc:
        raise ValueError(f'{path}: {what}="{text}" is not three numbers') from exc
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError(f'{path}: {what}="{text}" is not three finite numbers')
    return values


def _parse_joint(path: str) -> tuple:
    """조인트 파일 하나에서 `(이름, 자식 링크, xyz, rpy, static)` 을 읽는다."""
    with open(path, 'rb') as handle:
        data = handle.read()
    try:
        root = ET.fromstring(data.decode('utf-8-sig'))
    except ET.ParseError as exc:
        raise ValueError(f'{path}: not valid XML ({exc})') from exc
    child = root.find('child')
    origin = root.find('origin')
    if child is None or not child.get('link') or origin is None:
        raise ValueError(f'{path}: expected <child link=...> and <origin .../> — has the '
                         f'simulator file format changed?')
    general = root.find('General')
    static = (general is not None and str(general.get('static', '')).lower() == 'true')
    return (root.get('name', ''), child.get('link'), _vector(origin.get('xyz'), 'xyz', path),
            _vector(origin.get('rpy', '0 0 0'), 'rpy', path), static)


def _check_base_frame(database: str, scene: str) -> None:
    """`panda_link0` 의 고정 조인트가 있고 `xyz` · `rpy` 가 0 인지 본다 — 그래야 좌표가 같다.

    부모 링크가 `ground` 인지는 보지 않는다(씬 구성의 전제로 둔다).
    """
    folder = _variable_model_dir(database)
    for name in sorted(os.listdir(folder)):
        match = _FIXED_FILE.match(name)
        if not match or match.group('scene') != scene:
            continue
        path = os.path.join(folder, name)
        _, link, xyz, rpy, _ = _parse_joint(path)
        if link != BASE_LINK:
            continue
        if any(abs(v) > 1e-9 for v in xyz + rpy):
            raise ValueError(f'{path}: {BASE_LINK} is placed at xyz={xyz} rpy={rpy}, not at the '
                             f'ground origin — scene coordinates are no longer {BASE_LINK}')
        return
    raise ValueError(f'{folder}: no {scene}__Fixed_*_vm.xml attaches {BASE_LINK} — cannot tell '
                     f'which frame the scene coordinates are in')


def read_floating_joints(database: str, scene: str) -> dict:
    """씬의 floating 조인트 전부를 **자식 링크 이름**으로 돌려준다.

    Raises:
        FileNotFoundError: 그 씬의 floating 파일이 하나도 없을 때 (씬 이름 오타 · 다른 빌드).
        ValueError: 파일 형식이 다르거나, 같은 링크가 두 번 나오거나, 좌표계가 `panda_link0`
            가 아닐 때.
    """
    if uses_json(database, scene):
        return _read_floating_json(database, scene)
    folder = _variable_model_dir(database)
    if not os.path.isdir(folder):
        raise FileNotFoundError(f'{folder} does not exist')
    joints: dict = {}
    for name in sorted(os.listdir(folder)):
        match = _FLOATING_FILE.match(name)
        if not match or match.group('scene') != scene:
            continue
        path = os.path.join(folder, name)
        joint_name, link, xyz, rpy, static = _parse_joint(path)
        if link in joints:
            raise ValueError(f'{path}: link {link!r} is already placed by {joints[link].path}')
        joints[link] = FloatingJoint(joint_name, link, xyz, rpy, static, path)
    if not joints:
        raise FileNotFoundError(f'{folder}: no {scene}__floating_*_vm.xml — wrong scene name or '
                                f'wrong build?')
    # 씬 파일이 있는 것을 확인한 뒤에 본다 — 씬 이름 오타가 "좌표계를 모른다"로 흐려지지 않게.
    _check_base_frame(database, scene)
    return joints


def _number(value: float) -> str:
    """시뮬레이터 파일이 쓰는 모양(`0.5`, `-0.1`, `0`)으로 적는다."""
    text = format(float(value), '.9g')
    return '0' if text in ('-0', '0') else text


def write_floating_origin(joint: FloatingJoint, xyz: tuple, rpy: Optional[tuple] = None) -> None:
    """조인트 파일의 `<origin xyz rpy>` 만 바꿔 **원자적으로** 쓴다.

    BOM · 줄바꿈(CRLF) · 다른 속성과 요소는 바이트 그대로 둔다 — 시뮬레이터 편집기가 만든
    파일이고, 우리가 다시 직렬화하면 무엇이 달라질지 알 수 없다. 임시 파일에 쓰고 이름을
    바꾸므로 중간에 끊겨도 반쯤 쓴 파일이 남지 않는다.
    """
    xyz = tuple(float(v) for v in xyz)
    rpy = joint.rpy if rpy is None else tuple(float(v) for v in rpy)
    for what, values in (('xyz', xyz), ('rpy', rpy)):
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{what} must be three finite numbers, got {values}')
    with open(joint.path, 'rb') as handle:
        data = handle.read()
    bom = data.startswith(_BOM)
    text = data[len(_BOM):].decode('utf-8') if bom else data.decode('utf-8')
    if joint.path.endswith('.json'):
        _replace_atomically(joint.path, _json_origin_edit(text, joint, xyz, rpy), bom)
        return
    tags = _ORIGIN_TAG.findall(text)
    if len(tags) != 1:
        raise ValueError(f'{joint.path}: expected exactly one <origin> tag, found {len(tags)}')
    tag = tags[0]
    new_tag = tag
    for pattern, key, values in ((_XYZ_ATTR, 'xyz', xyz), (_RPY_ATTR, 'rpy', rpy)):
        attr = f'{key}="{" ".join(_number(v) for v in values)}"'
        if pattern.search(new_tag):
            new_tag = pattern.sub(attr, new_tag, count=1)
        else:
            new_tag = new_tag.replace('<origin', f'<origin {attr}', 1)
    _replace_atomically(joint.path, text.replace(tag, new_tag, 1), bom)


def _json_origin_edit(text: str, joint: FloatingJoint, xyz: tuple, rpy: tuple) -> str:
    """json 씬 텍스트에서 그 조인트 블록의 `origin.xyz` · `rpy` 값만 바꾼다(나머지 바이트 그대로).

    블록은 `"DisplayName": "<이름>"` 으로 찾고, 그 뒤 첫 `"origin": { … }` 안에서만 고친다 —
    다음 블록의 origin 을 건드리지 않도록 그 사이에 다른 `DisplayName` 이 있으면 거부한다.
    """
    marker = re.compile(r'"DisplayName"\s*:\s*"' + re.escape(joint.name) + r'"')
    hits = list(marker.finditer(text))
    if len(hits) != 1:
        raise ValueError(f'{joint.path}: expected one block named {joint.name!r}, found {len(hits)}')
    origin = re.compile(r'"origin"\s*:\s*\{[^{}]*\}').search(text, hits[0].end())
    if origin is None or '"DisplayName"' in text[hits[0].end():origin.start()]:
        raise ValueError(f'{joint.path}: block {joint.name!r} has no origin')
    body = origin.group(0)
    for key, values in (('xyz', xyz), ('rpy', rpy)):
        value = ' '.join(_number(v) for v in values)
        pattern = re.compile(r'("' + key + r'"\s*:\s*)"[^"]*"')
        if pattern.search(body):
            body = pattern.sub(lambda m: f'{m.group(1)}"{value}"', body, count=1)
        else:
            raise ValueError(f'{joint.path}: origin of {joint.name!r} has no {key}')
    return text[:origin.start()] + body + text[origin.end():]


def _replace_atomically(path: str, text: str, bom: bool) -> None:
    out = text.encode('utf-8')
    if bom:
        out = _BOM + out
    folder = os.path.dirname(path)
    fd, tmp = tempfile.mkstemp(prefix=f'.{os.path.basename(path)}.', suffix='.tmp', dir=folder)
    try:
        with os.fdopen(fd, 'wb') as handle:
            handle.write(out)
        # mkstemp 는 0600 으로 만든다 — 원래 파일의 권한을 따른다.
        os.chmod(tmp, os.stat(path).st_mode & 0o7777)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


__all__ = ['BACKEND', 'BASE_LINK', 'DATABASE_ENV', 'FloatingJoint', 'active_scene',
           'chart_file_name', 'database_root', 'joint_gains', 'load_scene_json',
           'read_floating_joints', 'scene_json_path', 'uses_json', 'write_floating_origin']
