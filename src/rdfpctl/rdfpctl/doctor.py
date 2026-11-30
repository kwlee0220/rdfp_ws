"""rdfpctl doctor — 실행 전에 환경을 점검한다 (rdfpctl 가이드 5.6.1절).

ROS 를 import 하지 않는다 — `.rdfprc` 를 켠 bash 자식 프로세스에서 필요한 것만 묻는다.
**비밀 값은 출력하지 않는다** — DSN 은 설정 여부만 보이고, 접속 오류 메시지도 자격 증명 꼴을 가린다.
"""
from __future__ import annotations

from typing import Optional

import argparse
import json
import os
import re
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path

from rdfpctl.workspace import RC_NAME

OK, WARN, FAIL, INFO = 'OK', 'WARN', 'FAIL', 'INFO'

# `.rdfprc` 를 켠 뒤 필요한 값만 JSON 으로 돌려받는다. DSN 은 값이 아니라 설정 여부만 싣는다.
_PROBE = r'''
rc="$1"; dsn_env="$2"; set --
source "$rc" >/dev/null 2>"$RDFPCTL_PROBE_ERR" || exit 3
python3 - "$dsn_env" <<'EOF'
import importlib.util, json, os, shutil, sys
dsn_env = sys.argv[1]
keys = ('ROS_DISTRO', 'RDFP_DATA_ROOT', 'RDFP_ROSBAG_DIR', 'RDFP_RECORDINGS_DIR', 'ROS_DOMAIN_ID')
out = {k: os.environ.get(k) for k in keys}
out['dsn_set'] = bool(os.environ.get(dsn_env))
out['ffmpeg'] = shutil.which('ffmpeg')
out['ros2'] = shutil.which('ros2')
out['modules'] = {m: importlib.util.find_spec(m) is not None for m in ('av', 'PySide6', 'psycopg', 'jsonschema')}
# `--config` 없이 쓰일 데이터셋 설정 — dataset CLI 와 같은 함수로 고르고, 실제로 읽어 본다.
try:
    from rdfp.dataset.cli_common import choose_config_path, default_config_path
    from rdfp.dataset.config import load_dataset_config
    wanted, source = default_config_path()
    found, _ = choose_config_path(None)
    ds = {'path': str(wanted), 'source': source, 'exists': found is not None, 'error': None}
    if found is not None:
        try:
            load_dataset_config(found)
        except Exception as exc:
            ds['error'] = str(exc)
except Exception as exc:
    ds = {'path': None, 'source': None, 'exists': False, 'error': f'cannot import rdfp: {exc}'}
out['dataset_config'] = ds
print(json.dumps(out))
EOF
'''

_DB_PROBE = r'''
rc="$1"; dsn_env="$2"; set --
source "$rc" >/dev/null 2>&1 || exit 3
python3 - "$dsn_env" <<'EOF'
import os, sys
import psycopg
with psycopg.connect(os.environ[sys.argv[1]], connect_timeout=5) as conn:
    conn.execute('select 1')
EOF
'''

_CREDENTIAL = re.compile(r'(://[^:/@\s]+:)[^@\s]+@|(password\s*=\s*)\S+', re.IGNORECASE)


@dataclass
class Check:
    status: str
    name: str
    detail: str = ''
    fix: str = ''


def mask(text: str) -> str:
    """접속 문자열의 비밀번호 꼴을 가린다."""
    return _CREDENTIAL.sub(lambda m: (m.group(1) or m.group(2)) + '***' + ('@' if m.group(1) else ''), text)


def dsn_env_name(ws: Path) -> str:
    """`config/dataset_config.yaml` 의 `db.dsn_env` — yaml 없이 읽는다 (표준 라이브러리만 쓴다)."""
    path = ws / 'config' / 'dataset_config.yaml'
    try:
        for line in path.read_text(encoding='utf-8').splitlines():
            m = re.match(r'\s*dsn_env:\s*["\']?([A-Za-z_][A-Za-z0-9_]*)', line)
            if m:
                return m.group(1)
    except OSError:
        pass
    return 'RDFP_DB_DSN'


def source_packages(ws: Path) -> list[str]:
    return sorted(p.parent.name for p in (ws / 'src').glob('*/package.xml'))


def check_install(ws: Path) -> list[Check]:
    checks = []
    if not (ws / 'install' / 'setup.bash').is_file():
        return [Check(FAIL, 'install', 'install/setup.bash missing', 'colcon build (from the workspace root)')]
    missing, stale = [], []
    for pkg in source_packages(ws):
        marker = ws / 'install' / pkg / 'share' / 'colcon-core' / 'packages' / pkg
        if not marker.exists():
            missing.append(pkg)
            continue
        built = marker.lstat().st_mtime
        sources = [ws / 'src' / pkg / f for f in ('package.xml', 'setup.py', 'setup.cfg', 'CMakeLists.txt')]
        if any(f.exists() and f.stat().st_mtime > built for f in sources):
            stale.append(pkg)
    if missing:
        checks.append(Check(FAIL, 'install', 'not built: ' + ', '.join(missing),
                            'colcon build --packages-select ' + ' '.join(missing)))
    if stale:
        checks.append(Check(WARN, 'install', 'build files changed since the last build: ' + ', '.join(stale),
                            'colcon build --packages-select ' + ' '.join(stale)))
    if not checks:
        checks.append(Check(OK, 'install', f'{len(source_packages(ws))} packages built'))
    return checks


def check_shadowing(ws: Path) -> Check:
    found = [str(p.relative_to(ws)) for p in sorted((ws / 'src').glob('*/*'))
             if p.name in ('install', 'build', 'log') and p.is_dir()]
    if found:
        return Check(FAIL, 'stale build dirs', ', '.join(found),
                     'remove them — they shadow the real install via PYTHONPATH')
    return Check(OK, 'stale build dirs', 'none under src/')


def check_installed_only(ws: Path) -> Check:
    """설치본에만 남은 설정 파일 — colcon 은 지우거나 이름을 바꾼 파일을 치우지 않는다."""
    pairs = [
        ('robot_control', Path('config/backends'), '*.yaml'),
        ('robot_twin', Path('config/twins'), '*.yaml'),
    ]
    orphans = []
    for pkg, rel, pattern in pairs:
        installed = ws / 'install' / pkg / 'share' / pkg / rel
        source = ws / 'src' / pkg / rel
        for f in sorted(installed.glob(pattern)):
            if not (source / f.name).exists():
                orphans.append(str(f.relative_to(ws)))
    if orphans:
        return Check(WARN, 'installed-only configs', ', '.join(orphans),
                     'delete them — an old name would be read as a separate profile')
    return Check(OK, 'installed-only configs', 'none')


def probe_env(ws: Path, dsn_env: str, scratch: Path) -> tuple[Optional[dict], str]:
    err = scratch / 'rdfpctl_probe.err'
    env = {'RDFPCTL_PROBE_ERR': str(err)}
    proc = subprocess.run(['bash', '-c', _PROBE, 'rdfpctl', str(ws / RC_NAME), dsn_env],
                          capture_output=True, text=True, env=dict(os.environ, **env), timeout=60)
    stderr = err.read_text(errors='replace') if err.exists() else proc.stderr
    err.unlink(missing_ok=True)
    if proc.returncode != 0:
        last = [line for line in stderr.splitlines() if line.strip()]
        return None, mask(last[-1] if last else f'exit {proc.returncode}')
    try:
        return json.loads(proc.stdout.strip().splitlines()[-1]), mask(stderr)
    except (ValueError, IndexError):
        return None, 'could not read the probe output'


def check_env(info: dict, dsn_env: str) -> list[Check]:
    checks = []
    if info.get('ROS_DISTRO') and info.get('ros2'):
        checks.append(Check(OK, 'ROS', f"distro {info['ROS_DISTRO']}"))
    else:
        checks.append(Check(FAIL, 'ROS', 'ros2 not found after sourcing .rdfprc', 'check ~/development/ros/.ros2rc'))
    for key in ('RDFP_DATA_ROOT', 'RDFP_ROSBAG_DIR'):
        value = info.get(key)
        if not value:
            checks.append(Check(FAIL, key, 'not set', f'export {key} in .rdfprc'))
        elif not Path(value).is_dir():
            checks.append(Check(WARN, key, f'{value} (directory does not exist)', f'mkdir -p {value}'))
        else:
            checks.append(Check(OK, key, value))
    rec = info.get('RDFP_RECORDINGS_DIR')
    checks.append(Check(OK if rec else WARN, 'RDFP_RECORDINGS_DIR', rec or 'not set (image_pipeline.yaml unreadable?)'))
    if info.get('dsn_set'):
        checks.append(Check(OK, dsn_env, 'set (value hidden)'))
    else:
        checks.append(Check(FAIL, dsn_env, 'not set', f'export {dsn_env} in .rdfprc'))
    checks.append(Check(OK if info.get('ffmpeg') else FAIL, 'ffmpeg', info.get('ffmpeg') or 'not found',
                        '' if info.get('ffmpeg') else 'sudo apt install ffmpeg'))
    mods = info.get('modules', {})
    hints = {'av': 'lossless recording check, export (pip install --user av)',
             'PySide6': 'dataset GUI (pip install --user PySide6-Essentials)',
             'psycopg': 'import / export (pip install --user "psycopg[binary]")',
             'jsonschema': 'robot twin refuses to start without it (sudo apt install python3-jsonschema)'}
    for mod, hint in hints.items():
        ok = mods.get(mod)
        status = OK if ok else (FAIL if mod in ('psycopg', 'jsonschema') else WARN)
        checks.append(Check(status, mod, 'importable' if ok else 'missing', '' if ok else hint))
    checks.append(check_dataset_config(info.get('dataset_config') or {}))
    checks.append(Check(INFO, 'ROS_DOMAIN_ID', info.get('ROS_DOMAIN_ID') or '0 (unset)',
                        'the twin and the collection layer must share it'))
    return checks


def check_dataset_config(ds: dict) -> Check:
    """`--config` 를 빼면 쓰일 데이터셋 설정 — 근거(`RDFP_DATASET_CONFIG` · default)와 읽히는지.

    읽어 보는 이유: 파일은 있어도 `topics_file` 처럼 가리키는 파일이 없으면 적재가 그 자리에서 멈춘다.
    회차 설정(`$DATA_ROOT/dataset.yaml`)을 기본으로 고른 경우, 낡은 회차 파일이 이렇게 드러난다.
    """
    name = 'dataset config'
    path, source = ds.get('path'), ds.get('source')
    if path is None:
        return Check(FAIL, name, mask(ds.get('error') or 'unknown'), 'colcon build --packages-select rdfp')
    where = f'{path} ({source})'
    if not ds.get('exists'):
        fix = ('fix RDFP_DATASET_CONFIG in .rdfprc' if source == 'RDFP_DATASET_CONFIG'
               else 'pass --config, or set RDFP_DATASET_CONFIG in .rdfprc')
        return Check(FAIL, name, f'{where} not found — commands without --config stop', fix)
    if ds.get('error'):
        return Check(FAIL, name, f"{where} unreadable: {mask(ds['error'])}", 'fix the file or point elsewhere')
    return Check(OK, name, f'{where} — used when --config is omitted')


def check_db(ws: Path, dsn_env: str) -> Check:
    proc = subprocess.run(['bash', '-c', _DB_PROBE, 'rdfpctl', str(ws / RC_NAME), dsn_env],
                          capture_output=True, text=True, timeout=30)
    if proc.returncode == 0:
        return Check(OK, 'DB', 'connected')
    lines = [line for line in proc.stderr.splitlines() if line.strip()]
    return Check(FAIL, 'DB', mask(lines[-1] if lines else f'exit {proc.returncode}'),
                 'is PostgreSQL running? is the DSN right?')


def render(check: Check) -> str:
    line = f'[{check.status:<4}] {check.name}' + (f' — {check.detail}' if check.detail else '')
    if check.fix and check.status != OK:
        line += f'\n       → {check.fix}'
    return line


def run_doctor(args: list[str], ws: Optional[Path]) -> int:
    parser = argparse.ArgumentParser(prog='rdfpctl doctor', description='환경 점검')
    parser.add_argument('--db', action='store_true', help='DB 접속까지 시험한다')
    opts = parser.parse_args(args)
    if ws is None:
        print(render(Check(FAIL, 'workspace', 'not found', 'run scripts/rdfpctl from the rdfp workspace')))
        return 1
    checks = [Check(OK, 'workspace', str(ws))]
    if not (ws / RC_NAME).is_file():
        checks.append(Check(FAIL, RC_NAME, 'missing', 'it sets up ROS and the data paths'))
    checks += check_install(ws)
    checks.append(check_shadowing(ws))
    checks.append(check_installed_only(ws))
    dsn_env = dsn_env_name(ws)
    if (ws / RC_NAME).is_file():
        with tempfile.TemporaryDirectory(prefix='rdfpctl-') as tmp:
            info, err = probe_env(ws, dsn_env, Path(tmp))
        if info is None:
            checks.append(Check(FAIL, 'source .rdfprc', err, 'run: source .rdfprc  and read the error'))
        else:
            checks += check_env(info, dsn_env)
            if opts.db and info.get('dsn_set'):
                checks.append(check_db(ws, dsn_env))
    for check in checks:
        print(render(check))
    failed = sum(c.status == FAIL for c in checks)
    warned = sum(c.status == WARN for c in checks)
    print(f'\n{failed} failed, {warned} warning(s)')
    return 1 if failed else 0
