#!/usr/bin/env bash
# 펑션베이 **솔버 · 시뮬레이터를 WSL 에서 내렸다 다시 띄운다** — 씬 시작과 차트 종료 대기까지.
#
#   ./fb_sim_restart.sh                 프로파일의 sim_scene 으로 (지금 t1)
#   ./fb_sim_restart.sh r2              씬을 지정한다 — 짝이 맞는 솔버를 고른다
#   ./fb_sim_restart.sh --no-start      앱만 다시 띄우고 /scene/start 는 하지 않는다
#   ./fb_sim_restart.sh --no-chart-wait /scene/start 뒤 차트 종료를 기다리지 않는다
#   ./fb_sim_restart.sh --stop-only     내리기만 한다
#
# **왜 필요한가** — 카메라 설정(json 씬은 `<씬>_ms.json`, 옛 빌드는 `<씬>_ms.xml` ·
# `<씬>__RGBCamera_1_vm.xml`)은 앱이 모델을 로드할 때 **한 번만** 읽는다. `/scene/stop` →
# `/scene/start` 는 차트는 다시 읽어도 카메라는 다시 읽지 않으므로(2026-12-02 실측, vm.xml 빌드),
# 카메라 설정을 바꾼 뒤에는 앱부터 다시 띄워야 한다. json 씬은 차트를 바꿨을 때도 이것으로 한다
# (stop/start 로 차트가 다시 읽히는지 재지 않았다).
# 순서는 사용법 문서 §2 와 같다 — ① 솔버 → ② 시뮬레이터(모델 로드까지) → ④ `/scene/start` → ⑥ 차트 대기.
# ③ `ros_tcp_endpoint` 는 건드리지 않는다(시뮬레이터가 다시 붙는다). 없으면 경고만 한다.
#
# 시뮬레이터는 창 닫기 신호로 먼저 끄고(`taskkill`), 20 초 안에 안 꺼지면 강제로 끈다. 솔버는
# 콘솔 프로그램이라 강제로 끈다. **두 씬의 솔버를 모두 끈다** — 씬에 맞지 않는 솔버가 남으면 에러
# 없이 팔만 안 움직인다(체크리스트 함정 14).
#
# ⚠️ **떠 있는 로봇 스택은 다시 띄운다** — 시뮬레이터를 다시 띄우면 sim 시계가 되감겨 살아남은
# 노드가 `TF_OLD_DATA` 를 낼 수 있다. 이 스크립트는 스택을 건드리지 않고 경고만 한다.
#
# 환경: `/scene/start` · 차트 대기에 ROS 가 필요하다 — `rdfp_env` 를 켠 셸에서 돌린다. 빌드 폴더는
# `FB_BUILD_DIR`(Windows 경로)로 바꾸고, 없으면 프로파일 `simulator.database_dir`(`FB_MMR_DATABASE`)의 부모를
# 쓴다 — 빌드를 바꿀 때 프로파일 한 줄만 고치면 된다. 실행 파일 폴더는 그 아래 `sim/build_*` 를
# 이름순으로 정렬한 마지막 것(수정 시간이 아니다)이고, `FB_SIM_DIR`(예: `sim\build_1125`)로 정할 수 있다.
# 문서: docs/backends/functionbay/펑션베이_시뮬레이터_사용법.md §2 · §4
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR_WIN="${FB_BUILD_DIR:-}"
if [[ -z "$BUILD_DIR_WIN" ]]; then
    # 빌드 폴더 = MMR_Database 의 부모. 배치 · 이득을 읽는 스크립트와 같은 정본(프로파일)을 따른다.
    _db="$(python3 -c "from robot_control.functionbay import sim_db; print(sim_db.database_root())" 2>&1)" \
        || { echo "빌드 폴더를 정하지 못했다 — FB_BUILD_DIR 를 주거나 rdfp_env 를 켠다: ${_db##*$'\n'}" >&2; exit 1; }
    BUILD_DIR_WIN="$(wslpath -w "$(dirname "$_db")")"
fi
SCENE=""
DO_START=1
WAIT_CHART=1
STOP_ONLY=0
STOP_TIMEOUT_SEC=20
SOLVER_START_TIMEOUT_SEC=20
LOAD_TIMEOUT_SEC=180

while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-start) DO_START=0; WAIT_CHART=0; shift ;;
        --no-chart-wait) WAIT_CHART=0; shift ;;
        --stop-only) STOP_ONLY=1; shift ;;
        -h|--help) sed -n '2,27p' "${BASH_SOURCE[0]}"; exit 0 ;;
        -*) echo "unknown option: $1 (try --help)" >&2; exit 2 ;;
        *) SCENE="$1"; shift ;;
    esac
done

fail() { echo "[sim] 실패: $*" >&2; exit 1; }
command -v tasklist.exe >/dev/null 2>&1 || fail "Windows 실행 파일을 부를 수 없다 — WSL 의 interop 이 꺼져 있다"

# 씬을 안 주면 프로파일의 sim_scene 을 쓴다 — 로봇 스택이 기대하는 씬과 같아야 하기 때문이다.
if [[ -z "$SCENE" && "$STOP_ONLY" == "0" ]]; then
    SCENE="$(python3 -c "from robot_control.backend_profiles import BACKEND_PROFILES
print(BACKEND_PROFILES['panda_functionbay']['sim_scene'])" 2>/dev/null)" \
        || fail "씬을 정하지 못했다 — 인자로 주거나(t1 · r2) rdfp_env 를 켠다"
fi
case "$SCENE" in
    t1) SOLVER_DIR='solver\Crisp'; SOLVER_EXE='CrispSolver.exe' ;;
    r2) SOLVER_DIR='solver\RecurDyn'; SOLVER_EXE='SolverTCPServer.exe' ;;
    "") ;;
    *) fail "모르는 씬: $SCENE (t1 · r2)" ;;
esac
SIM_EXE='MetaMotionRobot.exe'

# `grep -q` 를 쓰면 안 된다 — 일치하자마자 끝나 앞의 `tasklist.exe | tr` 가 SIGPIPE(141)를 받고,
# `pipefail` 이라 파이프 전체가 실패가 되어 **떠 있는 프로세스를 없다고 판정한다**(2026-12-06: 솔버가
# 떴는데 "솔버가 뜨지 않았다" 로 멈췄고, 떠 있던 솔버를 끄지도 못했다). 대화형 셸은 pipefail 이
# 꺼져 있어 재현되지 않는다. 출력을 먼저 받아 두고 판정한다. `/FI` 로 그 이름만 받는다.
_running() {
    local out
    out="$(tasklist.exe /FI "IMAGENAME eq $1" /NH 2>/dev/null | tr -d '\r' || true)"
    grep -qi "^$1 " <<<"$out"
}
_win_path() { wslpath -u "$1" 2>/dev/null; }

if [[ -n "${FB_SIM_DIR:-}" ]]; then
    SIM_DIR="$FB_SIM_DIR"
else
    _sim_root="$(_win_path "${BUILD_DIR_WIN}\\sim")"
    _latest="$(ls -d "$_sim_root"/build_* 2>/dev/null | sort | tail -1 || true)"
    [[ -n "$_latest" ]] || fail "실행 파일 폴더가 없다: ${BUILD_DIR_WIN}\\sim\\build_* (FB_BUILD_DIR · FB_SIM_DIR)"
    SIM_DIR="sim\\$(basename "$_latest")"
fi

# Player.log — 앱이 기동할 때마다 새로 쓴다. Windows 사용자 이름을 몰라도 찾도록 glob 으로 고른다.
PLAYER_LOG="$(ls -t /mnt/c/Users/*/AppData/LocalLow/MetaMotionX/MetaMotionRobot/Player.log 2>/dev/null | head -1 || true)"

# ── 내리기 ───────────────────────────────────────────────────────────────────
if _running "$SIM_EXE"; then
    echo "[sim] 시뮬레이터 종료 (창 닫기 신호)"
    taskkill.exe /IM "$SIM_EXE" >/dev/null 2>&1 || true
    for _ in $(seq 1 "$STOP_TIMEOUT_SEC"); do _running "$SIM_EXE" || break; sleep 1; done
    if _running "$SIM_EXE"; then
        echo "[sim]   ${STOP_TIMEOUT_SEC}초 안에 안 꺼졌다 — 강제 종료"
        taskkill.exe /F /IM "$SIM_EXE" >/dev/null 2>&1 || true
        sleep 2
    fi
fi
for exe in CrispSolver.exe SolverTCPServer.exe; do
    if _running "$exe"; then
        echo "[sim] 솔버 종료: $exe"
        taskkill.exe /F /IM "$exe" >/dev/null 2>&1 || true
    fi
done
sleep 2
for exe in "$SIM_EXE" CrispSolver.exe SolverTCPServer.exe; do
    _running "$exe" && fail "$exe 가 아직 떠 있다"
done
[[ "$STOP_ONLY" == "1" ]] && { echo "[sim] 내렸다 (--stop-only)"; exit 0; }

# 펑션베이 전용 도메인(41) — 시뮬레이터 `/clock` 이 다른 PC 의 31 번 스택에 섞이지 않게 기동 전에 본다.
# shellcheck source=fb_domain.sh
source "$HERE/fb_domain.sh"
fb_require_domain sim || exit 1

# ── 띄우기 ───────────────────────────────────────────────────────────────────
[[ -e "$(_win_path "${BUILD_DIR_WIN}\\${SOLVER_DIR}\\${SOLVER_EXE}")" ]] \
    || fail "솔버가 없다: ${BUILD_DIR_WIN}\\${SOLVER_DIR}\\${SOLVER_EXE} (FB_BUILD_DIR 를 본다)"
[[ -e "$(_win_path "${BUILD_DIR_WIN}\\${SIM_DIR}\\${SIM_EXE}")" ]] \
    || fail "시뮬레이터가 없다: ${BUILD_DIR_WIN}\\${SIM_DIR}\\${SIM_EXE}"

if ! ss -ltn 2>/dev/null | grep -q ':10000 '; then
    echo "[sim] ⚠️ ros_tcp_endpoint(:10000)가 안 보인다 — 시뮬레이터는 뜨지만 ROS 로 아무것도 안 나온다"
fi

# **PowerShell `Start-Process` 로 띄운다** — `MMR-Build_261120`~ 는 `cmd /c start` 로 띄우면
# 시뮬레이터가 종료 코드 1 로 바로 죽었다(로그 없음). 솔버 콘솔 출력은 빌드 폴더의
# `solver_<씬>.log` 에 남긴다 — 모델을 못 읽을 때의 오류는 거기에만 찍힌다. `-Wait` 로 붙든
# PowerShell 은 배경에 두고 잊는다(솔버가 끝나면 함께 끝난다).
SOLVER_LOG_WIN="${BUILD_DIR_WIN}\\solver_${SCENE}.log"
echo "[sim] 솔버 기동: $SOLVER_EXE (씬 $SCENE, 콘솔 → $SOLVER_LOG_WIN)"
(setsid powershell.exe -NoProfile -Command "Start-Process -FilePath '${BUILD_DIR_WIN}\\${SOLVER_DIR}\\${SOLVER_EXE}' -WorkingDirectory '${BUILD_DIR_WIN}\\${SOLVER_DIR}' -RedirectStandardOutput '${SOLVER_LOG_WIN}' -RedirectStandardError '${SOLVER_LOG_WIN}.err' -WindowStyle Minimized -Wait" >/dev/null 2>&1 &)
# 한 번만 보면 PowerShell 이 늦게 뜰 때 솔버가 곧 뜨는데도 실패로 멈춘다(2026-12-14 — 4 초 확인에 걸렸다).
# 그래서 SOLVER_START_TIMEOUT_SEC 까지 1 초마다 본다.
solver_up=0
for i in $(seq 1 "$SOLVER_START_TIMEOUT_SEC"); do
    sleep 1
    if _running "$SOLVER_EXE"; then solver_up=1; break; fi
done
[[ "$solver_up" == "1" ]] || fail "솔버가 ${SOLVER_START_TIMEOUT_SEC}초 안에 뜨지 않았다 — $SOLVER_LOG_WIN 을 본다"
echo "[sim]   솔버 확인 (${i}초)"

STARTED_AT=$(date +%s)
# `-Role Host` 는 `MMR-Build_261120`~ 에서 필수다(빠지면 바로 종료). 옛 빌드는 모르는 인자를 무시한다.
echo "[sim] 시뮬레이터 기동: ${SIM_DIR}\\$SIM_EXE -Scene LAB_ETRI -Model ${SCENE}_ms -Role Host"
timeout 30 powershell.exe -NoProfile -Command "Start-Process -FilePath '${BUILD_DIR_WIN}\\${SIM_DIR}\\${SIM_EXE}' -WorkingDirectory '${BUILD_DIR_WIN}\\${SIM_DIR}' -ArgumentList '-Scene','LAB_ETRI','-Model','${SCENE}_ms','-Role','Host'" >/dev/null 2>&1

# 모델 로드 대기 — Player.log 는 기동 때 새로 쓰므로, 기동 뒤에 고쳐진 파일에서 로드 줄을 찾는다.
echo -n "[sim] 모델 로드 대기 "
loaded=""
for _ in $(seq 1 $((LOAD_TIMEOUT_SEC / 2))); do
    _running "$SIM_EXE" || fail "시뮬레이터가 기동 중에 죽었다 — Player.log 를 본다"
    if [[ -z "$PLAYER_LOG" ]]; then
        PLAYER_LOG="$(ls -t /mnt/c/Users/*/AppData/LocalLow/MetaMotionX/MetaMotionRobot/Player.log 2>/dev/null | head -1 || true)"
    fi
    if [[ -n "$PLAYER_LOG" && $(stat -c %Y "$PLAYER_LOG") -ge $STARTED_AT ]]; then
        loaded="$(grep -a 'CLI 모델 로드 완료' "$PLAYER_LOG" 2>/dev/null | tail -1 | tr -d '\r' || true)"
        [[ -n "$loaded" ]] && break
    fi
    echo -n '.'; sleep 2
done
[[ -n "$loaded" ]] || fail "${LOAD_TIMEOUT_SEC}초 안에 모델 로드 줄이 안 나왔다 — $PLAYER_LOG"
echo " — $(( $(date +%s) - STARTED_AT ))초"
# 옛 빌드는 `<씬>_ms.xml`, `261120`~ 는 `<씬>_ms.json` 을 로드한다.
[[ "$loaded" == *"${SCENE}_ms.xml"* || "$loaded" == *"${SCENE}_ms.json"* ]] || fail "다른 모델이 로드됐다: $loaded"

[[ "$DO_START" == "0" ]] && { echo "[sim] 띄웠다 (--no-start — /scene/start 는 하지 않았다)"; exit 0; }

# ── 시작과 차트 대기 ─────────────────────────────────────────────────────────
command -v ros2 >/dev/null 2>&1 || fail "ros2 가 없다 — rdfp_env 를 켠다 (앱은 떠 있다; /scene/start 만 남았다)"
echo "[sim] /scene/start"
# `ros2 topic pub -w 1` 을 쓰지 않는다 — 2026-12-04 에 ros2 CLI 의 탐색만 실패해(rclpy 노드는 Unity
# endpoint 를 다 보는데 `ros2 topic list` 는 빈 목록) 시뮬레이터가 멀쩡한데 여기서 멈췄다.
# 구독자 수로 판정하면 안 된다 — 그 구독자(`scenestart_RosSubscriber`)는 **endpoint 쪽에 남아 있어**
# Unity 가 아직 붙지 않았을 때도 1 로 보이고, 그때 보낸 start 는 조용히 사라진다(2026-12-06: 모델
# 로드 2 초 뒤 보낸 start 가 안 먹어 차트 대기가 10 s 만에 실패했다). Unity 가 내는 `/scene/state` 가
# `running` 이 될 때까지 1 s 마다 다시 보낸다 — 시작 중에 한 번 더 받는 것은 무해했다.
timeout 60 python3 - <<'PY' || fail "/scene/start 가 먹지 않았다 — /scene/state 가 running 이 안 됐다 (endpoint · ROS_DOMAIN_ID 를 본다)"
import json, sys, time
import rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node('fb_sim_restart')
pub = node.create_publisher(String, '/scene/start', 10)
state = {}
def on_state(msg):
    try:
        state.update(json.loads(msg.data))
    except ValueError:
        pass
node.create_subscription(String, '/scene/state', on_state, 10)
deadline = time.time() + 50
sent = 0
next_send = time.time()
while time.time() < deadline:
    if state.get('state') == 'running':
        print(f"[sim]   running (run_id {state.get('run_id')}, start {sent}회 보냄)", flush=True)
        sys.exit(0)
    if time.time() >= next_send and pub.get_subscription_count() > 0:
        pub.publish(String())
        sent += 1
        next_send = time.time() + 1.0
    rclpy.spin_once(node, timeout_sec=0.1)
sys.exit(1)
PY

if [[ "$WAIT_CHART" == "1" ]]; then
    sleep 2
    echo "[sim] 차트 종료 대기 (fb_wait_chart.py)"
    PYTHONUNBUFFERED=1 "$HERE/fb_wait_chart.py" 2>&1 | sed 's/^/[sim]   /'
    code=${PIPESTATUS[0]}
    [[ "$code" == "0" ]] || fail "fb_wait_chart.py 가 코드 $code 로 끝났다"
fi

if ps -eo cmd= | grep -qE '[p]anda_functionbay\.launch|[m]ove_group '; then
    echo "[sim] ⚠️ 로봇 스택이 떠 있다 — sim 시계가 되감겼으니 다시 띄운다 (TF_OLD_DATA 예방)"
fi
echo "[sim] 준비됐다 — 씬 $SCENE"
