#!/usr/bin/env bash
# 펑션베이 백엔드에서 **학습 데이터 수집을 받을 준비**를 한다 — 수집 계층과 rosbag 을 띄운다.
#
#   ./scripts/run_collect_functionbay.sh                        $RDFP_DATA_ROOT 아래에 모은다
#   ./scripts/run_collect_functionbay.sh --data-root DIR        다른 곳에 모은다
#   ./scripts/run_collect_functionbay.sh --recordings-dir DIR   레코더 mp4 만 다른 곳에 둔다
#   ./scripts/run_collect_functionbay.sh --with-stack           제어 스택·트윈까지 띄운다
#   ./scripts/run_collect_functionbay.sh --viewer               카메라 창을 띄운다 (기본은 안 띄운다)
#   ./scripts/run_collect_functionbay.sh --shutdown rdfp        수집이 끝나면 ROS 쪽을 내린다
#   ./scripts/run_collect_functionbay.sh --skip-chart-wait      SignalChart 종료 확인을 건너뛴다
#   ./scripts/run_collect_functionbay.sh --check-only           선행 조건만 확인하고 끝낸다
#
# **데이터 루트에는 기본값이 없다** — `$RDFP_DATA_ROOT`(rdfp_env) 도 `--data-root` 도 없으면
# 시작하지 않는다. rosbag · videos · logs · dataset.yaml 은 그 아래에 생기지만 **레코더 mp4 는
# `image_pipeline.yaml` 의 `image_recorder.output_dir` 에 쌓인다** — 지우지 않는 원본이라 손으로
# 띄운 `rdfp_collect` 와 같은 보관 자리에 둔다. 시험 수집은 `--recordings-dir` 로 따로 둔다.
#
# `run_collect_isaac.sh` 의 펑션베이 판이다. **종료 처리 · 수집 계층 · rosbag · 자동 종료는
# 그쪽과 같은 코드다** — 한쪽을 고치면 다른 쪽도 본다. 왜 그렇게 하는지(rosbag 을 SIGINT 로
# 먼저 끝내는 이유, 자식 노드를 직접 거두는 이유, 뷰어를 argv 로 고르는 이유 …)는 그쪽
# 주석이 정본이다.
#
# **시뮬레이터 쪽은 띄우지 않는다.** 솔버 · 시뮬레이터(Windows) · `ros_tcp_endpoint` ·
# `/scene/start` 는 이 스크립트보다 먼저 끝나 있어야 한다
# (docs/backends/functionbay/펑션베이_시뮬레이터_사용법.md §2 ①~④). `--with-stack` 은 그
# 다음 단계인 제어 스택(⑤)과 트윈만 띄운다.
#
# 뜬 뒤에 **에피소드를 구동하는 것은 따로**다 (이 스크립트는 담기만 한다). 구동기는
# `robot-twin-client` 의 `robot-twin-collect-peg` 다(2026-12-06) — 회마다 `reset_scene peg_layout`
# (에피소드 밖) → `start_episode` → peg 옮기기 → `stop_episode`. 준비되면 명령을 출력한다.
#
# `--shutdown`, Ctrl-C, 띄운 것을 거두는 규칙은 Isaac 판과 같다. 단 **`--shutdown` 은
# `rdfp` 만 받는다** — 시뮬레이터가 Windows 쪽이라 여기서 내릴 수 없다(아래 ⑤).
#
#
# ── 1. Isaac 판과 다른 것 ────────────────────────────────────────────────────
#
# **① SignalChart 가 끝나야 준비된 것이다.** `/scene/start` 와 함께 차트가 자동 재생되어
# 팔·그리퍼가 움직이는데, 그 도중 `/input/*` 로 명령이 하나라도 가면 시뮬레이터가 토픽
# 모드로 바꾸고 차트를 버린다 — 팔·peg 가 중간 상태에 남는다. 그래서 "준비됐다"를 내기
# 전에 `fb_wait_chart.py` 로 차트 종료를 확인한다. 이미 끝났으면 몇 초(멈춤 3 s, 팔이 끝
# 자세에 없으면 차트 길이만큼) 안에 통과한다. 설정 DB(`FB_MMR_DATABASE`)를 못 읽는 등 판정을
# 못 하면 멈춘다 — 끝난 것을 알면 `--skip-chart-wait`.
#
# **② `/joint_states` stamp 가 벽시계여야 한다** (체크리스트 C-4). 시뮬레이터 원 stamp 는
# 회차마다 벽시계와 경과시간을 오가고 `joint_state_fusion` 이 벽시계로 정렬한다. 정렬이
# 꺼져 경과시간이면 적재가 에피소드 창으로 걸러 **rosbag 에는 남고 DB 에만 안 들어간다** —
# 다 모은 뒤에도 오류 없이. 그래서 표본 하나를 받아 지금 시간과 대조한다.
#
# **③ 레코더가 받을 카메라가 와야 한다.** 세션 레코더는 `camera_restamp` 의 출력(프로파일
# `camera.compressed_topic`)을 구독한다. 안 오면 mp4 가 0 프레임이고 frame clock(E1)이 서지
# 않아 export 가 통째로 막힌다 — 이것도 적재까지 가서야 드러난다.
#
# **④ 옛 bag 경고가 없다.** Isaac 은 sim 시계가 재기동마다 0 으로 되감겨 에피소드 키가 회차
# 간에 겹치지만, 펑션베이는 `use_sim_time: false` 이고 녹화 토픽이 전부 벽시계 축이라 키가
# 안 겹친다. 적재가 끝난 bag 을 `rosbag_dir` 밖으로 빼는 습관은 그대로 권한다.
#
# **⑤ 시뮬레이터는 여기서 못 내린다.** Windows 쪽 프로세스라 `--shutdown` 은 `rdfp`(ROS 쪽)만
# 받는다. `ros_tcp_endpoint` 는 다른 워크스페이스(tcp_ws)라 `kill_stack.sh --ros` 에 안 걸려
# 남는다 — 이어서 다시 모을 때 그대로 쓴다.
#
# **⑥ `--viewer` 는 제어 계층의 raw 디코더가 있어야 보인다.** 수집 계층 뷰어는 raw
# `/camera_image` 를 구독하는데, 펑션베이는 압축만 발행해 제어 계층이 `enable_camera:=true`
# 로 떠 있어야 그 raw 가 생긴다. `--with-stack` 은 `--viewer` 일 때 그렇게 띄우고, 이미 떠
# 있는 스택에 raw 발행자가 없으면 경고만 한다 — 수집에는 영향이 없다(레코더는 압축을 받는다).
#
# **⑦ servo 설정값 기록 노드가 servo 출력에 붙어 있는지 본다** (teleop 레이블 통일 P1a).
# teleop 에피소드의 관절-계획 레이블은 `/servo_setpoints` 에서만 나오는데, 펑션베이의 기록 노드
# (`servo_setpoint_recorder`)는 servo 출력(`servo.command_out_topic`)을 **탭으로** 구독할 뿐 제어
# 경로에 없다 — 죽거나 안 떠도 teleop 은 그대로 돌고 **기록만 조용히 빠진다.** 증상은 export 에서
# 그 에피소드가 `no_usable_operation` 으로 제외되는 것뿐이다. teleop 을 안 하면 메시지가 안
# 흐르므로 표본으로는 못 본다 — 그래프에서 그 토픽의 구독자로 있는지 본다. 2026-12-11 이전
# 빌드로 띄운 스택에는 이 노드가 없다 — 재빌드 후 제어 스택을 다시 띄운다. **막지 않고 경고만
# 한다** — 트윈 구동 에피소드는 R1 · R2 로 레이블이 서므로 이 노드가 없어도 잃는 것이 없고,
# 이 스크립트는 이번 수집에 teleop 을 섞을지 모른다. teleop 을 쓸 거라면 경고를 보고 멈춘다.
#
#
# ── 2. 관련 문서 ─────────────────────────────────────────────────────────────
#
#   docs/backends/functionbay/펑션베이_시뮬레이터_사용법.md   **띄우는 순서** (§2) — 솔버부터
#                                                         차트 종료 대기까지
#   docs/backends/functionbay/펑션베이_인수_체크리스트.md     C-4 (stamp) 등 수집 판정
#   docs/collect/수집_계층_얹기_절차서.md                    rdfp_collect 의 백엔드 중립 설명
#   docs/collect/rosbag_명령_가이드.md                       녹화 · 적재 · 정리
#   scripts/run_collect_isaac.sh                            같은 일의 Isaac 판 (공통 부분의 근거)
set -euo pipefail

WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_ROOT="${RDFP_DATA_ROOT:-}"      # 기본값이 없다 — 비면 아래에서 멈춘다
RECORDINGS_DIR=""                    # 비면 image_pipeline.yaml 의 image_recorder.output_dir
TWIN_HOST="${RDFP_TWIN_HOST:-127.0.0.1}"
TWIN_PORT="${RDFP_TWIN_PORT:-8801}"
TWIN_ID="${RDFP_TWIN_ID:-rdfp01}"   # 펑션베이 트윈의 id (2026-10-25)
CHECK_ONLY=0
VIEWER=0
WITH_STACK=0
SKIP_CHART=0
STARTED_STACK=0    # 우리가 띄웠으면 1 — 그때만 우리가 거둔다
SHUTDOWN=""          # "" | rdfp — 비면 자동 종료를 안 한다
SHUTDOWN_ARMED=0     # 정상 종료 경로를 탔을 때만 1 (Ctrl-C 에서는 스택을 안 내린다)
# 표본 stamp 와 지금 시점의 차이가 이보다 크면 벽시계 축이 아니다. 정렬된 stamp 는 수신보다
# 수십 ms 앞서고 `ros2 topic echo` 기동이 1~2 s 걸리므로 넉넉히 잡는다 — 경과시간이면 차이가
# 수십 년이라 경계값에 민감하지 않다.
STAMP_LAG_LIMIT_SEC=10

while [[ $# -gt 0 ]]; do
    case "$1" in
        --data-root) DATA_ROOT="$2"; shift 2 ;;
        --recordings-dir) RECORDINGS_DIR="$2"; shift 2 ;;
        --viewer) VIEWER=1; shift ;;
        --with-stack) WITH_STACK=1; shift ;;
        --shutdown) SHUTDOWN="$2"; shift 2 ;;
        --skip-chart-wait) SKIP_CHART=1; shift ;;
        --check-only) CHECK_ONLY=1; shift ;;
        -h|--help) sed -n '2,33p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option: $1 (try --help)" >&2; exit 2 ;;
    esac
done

case "$SHUTDOWN" in
    ""|rdfp) ;;
    all) echo "--shutdown all 은 펑션베이에서 못 쓴다 — 시뮬레이터가 Windows 쪽이다 (rdfp 만 받는다)" >&2
         exit 2 ;;
    *) echo "unknown --shutdown: $SHUTDOWN (rdfp)" >&2; exit 2 ;;
esac

fail() { echo "[collect] 실패: $*" >&2; exit 1; }

# **데이터 루트에는 숨은 기본값이 없다** (2026-11-27). 예전에는 비면 `~/rdfp_data` 로
# 떨어졌는데, rdfp_env 를 안 켠 셸에서 모으면 적재 설정(`/data/rdfp`)이 그 녹화를 조용히 못
# 찾았다 — `record_rosbag.sh` 가 같은 이유로 기본값을 없앤 것에 맞춘다. 상대 경로는 절대
# 경로로 바꾼다 — `dataset.yaml` 에 적히면 적재를 어디서 돌리느냐에 따라 뜻이 바뀐다.
[[ -n "$DATA_ROOT" ]] \
    || fail "데이터 루트가 없다 — rdfp_env 를 켜거나(RDFP_DATA_ROOT) --data-root DIR 을 준다"
DATA_ROOT="$(realpath -m "$DATA_ROOT")"

TOPICS_FILE="$WS_ROOT/config/recording_topics.list"
ROSBAG_DIR="$DATA_ROOT/rosbag"
VIDEOS_DIR="$DATA_ROOT/videos"
LOG_DIR="$DATA_ROOT/logs"
DATASET_YAML="$DATA_ROOT/dataset.yaml"

# ── 종료 처리 ────────────────────────────────────────────────────────────────
#
# **rosbag 을 먼저, SIGINT 로 끝낸다** — 그래야 `metadata.yaml` 이 남는다. 수집 계층은 그
# 뒤, 스택은 가장 마지막이다. 근거는 run_collect_isaac.sh 의 같은 절.
COLLECT_PID=""
ROSBAG_PID=""

# 프로세스의 자손 PID 를 전부 모은다 (깊이 무관). 이름(`pkill -f`)이 아니라 부모-자식
# 관계로 고른다 — 이름으로 고르면 다른 스택이나 자기 자신까지 잡는다.
_descendants() {
    local pid="$1" child
    for child in $(pgrep -P "$pid" 2>/dev/null || true); do
        echo "$child"
        _descendants "$child"
    done
}

cleanup() {
    trap - INT TERM EXIT
    # **정리는 끝까지 간다.** 트랩 안에서도 `set -e` 가 살아 있어, 한 줄이 실패하면 거기서
    # 끝나 버린다 — 실제로 선행 확인 단계(아직 `rosbag/` 이 없다)에서 아래 `find` 파이프가
    # 실패해 **우리가 띄운 스택을 안 거두고** 성공도 종료 코드 1 로 바뀌었다. 끄면 트랩이
    # 끝까지 돌고 종료 코드는 `exit` 에 준 값 그대로다.
    set +e
    echo
    if [[ -n "$ROSBAG_PID" ]] && kill -0 "$ROSBAG_PID" 2>/dev/null; then
        echo "[collect] rosbag 종료 (SIGINT — metadata.yaml 을 남기려면 이것이어야 한다)"
        kill -INT "$ROSBAG_PID" 2>/dev/null || true
        for _ in $(seq 1 100); do kill -0 "$ROSBAG_PID" 2>/dev/null || break; sleep 0.2; done
        kill -0 "$ROSBAG_PID" 2>/dev/null && { echo "[collect] 20초 내 미종료 — SIGKILL"; \
            kill -9 "$ROSBAG_PID" 2>/dev/null || true; }
    fi
    if [[ -n "$COLLECT_PID" ]] && kill -0 "$COLLECT_PID" 2>/dev/null; then
        echo "[collect] 수집 계층 종료"
        # 자식 목록을 신호 *전에* 찍어 둔다 — 부모가 죽으면 자식이 init 으로 재부모화된다.
        local kids
        kids="$(_descendants "$COLLECT_PID")"
        kill -INT "$COLLECT_PID" 2>/dev/null || true
        for _ in $(seq 1 50); do kill -0 "$COLLECT_PID" 2>/dev/null || break; sleep 0.2; done
        # 백그라운드 `ros2 launch` 는 SIGINT 를 받아도 자식 노드가 살아남는다 — 직접 거둔다.
        local survivors=""
        for p in $kids; do kill -0 "$p" 2>/dev/null && survivors+=" $p"; done
        if [[ -n "$survivors" ]]; then
            echo "[collect] 남은 자식 노드 정리:$survivors"
            # shellcheck disable=SC2086
            kill -TERM $survivors 2>/dev/null || true
            for _ in $(seq 1 25); do
                local still=""
                for p in $survivors; do kill -0 "$p" 2>/dev/null && still+=" $p"; done
                [[ -z "$still" ]] && break
                sleep 0.2
            done
            for p in $survivors; do
                kill -0 "$p" 2>/dev/null && { echo "[collect] 미종료 → SIGKILL $p"; \
                    kill -9 "$p" 2>/dev/null || true; }
            done
        fi
        kill -TERM "$COLLECT_PID" 2>/dev/null || true
    fi
    # `metadata.yaml` 이 실제로 생겼는지 본다 — 없으면 그 세션은 적재에서 조용히 빠진다.
    local session_dir
    session_dir="$(find "$ROSBAG_DIR" -mindepth 2 -maxdepth 2 -type d -name 'session_*' \
                   -newermt '-1 day' 2>/dev/null | sort | tail -1)"
    if [[ -n "$session_dir" ]]; then
        if [[ -f "$session_dir/metadata.yaml" ]]; then
            echo "[collect] bag OK: $session_dir"
        else
            echo "[collect] ⚠️ metadata.yaml 이 없다 — 이대로면 import 가 조용히 건너뛴다"
            echo "[collect]    복구: ros2 bag reindex -s mcap '$session_dir'"
        fi
    fi
    # 시작할 때 있던 옛 세션만 골라 보관 위치로 옮기는 명령을 보인다 — 이번 회차 세션은 건드리지 않는다.
    if (( ${#OLD_SESSIONS[@]} > 0 )); then
        echo "[collect] 적재 전에 이전 세션 ${#OLD_SESSIONS[@]}개를 따로 둔다 (이번 회차 세션은 그대로):"
        local old
        for old in "${OLD_SESSIONS[@]}"; do
            [[ -d "$old" ]] || continue
            local day; day="$(basename "$(dirname "$old")")"
            echo "[collect]   mkdir -p '$DATA_ROOT/rosbag_imported/$day' && mv '$old' '$DATA_ROOT/rosbag_imported/$day/'"
        done
    fi
    if [[ -f "$DATASET_YAML" ]]; then
        echo "[collect] 적재:  rdfpctl import --config $DATASET_YAML"
        _config_warning
    fi

    # 스택은 가장 마지막에, `--shutdown rdfp` 로 정상 종료했거나 **우리가 띄웠을 때만**
    # 내린다. 사람이 따로 띄운 스택은 계속 쓸 수 있어야 한다. 시뮬레이터와 endpoint 는
    # 어느 경우에도 남는다(위 ⑤).
    if [[ "$SHUTDOWN_ARMED" == "1" || "$STARTED_STACK" == "1" ]]; then
        echo "[collect] 로봇 스택 종료 — 시뮬레이터 · endpoint 는 남긴다"
        "$WS_ROOT/scripts/kill_stack.sh" --ros 2>&1 | sed 's/^/[collect]   /' || true
    fi
}
OLD_SESSIONS=()   # 시작 때 있던 옛 bag 세션 — 아래에서 채운다. trap 이 먼저 돌 수 있어 여기서 선언한다
CONFIG_DIFF=""    # 회차 설정과 `--config` 없이 쓰일 설정의 차이 — dataset.yaml 을 쓴 뒤 채운다

# **회차 설정이 `--config` 없이 쓰일 설정과 다르면 크게 알린다** (2026-11-30). 적재는 `--config` 를
# 빼면 이 회차의 dataset.yaml 이 아니라 RDFP_DATASET_CONFIG(없으면 워크스페이스 설정)를 쓴다 —
# `--data-root` · `--recordings-dir` 로 바꿔 모은 회차를 그렇게 적재하면 다른 bag · 영상 자리를 보고,
# 오류 없이 결과가 비거나 영상 프레임이 0 건이 된다. 비교는 적재와 같은 코드가 한다.
_config_diff() {
    python3 - "$DATASET_YAML" <<'PY' 2>&1 || true
import sys
from rdfp.dataset.cli_common import default_config_differences
for line in default_config_differences(sys.argv[1]):
    print(line)
PY
}
_config_warning() {
    if [[ -n "$CONFIG_DIFF" ]]; then
        echo "[collect] ⚠️ 이 회차는 --config 없이 쓰일 설정과 다르다 — 적재할 때 반드시 --config $DATASET_YAML 을 준다"
        sed 's/^/[collect]    /' <<< "$CONFIG_DIFF"
    else
        echo "[collect]    (--config 를 빼도 같은 경로 · 토픽 · DB 를 본다)"
    fi
}
trap cleanup INT TERM EXIT

# ── 선행 조건 ────────────────────────────────────────────────────────────────

# 펑션베이 전용 도메인(41) — 이 셸 · ros_tcp_endpoint 가 31 이면 같은 LAN 의 다른 PC 스택과 섞인다(2026-12-17).
# shellcheck source=functionbay/fb_domain.sh
source "$WS_ROOT/scripts/functionbay/fb_domain.sh"
fb_require_domain collect || exit 1

command -v ros2 >/dev/null 2>&1 || fail "ros2 가 없다 — install/setup.bash 를 소싱한다"

# **ros2 CLI 데몬을 먼저 띄운다** (2026-11-27). 아래 확인들(`ros2 node list` · `service list` ·
# `topic echo`)이 데몬을 거치는데, 데몬이 없으면 그 명령이 데몬을 스스로 띄워야 하고 이 머신에서는
# 그것이 성공하지 않아 `timeout` 에 걸리기를 되풀이했다 — "move_group 대기 ....." 에서 몇 분씩
# 멈췄다. 직접 `ros2 daemon start` 하면 0.4 s 에 뜬다(이미 떠 있으면 그대로 둔다). 데몬이 없어지는
# 것 자체는 정상이다 — 끝낼 때 부르는 `kill_stack.sh --ros` 가 죽은 노드 캐시를 지우려고 함께 내린다.
timeout 20 ros2 daemon start >/dev/null 2>&1 \
    || echo "[collect] ⚠️ ros2 daemon start 가 실패했다 — 아래 확인이 시간 초과로 늘어질 수 있다"

# **레코더 mp4 자리는 `image_pipeline.yaml` 의 `image_recorder.output_dir` 가 정본이다**
# (2026-11-27). 데이터 루트를 따르지 않는다 — rosbag 은 적재 뒤 지우지만 mp4 는 데이터셋의
# 원본으로 남는 보관물이고, 손으로 띄운 `rdfp_collect` 도 같은 값을 쓰므로 어느 길로 모아도
# 한 곳에 쌓인다. launch 와 같은 로더로 읽는다 — 여기 경로를 적어 두면 YAML 과 갈린다.
if [[ -n "$RECORDINGS_DIR" ]]; then
    recordings_source="--recordings-dir"
else
    # 키가 없거나(KeyError) 값이 비면(ValueError) `recorder_output_dir` 가 거부한다 — 그
    # 마지막 줄을 그대로 보여 준다. `ModuleNotFoundError` 면 셸이 빌드보다 먼저 source 됐다.
    if ! RECORDINGS_DIR="$(python3 -c "from robot_control.launch_helpers.image_pipeline import load_config, recorder_output_dir
print(recorder_output_dir(load_config()))" 2>&1)"; then
        fail "image_pipeline.yaml 의 image_recorder.output_dir 를 못 읽었다 — ${RECORDINGS_DIR##*$'\n'}"
    fi
    RECORDINGS_DIR="${RECORDINGS_DIR##*$'\n'}"   # 경로는 마지막 줄이다 — import 경고가 앞에 섞일 수 있다
    recordings_source="image_pipeline.yaml"
fi
RECORDINGS_DIR="$(realpath -m "$RECORDINGS_DIR")"
echo "[collect] 레코더 mp4: $RECORDINGS_DIR ($recordings_source)"

# **카메라 토픽이 녹화 목록에 살아 있으면 막는다** — 레코더 mp4 등록과 겹쳐 import 가
# UNIQUE 제약으로 죽는다. 펑션베이 카메라는 압축이라 bag 경로로는 애초에 적재되지도 않는다.
if grep -qE '^[[:space:]]*/.*camera.*image' "$TOPICS_FILE"; then
    fail "$TOPICS_FILE 에 카메라 토픽이 살아 있다 — 레코더 mp4 등록과 겹쳐 import 가 죽는다"
fi

# 레코더가 구독할 압축 토픽은 **프로파일에서 읽는다** — 여기 적어 두면 프로파일과 갈린다.
CAMERA_TOPIC="$(python3 -c "from robot_control.backends import get_backend
print(get_backend('panda_functionbay').value('camera', 'compressed_topic'))" 2>/dev/null)" \
    || fail "백엔드 프로파일을 못 읽었다 — colcon build 후 install/setup.bash 를 소싱한다"
# servo 출력 토픽 — 설정값 기록 노드가 탭으로 구독하는 곳이다(⑦). 이것도 프로파일이 정본이다.
SERVO_COMMAND_TOPIC="$(python3 -c "from robot_control.backends import get_backend
print(get_backend('panda_functionbay').value('servo', 'command_out_topic'))" 2>/dev/null)" \
    || fail "백엔드 프로파일을 못 읽었다 — colcon build 후 install/setup.bash 를 소싱한다"

TWIN_URL="http://$TWIN_HOST:$TWIN_PORT/api/v1/robot_twins/$TWIN_ID"

# **`joint_state_fusion` 과 `move_group` 이 둘 다 있어야 스택이 선 것이다.** 앞은 펑션베이
# 전용이라 다른 백엔드 스택과 구분되고, 뒤는 `readiness_gate` 가 첫 관절 보고를 받은 뒤에야
# 뜨므로 시뮬레이터와 한 번은 이어졌다는 뜻이다.
_stack_up() {
    local nodes
    nodes="$(timeout 20 ros2 node list 2>/dev/null || true)"
    grep -qx '/joint_state_fusion' <<<"$nodes" && grep -qx '/move_group' <<<"$nodes"
}
_twin_health() { curl -sf --max-time 5 "$TWIN_URL/health" 2>/dev/null || true; }

# **우리가 띄운 스택이 죽었는지는 launch 로그로 본다** (2026-12-14). 스택이 선 것으로 보인 뒤에
# launch 가 예외로 죽으면(설치본에 없는 실행 파일 등) 다음 확인이 "제어 스택이 없다 — --with-stack 을
# 준다" 로 엉뚱하게 실패했다(Isaac 에서 실제로 그랬다). launch 는 예외 뒤에도 자식을 거두느라 몇 초 살아
# 있어 `kill -0` 으로는 못 잡는다 — 그래서 로그의 `[ERROR] [launch]` 줄을 먼저 보고, 없으면 프로세스가
# 끝났는지 본다. 죽었으면 원인 줄을 내고 0 을 돌려준다. 우리가 띄우지 않은 스택은 판단하지 않는다.
STACK_LOG="$LOG_DIR/panda_functionbay.log"
_stack_launch_error() {
    [[ -n "${STACK_PID:-}" ]] || return 1
    local errs
    errs="$(grep -aE '^\[ERROR\] \[launch\]' "$STACK_LOG" 2>/dev/null | head -3 || true)"
    if [[ -n "$errs" ]]; then
        printf '%s\n' "$errs"
        return 0
    fi
    kill -0 "$STACK_PID" 2>/dev/null && return 1
    echo "launch 가 끝났다 — 로그 끝:"
    tail -n 5 "$STACK_LOG" 2>/dev/null || true
    return 0
}
_fail_if_stack_died() {
    local why
    why="$(_stack_launch_error)" || return 0
    echo >&2
    fail "제어 스택 launch 가 죽었다 — $STACK_LOG (설치본에 없는 실행 파일이면 colcon build 를 다시 한다)
$why"
}

# 토픽 표본 하나의 `header.stamp` 가 지금보다 몇 초 뒤처졌는지 출력한다. 못 받으면 빈 출력.
_stamp_lag() {
    local topic="$1" out sec nsec
    out="$(timeout 10 ros2 topic echo "$topic" --once --field header.stamp 2>/dev/null || true)"
    sec="$(awk '/^sec:/ {print $2; exit}' <<<"$out")"
    nsec="$(awk '/^nanosec:/ {print $2; exit}' <<<"$out")"
    [[ -n "$sec" && -n "$nsec" ]] || return 0
    python3 -c 'import sys, time; print(f"{time.time() - int(sys.argv[1]) - int(sys.argv[2]) * 1e-9:.3f}")' \
        "$sec" "$nsec"
}

# 토픽의 구독자 노드 이름을 한 줄에 하나씩 출력한다(네임스페이스 없이). 못 읽으면 빈 출력.
_topic_subscribers() {
    timeout 15 ros2 topic info -v "$1" 2>/dev/null \
        | awk '/^Node name:/ {name = $3} /^Endpoint type: SUBSCRIPTION/ {print name}' || true
}

_lag_ok() { python3 -c 'import sys; sys.exit(0 if abs(float(sys.argv[1])) <= float(sys.argv[2]) else 1)' "$1" "$2"; }

# ── `--with-stack`: 제어 스택과 트윈을 직접 띄운다 ──────────────────────────
#
# **시뮬레이터 · endpoint · `/scene/start` 는 여기 없다** (위 머리말). 스택은 시작만으로는
# `/input/*` 에 아무것도 안 내므로 차트 도중에 띄워도 된다 — 팔을 움직이는 일만 ① 뒤로 미룬다.
#
# ⚠️ **이미 떠 있으면 띄우지 않는다.** 둘씩 띄우면 노드가 두 벌이 된다.
if [[ "$WITH_STACK" == "1" ]]; then
    mkdir -p "$LOG_DIR"
    if _stack_up; then
        echo "[collect] 제어 스택이 이미 떠 있다 — 그대로 쓴다"
    else
        stack_args=()
        # 수집 계층 뷰어가 볼 raw 를 제어 계층이 되살린다 (위 ⑥).
        [[ "$VIEWER" == "1" ]] && stack_args+=("enable_camera:=true")
        echo "[collect] 제어 스택 기동 (로그: $STACK_LOG)"
        "$WS_ROOT/scripts/run_panda_functionbay.sh" "${stack_args[@]+"${stack_args[@]}"}" \
            > "$STACK_LOG" 2>&1 &
        STACK_PID=$!
        STARTED_STACK=1
        # `readiness_gate` 가 첫 관절 보고를 기다린다(기본 60 s) — 못 받으면 launch 가 통째로 죽는다.
        echo -n "[collect] 시뮬레이터 연결 · move_group 대기 "
        for _ in $(seq 1 90); do
            _stack_up && { echo "— 준비됨"; break; }
            if why="$(_stack_launch_error)"; then
                echo
                fail "제어 스택이 죽었다 — $STACK_LOG (readiness_gate 타임아웃이면 endpoint · /scene/start · ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} 을 본다)
$why"
            fi
            echo -n '.'; sleep 2
        done
        _fail_if_stack_died
        _stack_up || fail "move_group 이 180초 안에 안 섰다 — $STACK_LOG"
    fi

    if [[ -z "$(_twin_health)" ]]; then
        echo "[collect] 트윈 기동 (로그: $LOG_DIR/robot_twin.log)"
        "$WS_ROOT/scripts/run_robot_twin.sh" --twin "$TWIN_ID" > "$LOG_DIR/robot_twin.log" 2>&1 &
        TWIN_PID=$!
        STARTED_STACK=1
        echo -n "[collect] 트윈 대기 "
        for _ in $(seq 1 45); do
            [[ -n "$(_twin_health)" ]] && { echo "— 준비됨"; break; }
            kill -0 "$TWIN_PID" 2>/dev/null || fail "트윈이 죽었다 — $LOG_DIR/robot_twin.log"
            _fail_if_stack_died
            echo -n '.'; sleep 2
        done
    fi
fi

echo "[collect] 제어 스택 확인 …"
_fail_if_stack_died
_stack_up || fail "제어 스택이 없다 — ./scripts/run_panda_functionbay.sh 를 먼저 띄우거나 --with-stack 을 준다 (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>})"

echo "[collect] 트윈 확인 …"
HEALTH="$(_twin_health)"
[[ -n "$HEALTH" ]] || fail "트윈이 없다 ($TWIN_URL) — ./scripts/run_robot_twin.sh --twin $TWIN_ID 를 띄우거나 --with-stack 을 준다"
# **HTTP 가 답해도 move_group 은 아직 초기화 중일 수 있다** (2026-12-13) — 트윈은 포트를 ROS 초기화
# **전에** 잡고 MoveGroup 클라이언트는 그 뒤 별도 스레드에서 만든다(SRDF 조회 등, 수 초 ~ 30 초).
# 그래서 `--with-stack` 으로 방금 띄운 트윈은 위 "트윈 대기" 를 0.2 초 만에 지나 여기서 `NOT_READY` 로
# 걸렸다. READY 가 될 때까지 기다리되, 초기화가 실패했으면(`move_group_error` — 트윈은 다시 시도하지
# 않는다) 바로 멈춘다.
if ! grep -q '"move_group":"READY"' <<<"$HEALTH"; then
    echo -n "[collect] 트윈 move_group 대기 "
    for _ in $(seq 1 45); do
        [[ -n "$HEALTH" ]] || fail "트윈이 응답하지 않는다 ($TWIN_URL) — $LOG_DIR/robot_twin.log"
        grep -q '"move_group_error":null' <<<"$HEALTH" \
            || fail "트윈의 MoveGroup 초기화가 실패했다 — 트윈을 다시 띄운다 ($LOG_DIR/robot_twin.log): $HEALTH"
        _fail_if_stack_died
        echo -n '.'; sleep 2
        HEALTH="$(_twin_health)"
        grep -q '"move_group":"READY"' <<<"$HEALTH" && { echo "— 준비됨"; break; }
    done
    grep -q '"move_group":"READY"' <<<"$HEALTH" \
        || fail "트윈의 move_group 이 90초 안에 준비되지 않았다: $HEALTH"
fi
# 트윈이 이 환경의 것인가. 트윈은 환경마다 id 가 달라(`rdfp01` · `panda01`) 다른
# 환경의 트윈이 떠 있으면 대개 위 health 가 404 로 비어 걸리지만, **`RDFP_TWIN_ID` 를 바꿔 주면
# 통과한다** — 그대로 가면 이 스택 위에서 엉뚱한 설정(명령 채널 ·
# 시계)의 트윈이 에러 없이 명령을 낸다. 트윈 메타의 `backend` 로 가른다.
TWIN_BACKEND="$(curl -sf --max-time 5 "$TWIN_URL" 2>/dev/null \
    | python3 -c 'import json, sys; print(json.load(sys.stdin).get("backend") or "")' 2>/dev/null || true)"
[[ "$TWIN_BACKEND" == panda_functionbay ]] \
    || fail "떠 있는 트윈이 이 환경의 것이 아니다 (backend: ${TWIN_BACKEND:-<없음>}, 기대: panda_functionbay) — 그 트윈을 내리고 ./scripts/run_robot_twin.sh --twin $TWIN_ID 를 띄운다"

# ② `/joint_states` 가 오고, 그 stamp 가 벽시계 축인가 (C-4).
echo "[collect] /joint_states stamp 확인 (C-4) …"
lag="$(_stamp_lag /joint_states)"
[[ -n "$lag" ]] || fail "/joint_states 가 10초 안에 안 온다 — 시뮬레이션이 돌고 있나(/scene/start), endpoint 가 떠 있나"
_lag_ok "$lag" "$STAMP_LAG_LIMIT_SEC" \
    || fail "/joint_states stamp 가 벽시계가 아니다 (지금 − stamp = ${lag} s) — 적재에서 조용히 빠진다. joint_state_fusion 의 stamp_source 와 기동 로그 'stamp offset established' 를 본다"
echo "[collect]   벽시계 축 (지금 − stamp = ${lag} s)"

# ③ 레코더가 구독할 카메라가 오는가.
echo "[collect] 카메라 확인 ($CAMERA_TOPIC) …"
lag="$(_stamp_lag "$CAMERA_TOPIC")"
[[ -n "$lag" ]] || fail "$CAMERA_TOPIC 가 10초 안에 안 온다 — 이대로면 mp4 가 0 프레임이고 export 가 막힌다. 제어 스택의 camera_restamp 와 원본 /camera_image/compressed 를 본다"
_lag_ok "$lag" "$STAMP_LAG_LIMIT_SEC" \
    || fail "$CAMERA_TOPIC stamp 가 벽시계가 아니다 (지금 − stamp = ${lag} s) — camera_restamp 를 본다"
echo "[collect]   수신 중 (지금 − stamp = ${lag} s)"

# ⑦ servo 설정값 기록 노드가 servo 출력을 구독하는가 (teleop 레이블 — 머리말 ⑦).
echo "[collect] servo 설정값 기록 노드 확인 ($SERVO_COMMAND_TOPIC → /servo_setpoints) …"
if grep -qx 'servo_setpoint_recorder' <<<"$(_topic_subscribers "$SERVO_COMMAND_TOPIC")"; then
    echo "[collect]   구독 중"
else
    # 트윈 구동 수집은 R1 · R2 로 레이블이 서므로 막지 않는다 (머리말 ⑦).
    echo "[collect] ⚠️ servo_setpoint_recorder 가 $SERVO_COMMAND_TOPIC 를 구독하지 않는다"
    echo "[collect]    트윈 구동만 모으면 상관없다. **teleop 을 섞으면** 그 에피소드의 레이블(/servo_setpoints)이"
    echo "[collect]    조용히 빠져 export 에서 no_usable_operation 으로 제외된다 — 그럴 거면 여기서 멈추고"
    echo "[collect]    2026-12-11 이전 빌드로 띄운 스택이면 colcon build 후 제어 스택을 다시 띄우고, 아니면 제어 스택"
    echo "[collect]    로그(--with-stack 이면 $LOG_DIR/panda_functionbay.log)에서 그 노드의 기동 오류를 본다"
fi

# ⑥ `--viewer` 인데 raw 발행자가 없으면 창이 비어 있게 된다 — 경고만 한다.
if [[ "$VIEWER" == "1" ]]; then
    raw_pubs="$(timeout 10 ros2 topic info /camera_image 2>/dev/null \
                | awk '/Publisher count/ {print $3}' || true)"
    if [[ "${raw_pubs:-0}" == "0" ]]; then
        echo "[collect] ⚠️ /camera_image 발행자가 없다 — 카메라 창이 비어 있게 된다"
        echo "[collect]    제어 스택을 enable_camera:=true 로 다시 띄우면 보인다 (수집에는 영향 없음)"
    fi
fi

# ① SignalChart 가 끝났는가.
if [[ "$SKIP_CHART" == "1" ]]; then
    echo "[collect] SignalChart 종료 확인을 건너뛴다 (--skip-chart-wait)"
else
    echo "[collect] SignalChart 종료 확인 (fb_wait_chart.py) …"
    set +e
    PYTHONUNBUFFERED=1 "$WS_ROOT/scripts/functionbay/fb_wait_chart.py" 2>&1 | sed 's/^/[collect]   /'
    chart_code=${PIPESTATUS[0]}
    set -e
    case "$chart_code" in
        0) ;;
        1) fail "차트가 시간 안에 안 끝났다 — 팔이 계속 움직이고 있다. 시뮬레이터 화면을 본다" ;;
        2) fail "/output/panda_joint 보고가 안 온다 — 시뮬레이션을 시작했나(/scene/start), endpoint 가 떠 있나" ;;
        3) fail "차트를 못 읽어 판정하지 못했다 — FB_MMR_DATABASE 를 확인하거나, 끝난 것을 알면 --skip-chart-wait" ;;
        *) fail "fb_wait_chart.py 가 코드 $chart_code 로 끝났다" ;;
    esac
fi

if [[ "$CHECK_ONLY" == "1" ]]; then
    echo "[collect] 선행 조건 OK (--check-only 라 여기서 끝낸다)"
    exit 0
fi

# ── 제어 계층 뷰어를 내린다 ──────────────────────────────────────────────────
#
# 제어 스택을 `enable_image_viewer:=true` 로 띄웠다면 창이 둘이 된다 — 수집 계층 것만 남긴다.
# argv 앞 두 원소가 **그 실행 파일 자체**인 프로세스만 고른다 (run_collect_isaac.sh 의 같은 절).
# `camera_republish` 는 건드리지 않는다 — 수집 계층 뷰어가 그 raw 를 본다.
_viewer_pids() {
    local target="$1" pid argv0 i
    for pid in /proc/[0-9]*; do
        pid="${pid#/proc/}"
        [[ "$pid" == "$$" ]] && continue
        i=0
        while IFS= read -r -d '' argv0; do
            [[ "$argv0" == *"$target" ]] && { echo "$pid"; break; }
            i=$((i + 1)); [[ "$i" -ge 2 ]] && break
        done < "/proc/$pid/cmdline" 2>/dev/null
    done
}

viewer_pids="$(_viewer_pids 'robot_control/lib/robot_control/image_viewer_node' || true)"
if [[ -n "$viewer_pids" ]]; then
    echo "[collect] 제어 계층 뷰어 종료: $(echo "$viewer_pids" | tr '\n' ' ')"
    # shellcheck disable=SC2086
    kill -INT $viewer_pids 2>/dev/null || true
fi
echo "[collect] 카메라 창: $([[ "$VIEWER" == "1" ]] && echo '켬 (--viewer)' || echo '끔')"

# **이전 회차 bag 이 있으면 목록만 기억해 두고, 옮길 명령은 수집이 끝난 뒤(`cleanup`) 보인다** (2026-11-28).
# 시작할 때 "빼낸다"고 하면 안 된다 — 녹화는 곧 시작하므로 그때 `rosbag clear` 를 돌리면 녹화 중인
# 세션까지 지워진다. rosbag2 는 지워진 파일에 열린 핸들로 계속 쓰다가 다음 split 에서 죽고, 그 회차가
# 통째로 사라진다(Isaac 수집에서 실제로 68 에피소드를 잃었다).
if [[ -d "$ROSBAG_DIR" ]]; then
    mapfile -t OLD_SESSIONS < <(find "$ROSBAG_DIR" -mindepth 2 -maxdepth 2 -type d -name 'session_*' 2>/dev/null | sort)
fi
if (( ${#OLD_SESSIONS[@]} > 0 )); then
    echo "[collect] ⚠️ $ROSBAG_DIR 에 이전 세션 ${#OLD_SESSIONS[@]}개가 있다 — 이번 회차와 따로 적재한다"
    echo "[collect]    **수집 중에는 지우거나 옮기지 않는다** — 녹화 중인 세션까지 지워지면 회차가 통째로 사라진다"
    echo "[collect]    옮길 명령은 수집을 끝낼 때 보인다"
fi
mkdir -p "$ROSBAG_DIR" "$RECORDINGS_DIR" "$VIDEOS_DIR" "$LOG_DIR"


# ── 수집 계층 ────────────────────────────────────────────────────────────────

echo "[collect] 수집 계층 기동 (로그: $LOG_DIR/rdfp_collect.log)"
collect_viewer_arg="false"
[[ "$VIEWER" == "1" ]] && collect_viewer_arg="true"

ros2 launch rdfp rdfp_collect.launch.py backend:=panda_functionbay \
    image_recorder_output_dir:="$RECORDINGS_DIR" \
    enable_image_viewer:="$collect_viewer_arg" \
    > "$LOG_DIR/rdfp_collect.log" 2>&1 &
COLLECT_PID=$!

# 서비스가 설 때까지 기다린다 — 먼저 rosbag 을 띄우면 첫 `/session` 전이를 놓칠 수 있다.
echo -n "[collect] session_control 대기 "
for _ in $(seq 1 60); do
    if timeout 5 ros2 service list 2>/dev/null | grep -q '^/session_control/start_episode$'; then
        echo "— 준비됨"; break
    fi
    kill -0 "$COLLECT_PID" 2>/dev/null || fail "수집 계층이 죽었다 — $LOG_DIR/rdfp_collect.log"
    echo -n '.'; sleep 1
done
timeout 5 ros2 service list 2>/dev/null | grep -q '^/session_control/start_episode$' \
    || fail "session_control 이 60초 안에 서지 않았다 — $LOG_DIR/rdfp_collect.log"

# ── 데이터셋 설정 ────────────────────────────────────────────────────────────
#
# 네 경로(rosbag · mp4 · 레코더 출력 · 녹화 목록)를 여기서 한 번에 정해 적어 둔다 — 손으로
# 옮겨 적다 `recordings_dir` 이 갈리면 `image_frames` 가 0 이 되어 export 가 막힌다.
# rosbag 보다 먼저 쓴다 — `rosbag.sh record --config` 가 이 설정과 녹화 목록을 대조한다.
cat > "$DATASET_YAML" <<EOF
# ./scripts/run_collect_functionbay.sh 가 생성했다 ($(date '+%F %T')). 손으로 고쳐도 되지만
# 다음 실행이 덮어쓴다.
rosbag_dir:     $ROSBAG_DIR
output_mp4_dir: $VIDEOS_DIR
recordings_dir: $RECORDINGS_DIR
topics_file:    $TOPICS_FILE
db:
  dsn_env: RDFP_DB_DSN
  schema: public
EOF

CONFIG_DIFF="$(_config_diff)"
if [[ -n "$CONFIG_DIFF" ]]; then
    _config_warning
fi

# ── rosbag ───────────────────────────────────────────────────────────────────
#
# `rosbag.sh` 는 녹화까지 `exec` 로 넘기므로 `$!` 가 곧 `ros2 bag record` 의 PID 다.
echo "[collect] rosbag 기동 (로그: $LOG_DIR/rosbag.log)"
"$WS_ROOT/scripts/rosbag.sh" record \
    --topics-file "$TOPICS_FILE" --rosbag-dir "$ROSBAG_DIR" --config "$DATASET_YAML" \
    > "$LOG_DIR/rosbag.log" 2>&1 &
ROSBAG_PID=$!
sleep 3
kill -0 "$ROSBAG_PID" 2>/dev/null || fail "rosbag 이 뜨지 못했다 — $LOG_DIR/rosbag.log"

cat <<EOF

[collect] 준비됐다. 다른 터미널에서 에피소드 경계를 찍고 작업을 돌린다.
  구동기 (robot-twin-client 저장소 — ROS 없이 돈다):

    robot-twin-collect-peg --repeat 20 --twin-id $TWIN_ID     # 회마다 reset_scene peg_layout → 에피소드
    robot-twin-collect-peg --repeat 20 --seed 100 -v          # 재현 가능한 20회, 진행 출력

  한 회씩 손으로 찍을 때는 트윈 REST 로:

    T=$TWIN_URL/operations
    H='Content-Type: application/json'
    curl -sX POST \$T/start_session -H "\$H" -d '{"inputs":{"task_label":"<작업 이름>"}}'
    curl -sX POST \$T/reset_scene   -H "\$H" -d '{"inputs":{"scene":"peg_layout","seed":1}}'   # 에피소드 밖 (약 10 s)
    curl -sX POST \$T/start_episode -H "\$H" -d '{"inputs":{}}'
    robot-twin-peg --no-home        # 작업 (robot-twin-client). ready 복귀는 경계 밖에서 한다
    curl -sX POST \$T/stop_episode  -H "\$H" -d '{"inputs":{"outcome":"success"}}'   # 실패도 닫는다
    curl -sX POST \$T/stop_session  -H "\$H" -d '{"inputs":{}}'

  peg 를 쥔 채 멈췄거나 떨어뜨렸으면 reset_scene 이 복구한다 (initial = 원본 배치).

  데이터:   $DATA_ROOT
  녹화:     $RECORDINGS_DIR
  설정:     $DATASET_YAML
  끝낼 때:  $([[ -n "$SHUTDOWN" ]] \
        && echo "세션이 닫히면 자동 종료 (--shutdown $SHUTDOWN). Ctrl-C 도 된다" \
        || echo '이 터미널에서 Ctrl-C (rosbag 을 안전하게 닫는다)')

EOF

if [[ -z "$SHUTDOWN" ]]; then
    wait "$ROSBAG_PID"
    exit 0
fi

# ── 자동 종료 ────────────────────────────────────────────────────────────────
#
# **세션이 열렸다가 `IDLE` 로 돌아오면** 끝난 것으로 본다 — 바로 `IDLE` 을 기다리면 수집
# 계층이 막 떴을 때의 `IDLE` 에서 즉시 끝난다. 상태는 트윈 변수로 읽는다(`/session` 은
# TRANSIENT_LOCAL 이라 CLI 로 읽으려면 QoS 를 맞춰야 한다).
session_state() {
    curl -s --max-time 5 "$TWIN_URL/variables/session_state" 2>/dev/null \
        | sed -n 's/.*"state"[[:space:]]*:[[:space:]]*"\([A-Z_]*\)".*/\1/p'
}

echo "[collect] 자동 종료 대기 — 세션이 열렸다 닫히면 정리한다"
opened=0
while :; do
    if ! kill -0 "$ROSBAG_PID" 2>/dev/null; then
        echo "[collect] rosbag 이 멈췄다 — 정리한다"
        break
    fi
    state="$(session_state)"
    if [[ "$opened" == "0" ]]; then
        if [[ "$state" == "IN_SESSION" || "$state" == "IN_EPISODE" ]]; then
            opened=1
            echo "[collect] 세션 열림 — 닫히면 종료한다"
        fi
    elif [[ "$state" == "IDLE" ]]; then
        echo "[collect] 세션 닫힘 — 자동 종료"
        break
    fi
    sleep 2
done

# `cleanup` 이 rosbag·수집 계층을 정리한다 (EXIT trap). 로봇 스택은 그 뒤에 내린다.
SHUTDOWN_ARMED=1
exit 0
