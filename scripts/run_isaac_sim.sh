#!/usr/bin/env bash
# Isaac Sim 을 **ROS 브리지가 살아 있는 환경**으로 띄운다.
#
# 이 스크립트의 존재 이유는 환경 변수 세 줄이다. 그냥 `isaac-sim.sh` 를 실행하거나
# `~/isaac_ros2_env.sh` 를 소싱하면 **ROS 확장이 조용히 죽는다** (아래 §2).
#
#   ./scripts/run_isaac_sim.sh --gui           **창 + 전 과정 자동** ← 평소 이것
#   ./scripts/run_isaac_sim.sh --headless      창 없이 전 과정 자동 (검사·CI 용)
#   ./scripts/run_isaac_sim.sh                 전체 편집기. 스테이지는 Script Editor 로
#   ./scripts/run_isaac_sim.sh --gui --phase 3         카메라 없이 (조작 계열만)
# **`--gui` 면 Script Editor 를 쓸 일이 없다.** 로봇 적재부터 Play 까지 스크립트가
# 다 한다. 인자 없는 형태는 Isaac 의 **전체 편집기**가 필요할 때(자산 브라우저,
# 프로퍼티 편집 등)만 쓴다 — 그때만 목록을 손으로 돌린다.
#
# 뜨고 나면 ROS 쪽 스택을 따로 올린다:
#
#   ros2 launch robot_control panda_isaac.launch.py
#
# Isaac 은 관절 상태를 **`/isaac_joint_states`** 로 낸다 — `/joint_states` 는
# `joint_state_broadcaster` 가 가져가기 때문이다.
#
#
# ── 1. 왜 스크립트가 필요한가 ────────────────────────────────────────────────
#
# **시스템 ROS 를 소싱하면 안 된다.** Isaac 6.0 내장 파이썬은 3.12 이고 Humble 은
# 3.10 이다. `/opt/ros/humble/setup.bash` 를 소싱하면 3.10 `site-packages` 가
# PYTHONPATH 에 올라 Isaac 의 번들 3.12 ROS 를 **가린다.**
#
#   [Error] Failed to import ROS2 Python libraries: No module named 'rclpy._rclpy_pybind11'
#   [Error] Failed to initialize ROS2 service manager
#
# 확장은 "startup" 까지 찍고 죽으므로 **로그를 보지 않으면 성공한 것처럼 보인다.**
# 증상은 `/isaac_sim_control` 노드가 없는 것뿐이다.
#
# ⚠️ `~/isaac_ros2_env.sh` 가 정확히 이 문제를 만든다 — Windows + WSL2 구성에서
#    쓰던 방식이라 Ubuntu 에서는 반대로 작동한다. **쓰지 않는다.**
#
# `sim_control` 확장도 기본 비활성이라 `--enable` 로 켠다. 그것이 `/scene/reset` 이
# 쓰는 `simulation_interfaces` 서비스를 연다
# (docs/backends/isaac/isaac_scene_reset.md).
#
#
# ── 2. 도메인 ────────────────────────────────────────────────────────────────
#
# 그래프의 ROS2Context 가 `setup_graph.py` 의 상수(31)를 쓴다. 여기 값과 어긋나면
# 브리지 토픽만 다른 도메인으로 나가 **에러 없이 아무것도 안 보인다.**
#
#
# ── 3. 관련 문서 ─────────────────────────────────────────────────────────────
#
#   docs/backends/isaac/isaac_bringup_runbook.md    **기동 절차 전체** (스크립트 목록·확인·정리)
#   docs/backends/isaac/isaac_backend.md   Phase 0~10, 배포 구성, 6.0 재검증 결과
#   docs/backends/isaac/isaac_scene_reset.md             /scene/reset 경로와 선행 조건
set -euo pipefail

ISAAC_ROOT="${ISAAC_ROOT:-$HOME/isaacsim}"
ISAAC_ROS="$ISAAC_ROOT/exts/isaacsim.ros2.core/humble"
WORKSPACE="${RDFP_WORKSPACE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
DOMAIN="${ROS_DOMAIN_ID:-31}"
PHASE="${ISAAC_PHASE:-4}"
HEADLESS=0        # 1 이면 스크립트가 전 과정을 돈다 (창 유무는 WINDOW 가 정한다)
WINDOW=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --headless) HEADLESS=1; WINDOW=0; shift ;;
        --gui)      HEADLESS=1; WINDOW=1; shift ;;
        --phase)    PHASE="$2"; shift 2 ;;
        -h|--help)  sed -n '2,40p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option: $1 (try --help)" >&2; exit 2 ;;
    esac
done

[[ -d "$ISAAC_ROOT" ]] || { echo "Isaac not found at $ISAAC_ROOT (set ISAAC_ROOT)" >&2; exit 1; }
[[ -d "$ISAAC_ROS" ]]  || { echo "bundled ROS not found at $ISAAC_ROS" >&2; exit 1; }

# `env -u` 로 시스템 ROS 의 흔적을 걷어낸다. 남아 있으면 3.10 이 3.12 를 가린다.
isaac_env=(
    env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH
    ROS_DISTRO=humble
    ROS_DOMAIN_ID="$DOMAIN"
    RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    PYTHONPATH="$ISAAC_ROS/rclpy"
    LD_LIBRARY_PATH="$ISAAC_ROS/lib"
    RDFP_WORKSPACE="$WORKSPACE"
)

# **이미 떠 있으면 막는다** (2026-09-20). 둘이 뜨면 같은 도메인에서 `/clock` 과 `/tf` 를
# 각각 발행해, 먼저 뜬 쪽의 **큰 시계가 TF 버퍼를 채워** 새 쪽 데이터가
# `TF_OLD_DATA` 로 버려진다 — 갓 띄운 스택에서 씬 물체 프레임에 경고가 쏟아지는 것이
# 그 증상이다(timestamp가 십여 초로 **작다**). 실측에서 1124초 대 17초였다.
# `run_collect_isaac.sh --shutdown rdfp` 가 시뮬레이터를 **일부러 남기므로** 그 뒤에
# 습관적으로 이 스크립트를 다시 치면 바로 이 상황이 된다.
#
# argv 앞 두 원소만 본다 — 명령줄에 경로를 '언급만' 하는 프로세스를 잡지 않으려는 것이다.
_running_isaac() {
    local pid a i
    for pid in /proc/[0-9]*; do
        pid="${pid#/proc/}"
        [[ "$pid" == "$$" ]] && continue
        i=0
        while IFS= read -r -d '' a; do
            [[ "$a" == *"/sim_side/headless_bringup.py" || "$a" == *"/isaac-sim.sh" ]] \
                && { echo "$pid"; break; }
            i=$((i + 1)); [[ "$i" -ge 3 ]] && break
        done < "/proc/$pid/cmdline" 2>/dev/null
    done
}

existing="$(_running_isaac || true)"
if [[ -n "$existing" ]]; then
    echo "[isaac] 이미 떠 있다: $(echo "$existing" | tr '\n' ' ')" >&2
    echo "[isaac] 둘이 뜨면 /clock·/tf 를 각각 발행해 TF_OLD_DATA 가 쏟아진다." >&2
    echo "[isaac] 정리하고 다시 띄운다:  ./scripts/kill_stack.sh" >&2
    echo "[isaac] 일부러 두 개를 띄우려면 ROS_DOMAIN_ID 를 다르게 준다." >&2
    exit 1
fi

echo "[isaac] root=$ISAAC_ROOT  domain=$DOMAIN  workspace=$WORKSPACE"
echo "[isaac] 관절상태=/isaac_joint_states  짝=panda_isaac.launch.py"

if [[ "$HEADLESS" == "1" ]]; then
    echo "[isaac] 전 과정 자동 기동 (PHASE=$PHASE, 창=$([ "$WINDOW" = 1 ] && echo 켬 || echo 끔))"
    echo "[isaac] 로봇 적재부터 Play 까지 — Script Editor 를 쓸 필요가 없다"
    exec "${isaac_env[@]}" ISAAC_PHASE="$PHASE" ISAAC_HEADLESS="$([ "$WINDOW" = 1 ] && echo 0 || echo 1)" \
        "$ISAAC_ROOT/python.sh" "$WORKSPACE/scripts/isaac/sim_side/headless_bringup.py"
fi

cat <<EOF
[isaac] GUI 로 띄운다. 뜬 뒤 Script Editor 에서 아래를 순서대로 실행한다.

    path = "$WORKSPACE"
    for _s in ("load_robot", "setup_scene", "setup_graph", "place_robot",
               "set_home_pose", "tune_drive", "tune_grasp"):
        exec(open(path + "/scripts/isaac/sim_side/%s.py" % _s, encoding="utf-8").read())

  그다음 **Stop → Play**. 로그는 /tmp/isaac_*.log 에 남는다.

  화면에 로봇이 안 보이면 load_robot 이 먼저 돌았는지 본다 — 없으면 setup_graph 가
  'no articulation root' 로 멈춘다. 원격 자산이라 **첫 실행은 내려받느라 몇 초 걸린다.**
  이 목록은 --headless 가 도는 것과 같다.
EOF

exec "${isaac_env[@]}" "$ISAAC_ROOT/isaac-sim.sh" --enable isaacsim.ros2.sim_control
