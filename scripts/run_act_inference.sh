#!/usr/bin/env bash
#
# ACT 추론 노드(P1)를 띄운다 — 학습 venv(rdfp-train)의 torch · lerobot 을 ROS 노드에서 쓴다.
#
#   ./scripts/run_act_inference.sh --checkpoint ~/development/rdfp/rdfp-train/outputs/act/final
#   ./scripts/run_act_inference.sh --checkpoint <dir> --backend panda_isaac --mode chunk
#   ./scripts/run_act_inference.sh --checkpoint <dir> -- -p horizon_steps:=15   # `--` 뒤는 노드 파라미터
#   (`frame_grid` 는 기본 auto — 백엔드가 벽시계(펑션베이)면 격자 밖 프레임을 보간한다. 강제: `-- -p frame_grid:=strict`)
#
# 켜기 · 끄기 (출력은 비공개 토픽이라 팔은 움직이지 않는다 — 어댑터 P2 가 JTC 로 넘긴다):
#   ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_isaac   # P2
#   ros2 service call /act_inference/enable std_srvs/srv/SetBool "{data: true}"
#   ros2 topic echo /act_inference/arm_targets
#
# `.rdfprc` 를 소싱한 셸에서 부른다(rdfpctl 이 아니면). 학습 venv 의 파이썬은 `.rdfprc` 의
# `RDFP_LEROBOT_PYTHON` 이다. 그 site-packages 를 **PYTHONPATH 끝에** 붙인다 — 앞에 두면 ROS
# 패키지를 가리고, venv 를 activate 해도 `ros2 run` 은 시스템 파이썬으로 돈다
# (docs/python_env_guide.md).
#
# ⚠️ 그 venv 에 numpy 2 호환 **scipy** 가 있어야 한다. 없으면 lerobot 이 시스템 dist-packages 의
# apt scipy(numpy 1.x 빌드)를 불러 `numpy.dtype size changed` 로 죽는다. 설치는 rdfp-train
# `pyproject.toml` 의 `inference` 그룹 주석을 본다.
#
# 설계: docs/learning/추론기_배치_스택_구성.md
set -euo pipefail

die() {
    echo "run_act_inference: $*" >&2
    exit 2
}

checkpoint=""
backend="panda_isaac"
mode="ensemble"
ros_args=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --checkpoint) [[ $# -ge 2 ]] || die "--checkpoint needs a path"; checkpoint="$2"; shift 2 ;;
        --backend) [[ $# -ge 2 ]] || die "--backend needs a name"; backend="$2"; shift 2 ;;
        --mode) [[ $# -ge 2 ]] || die "--mode needs ensemble|chunk"; mode="$2"; shift 2 ;;
        --) shift; ros_args=("$@"); break ;;
        -h|--help) sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) die "unknown argument: $1 (node parameters go after --)" ;;
    esac
done
[[ -n "$checkpoint" ]] || die "--checkpoint <dir> is required"
checkpoint="$(readlink -f -- "$checkpoint")"
[[ -d "$checkpoint" ]] || die "checkpoint directory not found: $checkpoint"

py="${RDFP_LEROBOT_PYTHON:-}"
[[ -n "$py" && -x "$py" ]] || die "RDFP_LEROBOT_PYTHON is not set — source .rdfprc (the rdfp-train venv must exist)"
site="$("$py" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
[[ -d "$site/lerobot" ]] || die "lerobot is not installed in $site"
compgen -G "$site/scipy-*.dist-info" >/dev/null \
    || die "scipy is missing in $site — the system scipy (numpy 1.x build) would be loaded and crash; see rdfp-train pyproject.toml [dependency-groups] inference"

export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$site"

# `--backend ""` 는 프로파일을 쓰지 않는다(벽시계 · P3 의 backend 대조 생략) — 합성 입력 시험용.
# 빈 값을 `-p backend:=` 로 넘기면 rcl 이 인자 파싱에서 죽으므로 아예 넘기지 않는다.
params=(-p "checkpoint_dir:=$checkpoint" -p "mode:=$mode")
[[ -n "$backend" ]] && params+=(-p "backend:=$backend")

exec ros2 run rdfp act_inference_node --ros-args "${params[@]}" "${ros_args[@]+"${ros_args[@]}"}"
