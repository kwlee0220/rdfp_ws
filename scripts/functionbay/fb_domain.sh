# shellcheck shell=bash
# 펑션베이 전용 ROS 도메인을 확인한다 — 펑션베이 진입 스크립트가 source 해서 `fb_require_domain` 을 부른다.
#
# **왜 따로 떼는가 (2026-12-17).** 도메인은 이 PC 안이 아니라 **LAN 전체**에서 공유된다 — WSL 이
# mirrored 네트워크라 같은 서브넷의 다른 PC 와 ID 가 같으면 토픽 · 서비스 · 액션이 섞인다. 그날
# 펑션베이 스택(31)이 다른 PC 의 Isaac 수집(31)에 붙어, 펑션베이 `/clock` 이 그쪽 `use_sim_time`
# 노드들의 시계를 되감고 `/session_control/*` · `/move_group` 서버가 둘이 되어 양쪽 데이터가 오염됐다.
# 오류는 하나도 나지 않았다 — 그래서 시작 전에 막는다.
#
# 값 41 의 정본은 `~/development/ros/.ros2rc` 의 `ROS2_DOMAIN_PROFILE=functionbay` 다. 바꾸면 이 파일과
# `src/robot_twin/config/twins/rdfp01.yaml` 의 `ros.domain_id` 도 바꾼다.
#
# 켜는 법:  ROS2_DOMAIN_PROFILE=functionbay rdfp_env      (rdfpctl 은 백엔드로 스스로 켠다)
# 끄는 법:  FB_DOMAIN_CHECK=0 — 일부러 다른 도메인에서 돌릴 때만

FB_ROS_DOMAIN_ID=41

# 이 셸과 ros_tcp_endpoint 가 펑션베이 도메인인지 본다. 아니면 이유를 출력하고 1 을 돌려준다.
fb_require_domain() {
    [[ "${FB_DOMAIN_CHECK:-1}" == 0 ]] && return 0
    local tag="${1:-fb}"
    if [[ "${ROS_DOMAIN_ID:-0}" != "$FB_ROS_DOMAIN_ID" ]]; then
        echo "[$tag] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} — 펑션베이는 전용 도메인 $FB_ROS_DOMAIN_ID 에서 돌린다." >&2
        echo "[$tag]   셸: ROS2_DOMAIN_PROFILE=functionbay rdfp_env   (또는 rdfpctl <명령> panda_functionbay)" >&2
        echo "[$tag]   같은 LAN 의 다른 PC 가 31 을 쓰면 토픽 · /clock · 서비스가 섞인다 (2026-12-17)" >&2
        return 1
    fi
    # endpoint 는 사용자가 따로 띄운다 — 그 프로세스의 환경에서 도메인을 읽는다.
    local pid env_domain bad=0
    # 패턴을 python 실행으로 좁힌다 — 이 문자열을 명령줄에 담은 셸(bash -c …)까지 잡으면 그 셸의 도메인으로 오판한다.
    for pid in $(pgrep -f '^[^ ]*python[0-9.]* [^ ]*lib/ros_tcp_endpoint/default_server_endpoint' 2>/dev/null); do
        [[ -r "/proc/$pid/environ" ]] || continue
        env_domain="$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p')"
        if [[ "${env_domain:-0}" != "$FB_ROS_DOMAIN_ID" ]]; then
            echo "[$tag] ros_tcp_endpoint (pid $pid) 가 도메인 ${env_domain:-0(unset)} 에서 돈다 — $FB_ROS_DOMAIN_ID 로 다시 띄운다:" >&2
            echo "[$tag]   ROS2_DOMAIN_PROFILE=functionbay rdfp_env; ros2 run ros_tcp_endpoint default_server_endpoint" >&2
            bad=1
        fi
    done
    return "$bad"
}
