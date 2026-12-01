# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Scope of this file

This is a package-level CLAUDE.md scoped to the `robot_twin` ament_python package (the REST gateway over the control layer). The workspace-root [`../../CLAUDE.md`](../../CLAUDE.md) is authoritative for build commands, the layer boundary, twin ids · ports · backends, coding conventions, and the "important non-obvious behaviors" list — read that first. This file only adds what is specific to this package. Package walkthrough: [README.md](README.md); design and user guide: [docs/twin/](../../docs/twin/).

## rdfpctl 과 맞물리는 곳

통합 명령 `rdfpctl`(워크스페이스 패키지 `src/rdfpctl/`)은 이 패키지를 **import 하지 않는다.** `rdfpctl twin up <id> [인자…]` 는 `scripts/run_robot_twin.sh --twin <id> [인자…]` 로 `exec` 하고, 그 스크립트가 다시 `ros2 run robot_twin robot_twin` 으로 `exec` 한다. 그래서 `rdfpctl` 쪽에 중간 프로세스가 남지 않고 종료 코드는 `ros2 run` 의 것(= 트윈 프로세스의 것)이 그대로 반환된다. 사용법 · 설계 결정은 [docs/rdfpctl_사용자_가이드.md](../../docs/rdfpctl_사용자_가이드.md) 하나에 있다.

| `rdfpctl` 쪽 | 이 패키지에서 가리키는 것 | 깨지는 경우 |
|---|---|---|
| 트윈 id 인자 `TWIN_IDS`(`panda01` · `rdfp01`) | `config/twins/<id>.yaml` | 출하 설정 파일 이름을 바꾸거나 지웠다 — `test_twin_ids_are_shipped` 가 실패한다 |
| `rdfpctl twin up <id>` → `scripts/run_robot_twin.sh --twin <id>` | `main.py` 의 `--twin` 인자 | `--twin` 의 이름이나 뜻이 바뀌었다 — `rdfpctl` 시험은 스크립트 파일만 보므로 **못 잡는다** |
| `rdfpctl doctor` 의 "installed-only configs" | `install/robot_twin/share/robot_twin/config/twins/*.yaml` 중 소스에 없는 것 | 설정 파일을 지우거나 이름을 바꾼 뒤 재빌드만 했다 — colcon 이 옛 파일을 치우지 않아 옛 id 가 `--twin` 으로 다시 열린다. `doctor` 가 WARN 으로 짚는다 |
| `rdfpctl doctor` 의 `ROS_DOMAIN_ID` | 트윈 설정의 `ros.domain_id` | 트윈과 수집 계층의 도메인이 다르다 — `doctor` 는 값을 INFO 로 보여 줄 뿐 판정하지 않는다 |

1. **트윈을 새로 출하하면** `config/twins/<id>.yaml` 을 두고 `src/rdfpctl/rdfpctl/commands.py` 의 `TWIN_IDS` 에 id 를 더한다(가이드 10.2절). 수집에 쓰지 않는 트윈은 더하지 않는다 — `rdfpctl` 은 허용 목록 밖의 id 를 목록을 보여 주고 거부한다. 그런 트윈은 `./scripts/run_robot_twin.sh --twin <id>` 로 직접 부른다(mock 트윈 `mock01` 은 2026-12-01 에 삭제했다).
2. **`rdfpctl twin up` 에 `--config` 를 주면 안 된다** — 스크립트가 이미 `--twin <id>` 를 넘기고, `main.py` 는 `--twin` 과 `--config` 를 상호 배타로 받으므로 argparse 오류로 멈춘다. 임의 설정 파일로 띄울 때는 `./scripts/run_robot_twin.sh --config <path>` 를 쓴다. `--port` · `--host` · `--log-level` 은 그대로 넘어간다.
3. **`rdfpctl` 은 id 와 백엔드의 짝을 확인하지 않는다** — `panda01` 은 `twin.backend: panda_isaac`, `rdfp01` 은 `panda_functionbay` 이고, 그 확인은 지금처럼 클라이언트(`run_collect_*.sh` · `robot-twin-*`)가 트윈 메타의 `backend` 로 한다. 두 트윈이 모두 :8801 이라 동시에 띄우지 않는다는 전제도 그대로다 — 둘째 트윈은 포트를 잡지 못해 ROS 초기화 전에 멈춘다.
4. **`rdfpctl collect start <backend> --with-stack` 도 이 트윈을 띄운다** — 수집 스크립트가 백엔드에 맞는 id(기본 `panda01` · `rdfp01`, `RDFP_TWIN_ID` 로 바꾼다)로 `run_robot_twin.sh` 를 부르고, 떠 있는 트윈의 `backend` 가 그 환경의 것인지 확인한다. 이 경로는 `TWIN_IDS` 를 거치지 않으므로, 트윈 id 의 기본값을 바꿀 때는 두 수집 스크립트와 `TWIN_IDS` 를 함께 고친다.
5. **레이어 경계는 그대로다** — `test_layer_boundary.py` 는 이 패키지가 `rdfp` 를 import 하는 것을 막고, 세션 연산은 `robot_twin.backends` entry point 로만 붙는다. `rdfpctl` 도 이 패키지에서 import 하지 않는다.
