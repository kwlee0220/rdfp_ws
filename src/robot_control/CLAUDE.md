# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Scope of this file

This is a package-level CLAUDE.md scoped to the `robot_control` ament_python package (the control layer). The workspace-root [`../../CLAUDE.md`](../../CLAUDE.md) is authoritative for build commands, the layer boundary, backend profiles, coding conventions, and the "important non-obvious behaviors" list — read that first. This file only adds what is specific to this package. Launch and helper inventory: [launch/README.md](launch/README.md); backend profiles: [config/backends/README.md](config/backends/README.md).

## rdfpctl 과 맞물리는 곳

통합 명령 `rdfpctl`(워크스페이스 패키지 `src/rdfpctl/`)은 이 패키지를 **import 하지 않는다** — 표준 라이브러리만 쓰고, 이 패키지의 파일 이름을 문자열로 가리킨 뒤 스크립트 · launch 로 `exec` 할 뿐이다. 그래서 이 패키지의 이름을 바꿀 때 깨지는 것은 import 가 아니라 **이름 대조**이고, 그것을 `rdfpctl` 시험과 `doctor` 가 잡는다. 사용법 · 설계 결정은 [docs/rdfpctl_사용자_가이드.md](../../docs/rdfpctl_사용자_가이드.md) 하나에 있다.

| `rdfpctl` 쪽 | 이 패키지에서 가리키는 것 | 깨지는 경우 |
|---|---|---|
| 백엔드 인자 `BACKENDS`(`panda_isaac` · `panda_functionbay`) | `config/backends/<이름>.yaml` | 프로파일 파일 이름을 바꾸거나 지웠다 — `test_backends_have_profiles` 가 실패한다 |
| `rdfpctl stack up <backend>` → `scripts/run_<backend>.sh` | 그 스크립트가 `ros2 launch robot_control <backend>.launch.py "$@"` 로 넘긴다 | launch 파일 이름을 바꿨다 — `rdfpctl` 시험은 스크립트만 보므로 **못 잡는다.** 스크립트를 함께 고친다 |
| `rdfpctl doctor` 의 "installed-only configs" | `install/robot_control/share/robot_control/config/backends/*.yaml` 중 소스에 없는 것 | 프로파일을 지우거나 이름을 바꾼 뒤 재빌드만 했다 — colcon 이 옛 파일을 치우지 않아 옛 이름이 별개 프로파일로 다시 읽힌다. `doctor` 가 WARN 으로 짚는다 |
| `rdfpctl doctor` 의 `RDFP_RECORDINGS_DIR` | `.rdfprc` 가 `robot_control.launch_helpers.image_pipeline` 으로 `image_pipeline.yaml` 의 레코더 출력 자리를 읽는다 | 그 함수 이름 · 반환값이 바뀌었다 — `.rdfprc` 가 변수를 못 세우고 `doctor` 가 WARN 을 낸다 |

1. **백엔드를 새로 더하면** 이 패키지에 프로파일(`config/backends/<이름>.yaml`)과 launch 를 두고, 워크스페이스에 `scripts/run_<이름>.sh` 를 만든 뒤, `src/rdfpctl/rdfpctl/commands.py` 의 `BACKENDS` 에 이름과 수집 스크립트를 더한다(가이드 10.2절). 수집에 쓰지 않는 백엔드(mock · Gazebo)는 더하지 않는다 — `rdfpctl` 의 대상이 아니다.
2. **백엔드 이름을 바꾸면**(`backend_profiles.LEGACY_BACKEND_NAMES` 를 쓰는 경우) `BACKENDS` · `scripts/run_<이름>.sh` · 사용자 문서의 **명령 표기** 표를 함께 고친다. `rdfpctl` 은 옛 이름을 받지 않는다 — 허용 목록 밖의 이름은 목록을 보여 주고 거부한다.
3. **이 패키지의 console script 는 `rdfpctl` 이 직접 넘기지 않는다** — 제어 계층 노드는 launch 가 띄우는 것이라 `rdfpctl` 의 대상이 아니다. 그래서 이름을 바꿔도 `rdfpctl` 쪽은 영향이 없고, launch 의 `executable=` 만 맞추면 된다(노드 실행 파일은 밑줄 이름 그대로다).
4. **레이어 경계는 그대로다** — `test_layer_boundary.py` 는 이 패키지가 `rdfp` 를 import 하는 것을 막는다. `rdfpctl` 도 이 패키지에서 import 하지 않는다(반대로 `rdfpctl` 이 이 패키지를 import 하는 것은 `rdfpctl` 의 표준 라이브러리 전용 시험이 막는다).
