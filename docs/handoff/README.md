# 펑션베이 기계로의 작업 인계 (2026-12-12)

teleop 레이블 통일 작업을 펑션베이 시뮬레이터가 도는 기계로 옮겨 이어 간 기록이다. 인계는 끝났고(코드 · 문서는 작업 공간에 그대로 있고, 작업 공간 밖의 준비는 아래 2장), 이제 이 문서는 **남은 일과 그 읽을 곳**을 모아 둔다. 남은 일의 정본은 [teleop_레이블_통일_검토_초안.md](../learning/teleop_레이블_통일_검토_초안.md) §4 표다 — 어긋나면 그쪽이 맞다.

## 1. 진행 상황과 남은 일

### 1.1 끝난 것 (2026-12-12, 펑션베이 `MMR-Build_261209` · 씬 `t1` · 배포 폴더 `C:\MMR-Build`)

| 일 | 결과 | 읽을 곳 |
|---|---|---|
| 새 빌드 인수 | 수집 가능, A-17 정지 0회. 프로파일 `simulator.database_dir` 을 이 배포 폴더로 고쳤다. 결과 문서는 쓰지 않았다(요청대로) | — |
| P1a · P1b · P5 · P6 | 모두 통과 · 구현 완료. 시험 데이터 · 에피소드는 확인 뒤 삭제했다 | 초안 §4 표 · §4.1 · §4.6 · §4.7 |
| 재생 시작 자세 이동의 `get_parameters` 시간 초과 | 고쳤다 — 조회는 응답이 없으면 다시 보내고, 조회 클라이언트는 생성자에서 한 번 만든다 | 루트 `CLAUDE.md` 함정 항목, 초안 §4.7 결과 8 |

### 1.2 남은 일

**모두 나중으로 미뤘다(2026-12-12)** — P2 는 벤더 요청 A-1 을 아직 보내지 않았고(요청 목록에서 '발송 예정'), P4 는 leader 장치(OMY-L100)가 지금 없다. `r2` 씬은 따로 요청이 없으면 고려하지 않는다.

| 남은 일 | 할 일 | 읽을 문서 |
|---|---|---|
| **P2 `t1` 중력 보상** | 벤더에 요청 A-1(`t1` 잔여)을 보낸다. 반영되면 프로파일 `sim_scenes.t1` 의 보상 블록을 `null` 로 바꾸고 `fb_gains.py` 로 대조한다 | 초안 §4.3, [펑션베이_요청_목록.md](../backends/functionbay/펑션베이_요청_목록.md) A-1, [열린_결정.md](../learning/열린_결정.md) R8.9 |
| **P2 반영 뒤 `t1` 재확인** | P1a 검증 절차를 다시 돌린다. **P2 전에 모은 `t1` servo 에피소드는 P2 뒤 솔버에서 `plan-exec` 로 재생하면 수집 때와 다른 자리에 선다** — 설정값에 처짐 되읽기가 들어 있다(초안 §4.7 설계 4). 2026-12-12 시험분은 삭제해 지금 DB 에는 그런 에피소드가 없다 | [teleop_P1a_검증_절차.md](../learning/teleop_P1a_검증_절차.md) (§6.2 가 비교 기준), 초안 §4.1 · §4.7 |
| **실제 WSL 정지에서의 `plan-exec`** | 밀린 설정값 건너뛰기는 재생 프로세스를 멈춰 흉내 낸 시험(1회)만 했다. 2026-12-12 저녁 66 s 연속 teleop 에피소드로 다시 보려 했으나 **지금 이 기계에는 주기적 정지가 없어**(수집 · 재생 세 번 · 3 분 감시 모두 0 회) 볼 수 없었다. 시험 에피소드는 삭제했다 — 정지가 다시 나타나면 1 분 넘는 연속 teleop 에피소드를 새로 모아 `plan-exec` 로 재생해 로그의 `skipped N/M setpoint(s)` 와 정지 뒤 첫 전송을 본다 | 초안 §4.7 결과 5 |
| **P4 leader-follower 그리퍼** | 안 A(별도 입력 장치)를 권했다 — 안 B 도 export · `rdfp-train` 에 그리퍼 loss 마스킹이 없어 새로 만들어야 하고, 지금 모으는 peg-in-hole 은 파지가 들어가 B 로 모은 데이터를 쓸 수 없다. A 는 `clutch_pedal`(evdev) 방식으로 키 하나를 `/gripper_cmds` 심볼에 매핑한다. leader 장치(OMY-L100)가 오면 입력 장치와 매핑을 정한다 — 펑션베이와 무관하다 | 초안 §4.5 |

**측정 전에 확인할 것** — 같은 PC 에서 동영상 재생 같은 다른 부하가 돌면 시뮬레이터가 실시간의 0.35 배로 느려져(관절 보고 50 → 17 Hz) 녹화 대조가 오류 없이 무효가 된다. 대조 전에 `/output/panda_joint` 주기와 raw stamp 진행 비율(≈ 1.0)을 본다(초안 §4.7 결과 7).

펑션베이를 띄우는 순서와 함정은 [펑션베이_시뮬레이터_사용법.md](../backends/functionbay/펑션베이_시뮬레이터_사용법.md) §2, 새 빌드를 받았다면 프로젝트 스킬 `functionbay-acceptance`(인수 체크리스트)부터 돌린다.

## 2. 작업 공간 밖이라 따로 준비할 것

펑션베이 기계에서는 끝났다(2026-12-12). 아래 표는 또 다른 기계로 옮길 때 쓴다 — 경로는 Isaac 기계 · 펑션베이 기계 모두 같다.

| 무엇 | 이 기계의 자리 | 필요한 때 | 없으면 |
|---|---|---|---|
| `robot-twin-client` (git 저장소가 아니다) | `~/development/mdtpy/robot-twin-client` (+ 그 `.venv`) | 펑션베이 트윈 수집 · peg-in-hole(`robot-twin-peg` · `robot-twin-collect-peg`), MCP 서버(`.mcp_functionbay.json`) | 트윈 에피소드를 새로 못 모은다. teleop 검증 · 재생 대조는 없어도 된다(P6 트윈 회귀는 DB 에 이미 있는 에피소드로 봤다) |
| `.rdfprc` 의 값 | 작업 공간 안(`.gitignore` 대상) | 모든 `rdfpctl` 명령 | — |
| 데이터 루트 · DB | `/data/rdfp`, `RDFP_DB_DSN` 이 가리키는 PostgreSQL | 수집 · 적재 · export | 그 기계의 값으로 `.rdfprc` 를 고친다 |
| 적재 설정 | `$RDFP_DATA_ROOT/dataset.yaml` (작업 공간 밖) | `rdfpctl import` · `export` 기본 설정 | 검증 절차는 데이터 루트를 따로 두고 수집 스크립트가 그 안에 `dataset.yaml` 을 만든다 — 기본 설정은 없어도 된다 |
| `rdfp-train` venv | `~/development/rdfp/rdfp-train/.venv` (`RDFP_LEROBOT_PYTHON`) | `export --format lerobot_v3` (P1a 2-2 의 LeRobot 대조) | NPZ 대조만 된다 |
| `ETRI-Sim2Real_transfer` | `RDFP_SIM2REAL_TRANSFER` | `export --floor-ref` 만 | 남은 일과 무관하다 |

`.rdfprc` 는 `RDFP_HOME`(`$HOME/development/ros/rdfp_ws`) · `RDFP_DATA_ROOT`(`/data/rdfp`) · `RDFP_DB_DSN` · `RDFP_LEROBOT_PYTHON` · `RDFP_SIM2REAL_TRANSFER` 를 원래 기계 경로로 적어 두었다. 그 기계에서 `rdfpctl doctor --db` 로 경로 · DB 접속을 먼저 점검한다(DSN 값은 출력하지 않는다).

빌드 산출물(`build/` · `install/` · `log/`)은 그 기계에서 다시 만든다 — `colcon build --packages-select rdfp_msgs robot_control robot_twin rdfp rdfp_gui rdfpctl`.

Claude 메모리(`~/.claude/projects/<작업 공간 경로>/memory/`)는 작업 공간을 따라가지 않는다 — 옮길 기계에서 필요하면 원래 기계의 그 디렉터리를 복사한다(펑션베이 기계에는 2026-12-12 에 되살렸다).
