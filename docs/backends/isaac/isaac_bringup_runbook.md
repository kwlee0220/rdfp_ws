# Isaac Sim + 로봇 스택 기동 절차

시뮬레이터를 띄우고 ROS 스택을 붙여 **조작·수집이 가능한 상태**까지 가는 순서. 그 뒤 적재 · 학습 · 추론 · 평가까지의 명령 순서는 §2 「전 과정 한눈에」에 이어 둔다.

설계 배경은 [isaac_backend.md](isaac_backend.md) 에 있다 — 여기는 **무엇을 어떤 순서로 실행하는가**만 다룬다.

---

> **명령 표기** — 이 문서의 명령은 통합 명령 `rdfpctl`([가이드](../../rdfpctl_사용자_가이드.md))로 적는다. `rdfp_env`(또는 `source .rdfprc`)를 켠 셸에서는 이름만으로, 켜기 전에는 `~/development/ros/rdfp_ws/scripts/rdfpctl` 로 부른다. 하위 명령의 환경(`.rdfprc`)은 `rdfpctl` 이 켜고, 실제로 무엇을 실행하는지는 `rdfpctl --dry-run <명령>` 이 보여 준다. `$RDFP_DATA_ROOT` 같은 인자 속 변수는 부르는 셸이 펼치므로 그 셸에도 `.rdfprc` 가 켜져 있어야 한다. 이 문서의 명령이 넘기는 하위 명령은 다음과 같다.
>
> | 이 문서의 명령 | 하위 명령 |
> |---|---|
> | `rdfpctl sim isaac` | `scripts/run_isaac_sim.sh` |
> | `rdfpctl stack up panda_isaac` | `scripts/run_panda_isaac.sh` |
> | `rdfpctl twin up <id>` | `scripts/run_robot_twin.sh --twin <id>` |
> | `rdfpctl collect start panda_isaac` | `scripts/run_collect_isaac.sh` |
> | `rdfpctl import` | `scripts/rosbag.sh import` → `ros2 run rdfp import` |
> | `rdfpctl export` | `ros2 run rdfp export` |
> | `rdfpctl stack down` | `scripts/kill_stack.sh` |

## 1. 어떻게 띄울까

시뮬레이터는 `run_isaac_sim.sh` 하나로 띄운다. **연동 방식은 하나뿐이며**(ros2_control, `topic_based_ros2_control`), 짝이 되는 스택은 `panda_isaac.launch.py` 다.

Isaac 은 관절 상태를 **`/isaac_joint_states`** 로 내고 `/joint_states` 는 `joint_state_broadcaster` 가 갖는다 — 안 비키면 `TopicBasedSystem` 이 자기 출력을
되읽는 고리가 생긴다.

> ros2_control 없이 토픽만으로 잇던 옛 경로(`bridge`)는 2026-09-05 에 삭제했다. 경위는 [isaac_backend.md](isaac_backend.md) §0 D1″.


### 창 / 자동화

```bash
rdfpctl sim isaac --gui                 # 창 + 전 과정 자동  ← 평소 이것
rdfpctl sim isaac --headless            # 창 없이 전 과정 자동 (검사·CI)
rdfpctl sim isaac                       # 전체 편집기 — 스테이지는 손으로 구성
```

| 모드 | 창 | Script Editor | 쓸 때 |
|---|:-:|:-:|---|
| `--gui` | ✅ | **불필요** | 로봇이 움직이는 것을 보면서 작업 |
| `--headless` | ❌ | 불필요 | 수용 기준 검사, 데이터 수집, CI |
| (인자 없음) | ✅ | **필요** | 자산 브라우저·프로퍼티 편집 등 **편집기가 필요할 때만** |

**세 모드가 같은 스크립트 목록을 돈다.** 차이는 누가 실행하느냐뿐이다.

`--phase 3` 을 붙이면 카메라를 빼고 조작 계열만 만든다. `ISAAC_RUN_SECONDS=<초>` 를 주면 그 시간 뒤 스스로 종료한다 — CI 나 회귀 실행에 쓴다.

> **`~/isaac_ros2_env.sh` 를 소싱하지 않는다.** `/opt/ros/humble` 이 Isaac 의 내장 ROS(파이썬 3.12)를 가려 **ROS 확장이 조용히 죽는다.** 증상은 `/isaac_sim_control` 노드가 없는 것뿐이다. `run_isaac_sim.sh` 가 환경을 대신 맞춘다.

---

### 선행 조건

전부 이 문서의 다른 자리에서 한 번씩 언급되지만, 새 머신에서는 **각각 다른 증상으로** 막히므로 한자리에 모은다.

| 조건 | 없으면 |
|---|---|
| Isaac Sim 6.0 이 `$ISAAC_ROOT` (기본 `~/isaacsim`) | `run_isaac_sim.sh` 가 `Isaac not found` 로 즉시 종료 — 유일하게 친절한 실패다 |
| `ros-humble-topic-based-ros2-control` | `ros2_control_node` 가 하드웨어 플러그인을 못 찾아 **컨트롤러 사슬이 서지 않는다** |
| `ros-humble-simulation-interfaces` | `/scene/reset` 이 열리지 않는다 (아래 터미널 2 상자) |
| `colcon build` 한 워크스페이스 | `isaac_scene_state_node` 가 `install/share` 의 `isaac_scene.json` 을 읽는다 — `src` 만 고치면 **Isaac 과 ROS 가 다른 물체 목록을 본다** |
| 워크스페이스 루트의 **`.rdfprc`** | 아래 터미널마다 쓰는 `source ./.rdfprc` 가 실패한다. 이 한 줄이 **ROS 배포판 환경 + `install/` 오버레이 + `ROS_DOMAIN_ID` + `RDFP_DATA_ROOT`·`RDFP_DB_DSN`** 을 한꺼번에 세운다. **git 에 없다** — 평문 DSN 을 담아 `.gitignore` 로 제외되어 있으므로 새 머신에서는 손으로 만든다 ([python_env_guide.md](../../python_env_guide.md)) |
| `robot-twin-client` 체크아웃 + `uv sync` (트윈을 클라이언트로 조작할 때) | `robot-twin-pick` · `robot-twin-stack` · `robot-twin-collect` 가 없다 |

**위 표를 한 번에 확인하는 스크립트가 있다** — 아무것도 띄우지 않고 고치지도 않으며, 실패마다 고치는 명령을 적는다.

```bash
./scripts/isaac/is_check_prereq.sh     # 실패가 없으면 종료 코드 0
```

표에 없는 것도 함께 본다: 도메인 · RMW 가 트윈 설정 · Isaac 쪽 기본값과 같은지, `install/` 이 **`src` 와 파일 단위로 같은지**(빌드하지 않고 고친 코드가 있으면 옛 코드가 돈다), `src` 에서 지운 파일이 설치본에 남았는지(재빌드로는 안 치워진다), 그리고 Isaac 이 이미 떠 있는지.

## 2. 절차

### 터미널 1 — 시뮬레이터

```bash
cd ~/development/ros/rdfp_ws
rdfpctl sim isaac --gui
```

`[bringup] PLAY` 가 찍히면 준비된 것이다. 기동 로그에 `[isaac] 관절상태=/isaac_joint_states  짝=panda_isaac.launch.py` 가 찍히므로 터미널 2 와 짝이 맞는지 눈으로 확인할 수 있다.

> **첫 실행은 로봇이 몇 초 늦게 나타난다.** 자산이 원격(S3)이라 내려받는 동안 뷰포트가 비어 있는데, 실패처럼 보인다.

> ⚠️ **`[bringup] PLAY` 만 보고 터미널 2 로 넘어가면 안 된다 — `/clock` 이 도는지 본다**.
> RTX 렌더러가 `[Fatal] [omni.rtx] Out of resource descriptors!` 로 렌더 틱을 멈춘 적이 있는데, 그때도 **`PLAY` 는 정상으로 찍혔고** `/isaac_joint_states` 는 **토픽 목록에 있고 발행자 수도 1** 이었다. 메시지만 안 나온다. 그 상태로 터미널 2 를 띄우면 `readiness_gate` 가 60초를 기다리다 죽고, 증상은 "스택이 안 뜬다"로만 보인다. 시뮬레이터를 다시 띄우면 풀린다.
>
> ```bash
> ros2 topic echo /clock --once   # 두 번 찍어 sec 이 늘어나는지 본다
> ```

### 터미널 2 — ROS 스택

```bash
cd ~/development/ros/rdfp_ws
source ./.rdfprc                 # install 오버레이 + ROS_DOMAIN_ID=31 + RDFP_* 를 한 줄로
rdfpctl stack up panda_isaac     # = ros2 launch robot_control panda_isaac.launch.py "$@"
```

**기본값이 조작 작업에 맞춰져 있어 인자를 붙일 일이 드물다.**

| 인자 | 기본 | |
|---|:-:|---|
| `enable_gripper` | **`true`** | `gripper_action_node` (액션 서버는 `panda_hand_controller`) |
| `enable_scene` | **`true`** | `isaac_scene_state_node` → `/scene/objects` · `/scene/reset` |
| `enable_servo` | **`true`** | `servo_node` + auto_start — teleop 두 경로가 여기로 수렴한다 |
| `enable_image_viewer` | **`false`** | 카메라 이미지 창 (`image_viewer_node`). 아래 참조 |
| `enable_rviz` | **`false`** | Isaac 이 이미 뷰포트를 그린다. 계획 결과를 보려면 켠다 |

기동은 `readiness_gate` → `ros2_control_node` → `joint_state_broadcaster` → `panda_arm_controller` → `panda_hand_controller` → 나머지 순이다. 게이트가 CM 앞에 있는 이유는 `/clock` 없이 CM 을 띄우면 update 루프가 시간 0 에 멈춘 채 **컨트롤러는 active 인데 아무것도 안 움직이는** 상태가 되기 때문이다.

**`enable_image_viewer` 는 2026-09-20 에 기본 off 로 뒤집혔다.** 이유는 `enable_rviz`와 같다 — Isaac 이 이미 뷰포트를 그리고, 화면 없는 곳에서는 켜 봐야 죽는다. 그리고 **수집 계층이 같은 이름의 인자로 자기 뷰어를 띄우므로**, 둘을 얹으면 **창이 두 개**가 된다. 묶음 launch(`rdfp_panda_isaac`)는 백엔드에 `false` 를 넘겨 이것을 피하는데, 쪼개서 띄우면 그 조정자가 없다.

카메라를 볼 일이 있으면 그때만 켠다.

```bash
rdfpctl stack up panda_isaac enable_image_viewer:=true
```

⚠️ **원격 셸에서 켜면** `image_viewer_node` 가 `exit code -6` 으로 죽는다. 다만 **나머지 스택은 그대로 산다** — launch 가 함께 내려가지는 않으므로 로그의 그 한 줄만 무시하면 계속 쓸 수 있다. RViz 의 Image 디스플레이나 `ros2 run rqt_image_view rqt_image_view` 를 대신 쓸 수도 있다.

> **수집할 때는 이쪽을 켜지 않는다.**
> `rdfp_collect` 의 뷰어 (`rdfp_image_viewer_node`)가 프레임에 **`/session` 상태를 겹쳐 그려** 에피소드 경계가 눈에 보인다. 제어 계열의 것은 그냥 영상이다. 터미널 4 의 `run_collect_isaac.sh --viewer` 가 그쪽을 켜며, **제어 계열 뷰어가 떠 있으면 내린다** — 기본이 off 로 바뀌었으니 보통은 할 일이 없다.

**도메인은 31 이다 — `.rdfprc` 가 맞춰 준다** (배포판별로 갈린다: humble 31 / jazzy 32).
`setup_graph.py` 가 그 값을 그래프에 박으므로, 다르면 브리지 토픽이 다른 도메인으로 나가 **에러 없이 아무것도 안 보인다.** `.rdfprc` 를 안 쓰는 셸에서는 손으로 맞춘다 (`source install/setup.bash && export ROS_DOMAIN_ID=31`).

> ⚠️ **`ros-humble-simulation-interfaces` 가 없으면 `/scene/reset` 이 열리지 않는다.**
> `isaac_scene_state_node` 가 기동 때 ERROR 한 줄을 남기고 서비스를 닫는데, 스택은 정상 기동하므로 **에피소드를 시작하고 나서야** 물체를 다시 놓을 수 없다는 것을 알게 된다. 트윈의 `reset_scene` 도 같이 막힌다.
>
>     sudo apt install ros-humble-simulation-interfaces
>
> 기동 로그에서 확인: `grep simulation_interfaces` 에 걸리는 줄이 있으면 없는 것이다.

### 터미널 3 (선택) — 로봇 트윈

```bash
cd ~/development/ros/rdfp_ws
source ./.rdfprc
rdfpctl twin up panda01                      # = ros2 run robot_twin robot_twin --config <isaac yaml>
```

`http://localhost:8801/api/v1/robot_twins/panda01` 로 REST 조작이 열린다.

백엔드는 `twin.backend: panda_isaac` 한 줄이 정하고 `moveit` 블록에는 `planning_group` 만 남는다 — 팔이 JTC 라 MoveGroup 액션으로 실행되므로 명령 채널을 따로 지정할 필요가 없다. **`arm_command_*` 가 보이면 옛 bridge 설정을 되살린 것이고, 그 조합은 설정 로드에서 `ValidationError` 로 거부되어 트윈이 아예 안 뜬다** — 조용히 어긋나지 않으므로 로그의 그 예외를 보면 된다.

> **Isaac 트윈의 id 는 `panda01` 이다** (2026-10-25, 설정 `src/robot_twin/config/twins/panda01.yaml`).
> 트윈은 환경마다 id 가 다르고(펑션베이 `rdfp01`) 포트는 둘 다 8801 이다. 그래서 **Isaac 에 붙는
> 클라이언트는 id 를 넘겨야 한다** — 틀리면 HTTP 404 다. `run_collect_isaac.sh` · `robot-twin-stack` ·
> `robot-twin-collect` · `robot-twin-pick` · `robot-twin-reset` 은 기본값이 `panda01` 이고, MCP 는
> `claude --mcp-config .mcp_isaac.json` 으로 붙는다. 어느 환경인지는 여전히 트윈 메타
> (`curl -s .../robot_twins/panda01`)의 `backend` 로 확인한다(`run_collect_isaac.sh` 가 그렇게 거른다).

### 터미널 4 — 수집 계층 + rosbag

```bash
cd ~/development/ros/rdfp_ws
source ./.rdfprc
rdfpctl collect start panda_isaac
```

`[collect] 준비됐다` 가 찍히면 담을 준비가 된 것이다. 이 스크립트가 `rdfp_collect` launch 와 rosbag 을 **순서대로** 띄우고, 끝낼 때 **rosbag 을 SIGINT 로** 닫는다.

**직접 `ros2 launch rdfp rdfp_collect.launch.py` 를 띄우지 않는 이유**는 사람이 기억해야 할 것이 네 가지이고 **네 가지 모두 틀려도 오류가 안 나기 때문**이다 — 녹화 목록에서 카메라 토픽 빼기, 레코더 출력과 `recordings_dir` 맞추기, rosbag 을 SIGINT 로 닫기, 종료 때 고아 노드 거두기. 스크립트가 그 넷을 맡고, 어긋나면 **기동을 거부한다.** `dataset.yaml` 도 여기서 생성하므로 경로를 손으로 옮겨 적을 일이 없다.

| 인자 | 뜻 |
|---|---|
| `--data-root DIR` | 기본은 `$RDFP_DATA_ROOT`. **둘 다 없으면 시작하지 않는다** |
| `--recordings-dir DIR` | 레코더 mp4 자리. 기본은 `image_pipeline.yaml` 의 `image_recorder.output_dir` — 데이터 루트를 따르지 않는다 |
| `--with-stack` | **터미널 2·3 을 대신 띄운다** — 그러면 터미널이 둘로 준다 |
| `--viewer` | 카메라 창을 띄운다. **기본은 안 띄운다** |
| `--shutdown rdfp` | 수집이 끝나면 ROS 쪽만 내린다 (시뮬레이터는 남긴다) |
| `--shutdown all` | 시뮬레이터까지 내린다 |
| `--check-only` | 선행 조건만 확인하고 끝낸다 |

`--shutdown` 은 **`/session` 이 열렸다가 `IDLE` 로 돌아오는 것**을 끝 신호로 쓴다. 이 스크립트는 에피소드를 구동하지 않으므로 스스로는 진행을 모르는데, `robot-twin-collect` 가 `stop_session` 을 `finally` 로 부르므로 **중간에 실패해도** 신호가 온다.

**`--with-stack` 은 제어 스택과 트윈을 직접 띄운다** — 위 터미널 2·3 을 생략하고
터미널 1(시뮬레이터)과 이것, 둘로 끝낼 수 있다. 이미 떠 있으면 그대로 쓴다.
**시뮬레이터는 포함하지 않는다** — 기동에 2분이 걸리고 재기동하면 sim 시계가 되감겨
에피소드 키가 겹친다. ⚠️ **띄운 것은 Ctrl-C 로 끝내도 함께 내린다** — 띄운 쪽이
거두지 않으면 고아가 되어 다음 회차에 노드가 두 벌이 된다. 스택을 남기고 싶으면
`--with-stack` 을 쓰지 말고 터미널을 나눈다.

⚠️ **`rdfp` 로 끝낸 뒤에는 시뮬레이터가 살아 있다** — 그 값의 요점이 그것이다. 이어서 더 모을 때는 **터미널 2 부터** 다시 띄운다. 습관적으로 `run_isaac_sim.sh` 를 다시 치면 **Isaac 이 둘이 되고**, 증상은 갓 띄운 스택에서 나오는 `TF_OLD_DATA` 다 (§6).

### 터미널 5 — 작업 수행

에피소드 경계를 찍는 것은 **다른 저장소**의 명령이다 (`mdtpy/robot-twin-client`).

```bash
cd ~/development/mdtpy/robot-twin-client
mkdir -p /data/rdfp/collect_summaries
.venv/bin/robot-twin-collect --repeat 20 \
    --summary-json /data/rdfp/collect_summaries/collect_$(date +%Y%m%d-%H%M%S).json
```

**`--summary-json` 은 빼지 않는다** — 회차마다 쓴 seed 가 여기 남고, 학습한 정책을 평가할 때
이 파일들로 학습 seed 를 뺀다(`robot-twin-eval --exclude-seeds /data/rdfp/collect_summaries/*.json`).
파일 이름에 timestamp 를 붙이는 것은 나눠 돌린 회차가 앞 파일을 덮어쓰지 않게 하려는 것이고, 디렉터리를
먼저 만드는 것은 수집이 **끝날 때** 파일을 쓰기 때문이다(없으면 수집은 다 하고 요약만 잃는다). 이
디렉터리는 `reset_dataset.sh` 가 지우지 않는다 — 데이터를 지우고 새로 모을 때는 옛 요약을 옮겨 둔다(남겨도
평가 seed 를 조금 더 뺄 뿐 해는 없다).

한 에피소드가 `reset_scene → return_home → start_episode → stack → verify → stop_episode` 한 바퀴다. **배치와 복귀는 경계 밖**에서 한다 — 물체 순간이동과 큰 복귀 동작이 안에 들어가면 그대로 학습 레이블이 된다.

⚠️ **`robot-twin-stack` 을 대신 쓰면 안 된다.**
그쪽은 성공률을 보려고 쌓기만 반복하고 `/session` 을 건드리지 않는다. 수집 계층을 띄워 놓아도 **에피소드가 안 잘려 학습 데이터가 한 건도 안 생기고**, 오류가 아니라 빈 결과로만 나타난다 (2026-09-20 에 9회를 그렇게 돌렸다).

### 전 과정 한눈에

```bash
# 터미널 1 — 시뮬레이터 (2분쯤 걸린다)
#   [bringup] PLAY 뒤에 /clock 이 실제로 도는지까지 확인하고 넘어간다
rdfpctl sim isaac --headless

# 터미널 2 — 로봇 스택 + 트윈 + 수집 계층 + rosbag 을 한 번에
#   (따로 띄우려면 run_panda_isaac.sh → run_robot_twin.sh --twin panda01 → 아래를 --with-stack 없이)
source ./.rdfprc && rdfpctl collect start panda_isaac --with-stack --shutdown rdfp

# 터미널 3 — 작업 수행 (끝나면 터미널 2 가 스스로 정리한다). seed 를 남긴다 — 평가가 쓴다
cd ~/development/mdtpy/robot-twin-client && mkdir -p /data/rdfp/collect_summaries
.venv/bin/robot-twin-collect --repeat 20 \
    --summary-json /data/rdfp/collect_summaries/collect_$(date +%Y%m%d-%H%M%S).json

# 적재 → 학습 샘플 (회차마다 새 이름 — export 는 내용 있는 경로를 거부한다)
cd ~/development/ros/rdfp_ws && source ./.rdfprc
rdfpctl import --config "$RDFP_DATA_ROOT/dataset.yaml"
rdfpctl export --config "$RDFP_DATA_ROOT/dataset.yaml" --out "$RDFP_DATA_ROOT/datasets/stack_v1"

# 학습 — ROS 없는 새 셸, Isaac 은 내린다(GPU 를 나눠 쓰지 않는다). 순서 · 확인: rdfp-train docs/학습_실행_절차.md
cd ~/development/rdfp/rdfp-train && mkdir -p outputs
.venv/bin/python -u -m rdfp_train.train --root /data/rdfp/datasets/stack_v1 \
    --recordings /data/rdfp/recordings --steps 40 --save-every 0 --out /tmp/smoke && rm -rf /tmp/smoke   # 배선 확인
.venv/bin/python -u -m rdfp_train.train --root /data/rdfp/datasets/stack_v1 \
    --recordings /data/rdfp/recordings --out outputs/act 2>&1 | tee outputs/run.log

# 추론 · 평가 — 시뮬레이터 · 로봇 스택 · 트윈(panda01)을 다시 띄운 뒤. teleop_keyboard 는 띄우지 않는다
cd ~/development/ros/rdfp_ws && source ./.rdfprc
./scripts/run_act_inference.sh --checkpoint ~/development/rdfp/rdfp-train/outputs/act/final         # P1
ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_isaac                 # P2
cd ~/development/mdtpy/robot-twin-client && .venv/bin/robot-twin-eval --repeat 20 --seed 900000 \
    --exclude-seeds /data/rdfp/collect_summaries/*.json --checkpoint stack_v1 --summary-json eval.json
```

**추론 · 평가 단계의 정본은 다른 문서다** — 위는 순서를 보이려는 요약이다.

| 단계 | 문서 |
|---|---|
| 학습(확인 항목 · 시간 어림 · 체크포인트 구성) | `~/development/rdfp/rdfp-train/docs/학습_실행_절차.md` |
| 추론 노드 · 어댑터(인자 · 가드 · 켜기 거부 이유) | [추론기_배치_스택_구성.md](../../learning/추론기_배치_스택_구성.md) §4.4 · §5 · §6 |
| 평가(판정 · 끝나는 이유 · 실패 롤아웃 녹화) | [추론기_배치_스택_구성.md](../../learning/추론기_배치_스택_구성.md) §8.1 — 녹화하려면 학습 데이터와 **다른 데이터 루트**로 수집 계층을 띄운다(「평가 녹화」) |

⚠️ **평가 중에는 트윈으로 팔을 움직이지 않는다** — `robot-twin-collect` · `robot-twin-stack` · MCP · `teleop_keyboard` 가 추론 어댑터와 같은 JTC 토픽에 쓴다(같은 문서 §7).

**적재한 bag 은 `rosbag_dir` 밖으로 뺀다.** 안 빼면 다음 회차와 함께 적재되어 **새
에피소드의 관절 데이터가 0 건이 된다** (아래 §6 함정). 스크립트가 기동 때 경고하지만
치우는 것은 사람 몫이다.

```bash
# **세션 단위로** 옮긴다. 날짜 디렉터리째 `mv` 하면 같은 날 두 번째부터
# "Directory not empty" 로 **조용히 실패해** bag 이 제자리에 남는다.
find "$RDFP_DATA_ROOT/rosbag" -mindepth 2 -maxdepth 2 -type d -name 'session_*' \
| while read -r d; do
    day=$(basename "$(dirname "$d")")
    mkdir -p "$RDFP_DATA_ROOT/rosbag_imported/$day"
    mv "$d" "$RDFP_DATA_ROOT/rosbag_imported/$day/"
done
find "$RDFP_DATA_ROOT/rosbag" -mindepth 1 -type d -empty -delete

# 확인 — 0 이어야 한다
find "$RDFP_DATA_ROOT/rosbag" -name '*.mcap' | wc -l
```

**모은 것을 지우고 다시 시작하려면** — 씬이나 조명을 바꿔 옛 데이터가 새 것과 섞이면
안 될 때가 그렇다 —
[데이터셋_적재_운영_가이드.md](../../collect/데이터셋_적재_운영_가이드.md) **§8.6** 의
`scripts/reset_dataset.sh --config <적재에 쓴 설정>` 이 여섯 덩어리(DB · 적재 대기 bag · 보관 bag ·
레코더 mp4 · 적재 출력 · 학습 샘플)를 한 번에 지운다. ⚠️ `scripts/clear_dataset.sh` 는 **절반만 지운다** — mp4 가 남는다.

배선의 정본은 [src/rdfp/launch/README.md](../../../src/rdfp/launch/README.md), 백엔드 중립
설명은 [docs/collect/수집_계층_얹기_절차서.md](../../collect/수집_계층_얹기_절차서.md) 다.
**여섯 단계(수집부터 학습 · 추론 배치까지)의 개요**와 단계 사이 함정은
[docs/collect/학습_데이터_파이프라인_개요.md](../../collect/학습_데이터_파이프라인_개요.md) 에 있다 —
위 「전 과정 한눈에」는 그중 **Isaac 경로의 명령 정본**이다.
`rdfp_collect` 에서 알아 둘 것 둘:

- **`enable_rviz` 기본이 `true` 로 뒤집힌다** (제어 launch 는 `false`)
- 녹화 토픽 목록은 **`config/recording_topics.list`** 다 — 모든 백엔드 공용이고(2026-10-18
  에 Isaac 판을 합쳤다) 카메라는 bag 에 담지 않는다. 영상은 레코더 mp4 가 원본이다

---

## 3. Script Editor 목록 — 인자 없이 띄웠을 때만

`--gui` / `--headless` 는 아래를 대신 돌린다. 전체 편집기로 띄웠다면 **Window ▸ Script Editor** 에서 이것을 붙여넣는다.

```python
path = "/home/kwlee/development/ros/rdfp_ws"
for _s in ("load_robot", "setup_scene", "setup_graph", "place_robot",
           "set_home_pose", "tune_drive", "tune_grasp"):
    exec(open(path + "/scripts/isaac/sim_side/%s.py" % _s, encoding="utf-8").read())
```

그다음 툴바에서 **Stop → Play**.

같은 텍스트를 `rdfpctl sim isaac` 가 터미널에도 출력하므로 외울 필요는 없다.

### 각 스크립트가 하는 일

| 순서 | 스크립트 | 하는 일 | **빠뜨리면** |
|:-:|---|---|---|
| 1 | `load_robot` | Franka 를 `/World/franka` 에 올린다 | `setup_graph` 가 `no articulation root` 로 멈춘다 |
| 2 | `setup_scene` | 테이블 · 블록 1 + 실린더 1 · 카메라 prim · **조명 둘**(주광 `DistantLight` + 보조 `DomeLight`) | scene TF 가 없어 `/scene/objects` 가 빈다 |
| 3 | `setup_graph` | OmniGraph — clock · joint_states · 팔·그리퍼 명령 · scene TF · 카메라 | **ROS 로 아무것도 안 나간다** |
| 4 | `place_robot` | `panda_link0` 을 월드 원점으로 | 그리퍼가 "도달했다"면서 **허공을 쥔다** (§6) |
| 5 | `set_home_pose` | Play 시작 자세를 `ready` 로 | 접힌 자세로 시작해 첫 계획이 막힌다 |
| 6 | `tune_drive` | 팔 관절 drive 게인 | Phase 1 시정수 τ 가 **177 ms** (기준 50) |
| 7 | `tune_grasp` | 손가락 drive · 손끝 마찰 | Phase 6 에서 **블록이 손가락 사이로 미끄러진다** |

**순서가 의미를 갖는다.** `load_robot` 이 먼저여야 그래프가 로봇을 찾고, `setup_scene`이 `setup_graph` 보다 앞서야 TF 대상 prim 이 존재한다.

**전부 멱등이다** — 여러 번 돌려도 같은 상태가 된다. `load_robot` 은 이미 로봇이 있으면 아무것도 하지 않아 튜닝·자세를 덮어쓰지 않는다.

> **`tune_drive` / `tune_grasp` 가 특히 빠뜨리기 쉽다.**
> 없으면 검사가 "시뮬레이터가 이상하다"처럼 보이지 실제 원인(**기본 자산이 튜닝되지 않았다**)을 가리키지 않는다.

### 그 밖의 sim_side 스크립트 (필요할 때만)

| 스크립트 | 하는 일 |
|---|---|
| `check_colliders.py` | 충돌·배치 진단 (읽기 전용) |
| `check_bridge.py` | Isaac **안에서** ROS 토픽이 보이는지 — 브리지 문제인지 네트워크 문제인지 가른다 |
| `verify_saved_scene.py` | 저장된 scene 검증 |
| `headless_bringup.py` | 위 일곱을 순서대로 도는 진입점 (`--gui`/`--headless` 가 쓴다) |

---

## 4. 확인

```bash
source ./.rdfprc

python3 scripts/isaac/is_topics.py          # 배관 진단 — 먼저 이것
python3 scripts/isaac/is_check_phase0.py    # 골격          5/5
python3 scripts/isaac/is_check_phase1.py    # 팔 명령       5/5
python3 scripts/isaac/is_check_phase2.py    # 그리퍼        6/6
python3 scripts/isaac/is_check_phase3.py    # scene 객체    5/5
python3 scripts/isaac/is_check_phase4.py    # 카메라        6/6
python3 scripts/isaac/is_check_phase6.py    # 물리 파지     6/6
```

> ⚠️ **`phase6` 는 파지 상태로 끝난다 — 다시 돌리기 전에 `is_recover.py` 를 부른다.**
> 손가락이 블록을 문 채 남으므로 다음 실행의 「기준 자세」 검사가 실패한다(실측: 개구 폭 0.0448 m, 관절오차 0.0256 rad). 복구는 그리퍼를 열고 servo 를 멈춘 뒤 계획 없이 `ready` 로 되돌린다.
>
>     python3 scripts/isaac/is_recover.py
>
> **복구 뒤 `/gripper_states.goal` 은 `grasp` 로 남는다.**
> `is_recover` 는 그리퍼를 액션으로 직접 열어 `GripperNode` 를 거치지 않기 때문이다 — 폭은 열렸는데 `goal` 은 직전 `phase6` 의 것이라 "grasp 가 실패한 채 멈췄다"로 읽기 쉽다. 다음 명령을 보내면 갱신되므로 실해는 없다.
>
> ⚠️ **`phase1` 의 계단 응답에는 JTC 보간이 섞인다** (최소 도달 10 ms + CM update 주기).
> 시뮬레이터만의 τ 가 아니라 **명령 사슬 전체**의 값이다 — 실측 35.5 ms.

빠른 확인만 필요하면:

```bash
ros2 topic hz /clock                        # 약 60 Hz (발행 주기다 — 배속은 phase0 이 잰다)
ros2 topic hz /isaac/camera/image_raw       # 약 10 Hz (isaac_scene.json 의 camera.fps)
ros2 topic echo /gripper_states --once      # width · stalled · at_goal
ros2 run tf2_ros tf2_echo panda_link0 block_a
```

> ⚠️ **위 넷 중 셋(`hz`·`hz`·`echo`)은 `ros2` 데몬을 탄다.**
> 데몬이 낡은 캐시를 든 채 살아 있으면 두 가지로 나타난다: **빈 결과**(`topic echo` 가 20초를 기다려도 아무것도 안 낸다) 또는 **traceback**(`xmlrpc.client.Fault: RuntimeError: !rclpy.ok()`). **노드가 죽은 것이 아니다.**
>
>     ros2 daemon stop            # 한 번이면 풀린다 (다음 호출이 새로 띄운다)
>     ros2 topic echo --no-daemon /gripper_states --once     # 또는 데몬을 아예 우회
>
> `tf2_echo` 는 데몬을 안 쓰므로 늘 동작한다. 「배관 진단은 `is_topics.py` 를 먼저」가 이 문제를 피하는 길이기도 하다 — 직접 구독하므로 데몬과 무관하다.

### 그 밖의 스택 쪽 스크립트 (필요할 때만)

`scripts/isaac/` 에는 검사 말고도 둘이 더 있다. 정기 절차가 아니라 **막혔을 때** 쓴다.

| 스크립트 | 하는 일 |
|---|---|
| `is_recover.py` | 팔을 **계획 없이** 기준 자세로 되돌린다. 시작 자세가 충돌이면 MoveIt 이 계획 자체를 거부하므로(`INVALID_MOTION_PLAN`, -2) 트윈 팔 오퍼레이션·replay GUI 의 「위치 초기화」·텔레오퍼레이션 복귀가 **전부 동시에** 막힌다 — 빠져나오려면 계획을 안 거치는 경로가 필요하다. `--target extended` / `--no-gripper` |
| `is_probe_srdf.py` | `/move_group/get_parameters` 가 어떤 조건에서 응답하는지 2×2(파라미터 크기 × `use_sim_time`)로 가른다. Phase 0 에서 "`use_sim_time` 은 되는데 계획은 타임아웃"이 나왔을 때 쓴 진단이다 |

> **`is_recover.py` 는 servo 를 먼저 멈춘다.**
> servo 가 충돌 정지 상태일 때 명령 채널에 직접 쓰면 내부 상태가 깨져 **이후 출력이 전부 NaN** 이 되는데, 그러면서 status 는 `NO_WARNING` 을 유지해 지표만 보면 정상으로 보인다. `stop_servo`/`start_servo` 쌍을 쓰며, `pause`/`unpause` 는 쓰지 않는다 — `unpause_servo` 가 성공을 반환하면서 발행을 되살리지 못한 적이 있다.

---

## 5. 정리

```bash
rdfpctl stack down --dry-run        # 무엇을 죽일지 먼저 본다
rdfpctl stack down                  # Isaac + 스택 + 고아 노드 + ros2 데몬
rdfpctl stack down --ros            # 시뮬레이터는 두고 스택만
```

---

## 6. 자주 물리는 함정

### 창이 안 뜬다 — **NVIDIA 드라이버가 갱신되고 재부팅하지 않았다**

`[bringup] PLAY` 까지 찍히고 1분쯤 뒤 프로세스가 **오류 메시지 없이** 사라진다. 원인은 Kit 로그에만 있다.

```bash
grep -h 'NVML\|No device could be created' ~/isaacsim/kit/logs/Kit/*/6.0/kit_*.log | tail -3
nvidia-smi        # "Failed to initialize NVML: Driver/library version mismatch"
```

드라이버 패키지가 갱신되면 사용자 영역 라이브러리는 바로 바뀌지만 커널 모듈은 재부팅 전까지 옛 버전이라, RTX 가
GPU 장치를 하나도 만들지 못한다(`NVML_ERROR_LIB_RM_VERSION_MISMATCH`). **재부팅하면 풀린다.** 2026-10-19 에는
unattended-upgrade 가 10-11 새벽에 595.91 → 595.99 로 올린 것이 원인이었다. 재발을 막으려면
`/etc/apt/apt.conf.d/50unattended-upgrades` 의 `Unattended-Upgrade::Package-Blacklist` 에 `"nvidia-";` ·
`"libnvidia-";` 를 넣는다. `./scripts/isaac/is_check_prereq.sh` 가 이 상태를 실패로 잡는다.

### 카메라 토픽이 안 뜬다 — **절전(suspend)에서 복귀한 뒤 CUDA 가 깨졌다**

Isaac 은 떠 있는데 `/isaac/camera/image_raw` 가 나오지 않고, 기동 직후부터 로그에 같은 오류가 쉬지 않고 쌓인다(2026-12-01 에는 6분에 230 MB 를 넘었다).

```text
[Error] [omni.rtx] CUDA error 999: cudaErrorUnknown - unknown error)
[Error] [carb.cudainterop.plugin] Failed to set the CUDA device: 0
```

`nvidia-smi` 는 GPU 를 정상으로 보여 주므로 위 드라이버 불일치와 구분된다. Isaac 만의 문제가 아니라 시스템의 CUDA 가 깨진 것이며, 다른 프로그램에서도 CUDA 가 안 잡힌다. 절전에서 복귀한 뒤 `nvidia_uvm` 모듈이 깨지는 경우다 — 커널 로그에 `PM: suspend exit` 가 있으면 이것이다.

```bash
journalctl -k --since '-3 days' | grep 'PM: suspend'                       # 절전 복귀 기록
~/development/rdfp/rdfp-train/.venv/bin/python -c "import torch; print(torch.cuda.is_available())"   # False 면 깨진 것
```

**`nvidia_uvm` 을 다시 올리면 풀린다.** 먼저 오류만 내고 있는 Isaac 을 `rdfpctl stack down --isaac` 으로 내리고, `nvidia_uvm` 을 쓰는 프로세스가 없는 상태에서 실행한다(`lsmod | grep nvidia_uvm` 의 사용 수가 0).

```bash
sudo rmmod nvidia_uvm && sudo modprobe nvidia_uvm
~/development/rdfp/rdfp-train/.venv/bin/python -c "import torch; print(torch.cuda.is_available())"   # True 면 복구
```

`rmmod` 가 사용 중이라 거부하거나 그래도 `False` 면 재부팅한다. 수집 호스트는 절전을 끄는 편이 안전하다.

### 시뮬레이터를 재시작하면 **ROS 스택도 다시 띄운다**

Isaac 을 다시 띄우면 sim 시계가 0 으로 돌아가는데, 살아남은 스택의 TF 버퍼에는 **더 큰 타임스탬프의 옛 데이터**가 남아 새 데이터가 버려진다.

```
Warning: TF_OLD_DATA ignoring data from the past for frame panda_link1 at time 7.31
```

경고로만 끝나지 않는다 — `/scene/objects` 가 **직전 실행에서 물체를 놓았던 자리**를 계속 말하고, 그것을 믿은 파지가 빗나간다(실측 10 cm). `tf2_echo` 로 TF 를 직접 보면 갈린다.

**조치:** `rdfpctl stack down --ros` 후 스택만 다시 띄운다.

### 같은 경고인데 **Isaac 이 두 개**인 경우 — timestamp가 작다

위와 **증상이 같고 원인이 반대다.** 갓 띄운 스택에서 나오고, timestamp가 **작다.**

```
[isaac_scene_state_node-14] Warning: TF_OLD_DATA ignoring data from the past
                            for frame table at time 17.433333
```

프레임이 **씬 물체 이름**(`table` · `block_a` · `cylinder_a`)이고 timestamp가 십여 초면 위 항목이 아니다. 스택은 방금 떴으니 낡은 버퍼를 가질 수 없다 — **Isaac 이 둘이고, 먼저 뜬 쪽의 큰 시계가 버퍼를 채워** 새로 뜬 쪽의 작은 timestamp가 과거로 버려지는 것이다. 실측(2026-09-20)에서 20분 된 인스턴스가 sim 1124 초, 2분 된 쪽이 17 초였다.

```bash
ros2 topic info /clock | grep Publisher    # 2 이면 이것이다 (정상은 1)
ros2 topic info /tf    | grep Publisher
```

⚠️ **`--shutdown rdfp` 를 쓰면 이 상황에 들어가기 쉽다.**
그 값은 시뮬레이터를 **일부러 남기므로**, 수집이 끝난 뒤 습관적으로 `run_isaac_sim.sh` 를 다시 치면 **둘이 된다.** `run_isaac_sim.sh` 는 기존 인스턴스를 확인하지 않는다.

**조치:** `rdfpctl stack down` (인자 없이 — Isaac 까지) 후 처음부터 다시 띄운다. 정리 후 하나만 띄우면 `/clock` 발행자가 1 로 돌아오고 경고가 **0 건**이 된다.

### 시뮬레이터 재시작 — **Stop/Play 와 프로세스 재시작을 구분한다** (plugin)

**타임라인 Stop → Play 는 스택을 다시 띄울 필요가 없다.** `resetOnStop` 이 꺼져 있어 sim 시계가 되감기지 않는다 — 정지 중에는 토픽이 멎지만 Play 하면 스스로 돌아온다 (실측 `TF_OLD_DATA` 0 건). 헤드리스에서는 서비스로 건다:

```bash
ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState "{state: {state: 0}}"   # Stop
ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState "{state: {state: 1}}"   # Play
```

**프로세스를 다시 띄웠을 때만 스택도 다시 띄운다.** 그때는 시계가 0 으로 돌아가 TF 버퍼에 미래 타임스탬프가 남고 `TF_OLD_DATA` 가 쏟아진다(실측 6,424 건). 그런데 **컨트롤러는 계속 `active` 라고 보고한다** — 상태를 건강 신호로 쓰면 안 된다.

```bash
ros2 topic hz /clock          # 멎었으면 시뮬레이터 쪽
ros2 topic echo /ee_pose --once | head -4   # stamp 가 안 늘면 스택이 죽은 것이다
```

조치는 `rdfpctl stack down --ros` 후 스택만 재기동. **복구되는 것을 실측으로 확인했다** — 게이트 통과, `TF_OLD_DATA` 0 건, 세 채널 stamp 일관.


### `ros2 launch` 를 죽여도 **자식 노드는 산다**

터미널에서 Ctrl-C 로 끝내면 정리되지만, 프로세스를 `kill` 하거나 세션이 끊기면 `move_group` · `isaac_scene_state` 등이 부모 없이 계속 돈다. 스택을 다시 띄우면 노드가 둘씩 되고, **액션 서버가 둘이면 클라이언트가 엉뚱한 쪽 응답을 받는다.**

```bash
ros2 node list | sort | uniq -c    # 2 이상인 것이 있으면 고아다
```

**수집에서는 증상이 다르게 나온다 — 카메라가 느려진다** (2026-09-20 실측).
고아가 남은 채로 다음 회차를 띄우니 `/isaac/camera/image_raw` 가 **3.05 → 1.11 Hz** 로 떨어졌다. 오류도 경고도 없고 영상이 성기게 담길 뿐이라, **데이터를 다 모은 뒤에야 샘플 수로 드러난다.** `run_collect_isaac.sh` 는 자기가 띄운 자식만 **부모-자식 관계로** 거두므로 (이름으로 고르면 남의 스택이나 자기 자신을 잡는다) 그 경로에서는 안 남지만, 손으로 띄웠다면 `rdfpctl stack down` 로 정리하고 시작한다.

### 적재한 bag 을 그대로 두면 **다음 회차의 관절 데이터가 0 건이 된다**

**sim 시계는 시뮬레이터 재기동마다 0 으로 되감긴다.**
에피소드 키가 `(start_sec, start_nanosec)` 인데 그것이 sim time이라, **회차가 다르면 키가 겹칠 수 있다.** 2026-09-20 실측에서 옛 bag 이 sim 31.9~896.6 초, 새 bag 이 701.1~779.4 초로 구간이 통째로 겹쳤고, 함께 적재하니 새 에피소드 둘이 `joint_states` · `motion_*` · `gripper_*` 전부 **0 건**으로 커밋됐다.

**증상이 "에피소드가 없다"가 아니라 "에피소드는 있는데 속이 비었다"** 라 더 안 보인다 —
`image_frames` 는 레코더 sidecar 의 `episode_key` 로 붙으므로 **이미지만 정상으로 들어가** 겉보기에 멀쩡하다. 같은 bag 을 **혼자** 적재하면 제대로 들어간다.

```bash
# 적재 뒤 확인 — 0 인 에피소드가 있으면 이것이다
psql "$RDFP_DB_DSN" -c "select s.id from sessions s
  where not exists (select 1 from joint_states j where j.episode_id = s.id)"

# 예방: 적재한 bag 은 rosbag_dir 밖으로 (§2 의 세션 단위 명령을 쓴다 —
# 날짜 디렉터리째 mv 하면 같은 날 두 번째부터 조용히 실패한다)
```

`run_collect_isaac.sh` 는 기동할 때 `rosbag_dir` 에 bag 이 남아 있으면 경고한다.

### `/scene/reset` 을 CLI 로 불렀는데 안 돌아온다

**노드는 이미 적용했을 수 있다.**
실측에서 `ros2 service call /scene/reset` 이 40초 동안 안 돌아왔는데 노드 로그에는 호출 2초 뒤 `scene reset applied: 1 object(s)` 가 찍혀 있었다. 같은 요청을 rclpy 클라이언트로 보내면 0.03초에 온다 — **CLI 쪽이 간헐적으로 응답을 놓친다**(데몬과는 다른 경로다). 기다리지 말고 **물체가 옮겨졌는지 TF 로 먼저 본다**:

```bash
ros2 run tf2_ros tf2_echo panda_link0 block_a
```

트윈은 rclpy 경로라 영향이 없다.

### `readiness_gate` 가 기다리는 모습을 못 봤다

**정상이다.**
Isaac 이 이미 Play 중이면 게이트는 흐르고 있던 `/isaac_joint_states` 의 첫 메시지를 받고 **즉시** 통과한다 — "Waiting for the simulator" 와 "Simulator is ready" 가 같은 밀리초에 찍힌다. 게이트가 CM 앞에 있는 이유는 Isaac 이 **아직 Play 가 아닐 때**를 막기 위해서다.

### 스테이지를 저장해 두지 않는다

`.usd` 로 저장하면 매번 짓지 않아도 되지만, 물체 이름·크기가 USD 와 `isaac_scene.json` **두 곳에** 살게 된다. JSON 은 `isaac_scene_state_node` 도 읽는 정본이라, 갈라지면 시뮬레이터와 ROS 가 다른 크기를 믿는다 — **에러 없이.** 매번 스크립트로 짓는 편이 느려도 어긋나지 않는다.

### 화면이 검다 / 카메라 이미지가 새까맣다

**씬에 조명이 없으면 그렇다.**
전체 편집기로 띄우면 기본 스테이지에 `/Environment/defaultLight` 가 딸려 오지만 `--gui`/`--headless` 는 **빈 스테이지**에서 시작하므로 조명을 직접 만들어야 한다. `setup_scene` 이 돔 라이트를 만든다.

Stage 탭에 물체는 보이는데 뷰포트만 검다면 이 경우다. `ros2 topic echo` 로는 드러나지 않으니 픽셀을 봐야 한다:

```bash
python3 scripts/isaac/is_check_phase4.py   # 3. 내용 항목이 잡는다
```

> **이 검사가 없던 동안 새까만 이미지가 5/5 로 통과했다** (2026-09-02).
> 주파수·해상도·인코딩·스탬프가 전부 맞았기 때문이다 — 배관은 멀쩡했고 조명만 없었다. 그 데이터로 학습하면 아무 신호도 없는 영상이 쌓이고, 열어보기 전까지 드러나지 않는다.

### 화면이 하얗게 날아간다

`DomeLight` 는 **배경 자체를 칠한다.**
세기를 올리면 물체가 밝아지는 게 아니라 배경이 백색이 된다. 주광은 `DistantLight`(배경을 칠하지 않는다)로 두고 돔은 그림자 안쪽을 채울 만큼만 낮게 둔다 — `setup_scene.py` 의 `DISTANT_LIGHT_INTENSITY` / `DOME_LIGHT_INTENSITY`.

검사의 「내용」 항목이 **표준편차**도 보므로 하얗게 날아간 평면도 잡힌다.

### 카메라가 엉뚱한 곳을 본다

**검사로는 못 잡는다.**
노출과 편차가 정상이어도 프레임에 작업 영역이 없을 수 있다 — 실제로 그랬다(시선이 테이블을 지나쳐 빈 바닥을 봤고, 그다음엔 화면이 90° 돌아갔다). **눈으로 한 번 봐야 한다:**

```bash
python3 - <<'EOF'
import rclpy, numpy as np, cv2
from sensor_msgs.msg import Image
rclpy.init(); n = rclpy.create_node('peek'); got = []
n.create_subscription(Image, '/isaac/camera/image_raw', lambda m: got.append(m), 5)
while not got: rclpy.spin_once(n, timeout_sec=0.2)
m = got[-1]
a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
cv2.imwrite('/tmp/isaac_cam.png', cv2.cvtColor(a, cv2.COLOR_RGB2BGR))
print('/tmp/isaac_cam.png')
EOF
```

자세를 고칠 때는 **look-at 으로 세 축을 다 잡는다** — 축 하나만 돌리면 시선은 맞아도 화면이 돌아간다. 계산식은 `isaac_scene.json` 의 `_camera_comment` 에 있다.

### 기동 로그의 경고 — 무시해도 되는 것

`--headless` / `--gui` 출력에 매번 나오지만 **손댈 필요가 없는** 줄들이다. 다 아는
것으로 적어 두는 이유는, 이 중 하나를 쫓다가 반나절을 쓴 적이 있어서다.

| 줄 | 뜻 | 조치 |
|---|---|---|
| `[ROS2 Publish Joint State] Reading from targetPrim is deprecated` | 그래프가 구식 입력 방식을 쓴다 | 없음. 동작한다 |
| `OgnROS2PublishTransformTree: using targetPrims ... deprecated` | 같은 종류 | 없음 |
| `OgnROS2CameraInfoHelper: frameSkipCount deprecated` | `omni:sensor:tickRate` 로 옮기라는 안내 | **없음.** 옮겨 봤고 5 Hz 가 9.9 Hz 로 깨진다 (`setup_graph.py` 주석) |
| `Deprecated: direct use of ITimeline callbacks` | Kit 내부 | 없음 |
| `[omni.rtx] DLSS increasing input dimensions: Render resolution of (320, 240) is below minimal input resolution of 300.` | 카메라 렌더에 DLSS 가 붙는다 | **없음 — 아래** |

DLSS 줄만 설명이 필요하다. 뷰포트가 아니라 **우리 카메라** (`/Render/OmniverseKit/HydraTextures/Replicator`)에 붙은 것으로, 640×480 출력을 절반 해상도에서 올리려다 DLSS 최소 입력(300)에 못 미쳐 **DLSS 가 스스로 입력을 키운다**는 뜻이다. 2026-09-02 에 두 가지를 재 보았다.

* **끌 수 없다.**
  `SimulationApp(anti_aliasing=0)` 과 런치 인자 `--/rtx/post/aa/op=0` · `--/rtx-defaults/post/aa/op=0` 을 **모두** 줘도(인자가 전달되는 것까지 확인) 경고와 동작이 그대로다.
* **끌 이유도 없다.**
  라플라시안 분산이 정지 174.6(DLSS) / 176.2(끔), 팔을 흔드는 중 145.0 / 145.3 으로 0.2~0.9% 차이 — 잡음 수준이다.

그래서 노브를 두지 않았다. `headless_bringup.py` 주석에 같은 내용이 있다.

**한때 여기 있다가 고쳐진 줄**: `Forcing fy to fx (753.39 != 733.00) ... as renderer
assumes square pixels`.
이건 무해하지 않았다 — `setup_scene.py` 가 초점거리만 넣고 조리개는 USD 기본값(20.955 × 15.2908, 비율 1.3704)에 맡겨 640×480(1.3333)과 어긋나 있었고, 그래서 **prim 이 적어 놓은 세로 화각과 실제로 렌더된 화각이 4% 달랐다.** 이미지는 멀쩡해 보이므로 경고를 읽지 않으면 드러나지 않는다. 지금은 세로 조리개를 해상도에서 유도하고 가로 기본값을 21.0 으로 두어(20.955 는 float32 에서 마지막 자리가 갈라진다) `fx == fy` 가 정확히 성립한다. `camera_info` 의 `fx` 는 733.0 에서 731.4 로 바뀌었다. 회귀 검사: `robot_control/tests/test_isaac_camera_intrinsics.py`.

### 로봇이 원점에 있어야 한다

ROS 쪽 static TF 가 `world → panda_link0 = 항등변환`으로 못박혀 있다. 자산을 드래그해 올리면 원점이 아닌 자리에 떨어지는데, 그러면 **로봇 내부는 일관되고 scene 물체만 어긋나** 그리퍼가 "0.5 mm 오차로 도달"했다고 보고하며 허공을 쥔다. `place_robot` 이 그 일을 한다.

---

## 7. 관련 문서

- [isaac_backend.md](isaac_backend.md) — Phase 0~11 설계·수용 기준,
  배포 형태, Isaac 6.0 재검증 결과
- [../scene/isaac_scene_reset.md](isaac_scene_reset.md) — `/scene/reset` 경로와
  선행 조건
- [../gripper/gripper_action_node_guide.md](../../control/gripper_action_node_guide.md) —
  그리퍼 노드 파라미터 (`stall_effort` 등)
- [../../scripts/run_isaac_sim.sh](../../../scripts/run_isaac_sim.sh) — 기동 스크립트
  (환경 변수의 이유가 머리에 적혀 있다)
- [../../scripts/run_collect_isaac.sh](../../../scripts/run_collect_isaac.sh) — 수집 계층 +
  rosbag 기동 (조용히 실패하는 네 자리가 머리에 적혀 있다)
- [../../scripts/kill_stack.sh](../../../scripts/kill_stack.sh) — 정리 스크립트
- [../collect/수집_계층_얹기_절차서.md](../../collect/수집_계층_얹기_절차서.md) —
  `rdfp_collect` 의 **백엔드 중립** 설명 (mock · 펑션베이 포함)
- [../collect/저장_형식.md](../../learning/저장_형식.md) — 적재 뒤 학습
  샘플로 바꾸는 `export` 의 저장 형식
