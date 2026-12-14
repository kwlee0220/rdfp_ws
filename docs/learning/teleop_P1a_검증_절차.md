# teleop 레이블 통일 P1a — 3단계 검증 절차 (Isaac · 펑션베이)

| 항목 | 내용 |
|---|---|
| **목적** | servo 설정값 기록(`servo_setpoint_recorder` → `/servo_setpoints`)이 실제로 맞게 기록 · 적재되고, 그것으로 만든 레이블이 의도대로 평가되는지 확인한다 |
| **근거** | [teleop_레이블_통일_검토_초안.md](teleop_레이블_통일_검토_초안.md) §4.1 (§2.3 기록 규약, §2.3.1 servo 출력 채널 분리, §2.4 연산 변환, §2.3.4 경계) |
| **도구** | `scripts/servo_setpoints_probe.py --backend <백엔드>`(라이브 측정) · `scripts/check_servo_labels.py`(적재 · export 대조) · 유휴 드리프트 `scripts/isaac/is_servo_idle.py` · `scripts/functionbay/fb_servo_idle.py`(P5) · Isaac 조작감 `scripts/isaac/is_servo_push.py` · 펑션베이 비-servo 발행자 `scripts/functionbay/fb_ready.py` |
| **언제 다시 돌리나** | servo 출력 경로 · 기록 노드 · servo 설정을 바꿨을 때, 그리고 펑션베이 `t1` 은 P2(벤더 중력 보상) 반영 뒤 한 번 더(§2.1) |
| **결과** | §6 — Isaac 2026-12-11, 펑션베이 `t1` 2026-12-12 모두 통과 |

## 0. 백엔드 차이

펑션베이에는 ros2_control 이 없어 servo 출력이 다른 길로 간다. 단계 번호와 도구는 같고, 아래가 다르다.

| | Isaac | 펑션베이 |
|---|---|---|
| servo 출력 | `/servo_node/joint_trajectory` (`JointTrajectory`, 단일점) | `/servo_node/commands` (`Float64MultiArray`, 이름 없음) |
| 기록 노드의 자리 | servo 와 JTC 사이 **relay** — 기록 노드가 죽으면 teleop 이 멈춘다 | `servo_command_bridge` 옆 **탭 구독** — 기록 노드가 죽어도 teleop 은 돌고 **기록만 조용히 빠진다** |
| 하류(다른 발행자도 쓰는 토픽) | `/panda_arm_controller/joint_trajectory` | `/input/panda_joint` (`JointState`) — 트윈 `TrajectoryStreamer` · 재생 GUI · `fb_*` 스크립트가 함께 쓴다 |
| 관절 순서 | 메시지의 `joint_names` | 프로파일 `arm_command.joint_names` (배열 순서가 계약이다) |
| 목표 timestamp | 수신 + `time_from_start`(34 ms) | **수신 timestamp** (servo 가 stamp · `time_from_start` 를 안 싣는다) |
| 시계 | sim (`use_sim_time: true`) | 벽시계 (`use_sim_time: false`) |
| 조작감 시험 | 필요 (relay 가 경로에 끼었다) | **생략** — 기록 노드가 경로 밖이다 |
| L3 와의 예상 이동 | 약 **+40 ms** (L3 가 JTC 출력이라 늦다, §5) | 약 **0** (bridge 한 단계만큼) |
| 중력 보상 | 컨트롤러가 잡는다 | servo 경로에는 우리 보상이 없다. `t1` 은 벤더 솔버 보상을 요청했다(P2) — 반영 전후로 servo 속도 · 처짐이 달라진다 |

펑션베이는 기록 노드가 경로 밖이라 **기록이 빠져도 증상이 없다.** 그래서 수집 전 점검(`run_collect_functionbay.sh` ⑦)이 `/servo_node/commands` 구독자에 `servo_setpoint_recorder` 가 있는지 보고, 없으면 경고를 낸다(트윈 수집을 막지 않으려고 멈추지는 않는다). **이 검증에서는 그 경고가 없어야 한다.**

## 1. 한눈에 보기

| 단계 | 확인 | 도구 | 합격 기준 |
|---|---|---|---|
| 1-1 | relay(Isaac) · bridge(펑션베이)가 servo 출력을 빠짐없이 전달하고 기록 노드도 같은 메시지를 받는가 | `servo_setpoints_probe` [2] · [3] | 전달 안 된 원본 **0**. Isaac 은 지연 p95 가 servo 주기(34 ms)보다 충분히 작다. 펑션베이는 `velocity 가 비어 나간 전달` **0**, 기록 안 된 기록 대상 원본 **0** |
| 1-1 | (Isaac) 조작감이 relay 전과 같은가 | `is_servo_push` | 입력 1.0 · 0.5 · 0.25 에서 130 · 63 · 28 mm/s 근처, 비례 유지 |
| 1-2 | servo 원본의 성질 · 무입력 발행 | `servo_setpoints_probe` [1] | 판정 없음 — **값을 기록한다** (stamp · `time_from_start` · 주기, 키를 뗀 뒤 발행이 멈추는가) |
| 1-3 | 다른 발행자의 하류 명령이 기록에 섞이지 않는가 | `servo_setpoints_probe` [2] · [3] | servo 가 아닌 하류 입력 **> 0** 이면서 혼입 **0** |
| 1-3 | 기록의 목표 timestamp가 맞는 시계 · 값인가 | `servo_setpoints_probe` [3] | 목표 − 원본 수신 ≈ Isaac `time_from_start`(34 ms) · 펑션베이 **0** (음수 · 수 초 차이면 시계가 다르다) |
| 1-4 | 설정값이 목표 timestamp가 속한 에피소드에만 적재되는가 | `check_servo_labels` [A] | 창 밖 **0**, 키를 누른 채 시작한 회차의 첫 설정값 지연 ≤ servo 주기 |
| 1-5 | servo 를 켜 둔 채 쉬는 동안 팔이 흐르거나 기록이 남지 않는가 (P5) | `is_servo_idle` · `fb_servo_idle` | 유휴 구간 servo 출력 · 기록 **0 건**, 최대 관절 변화 ≤ **0.5 mrad** (넘으면 `stop_servo` 뒤 기준선과 견준다) |
| 2-1 | `PlanLabel.at()` 이 설정값을 그대로 돌려주는가 | `check_servo_labels` [B] | 최대 차이 ≤ 1e-9 rad |
| 2-2 | NPZ · LeRobot v3 의 관절 순서와 action 이 같은 레이블에서 나왔는가 | `check_servo_labels` [C] | 관절 순서 일치, 최대 차이 ≤ 1e-5 rad (float32) |
| 2-3 | 트윈 전용 export 가 바뀌지 않았는가 | §4.3 의 비교 | 같은 에피소드의 action · state 가 비트 단위로 같다 |
| 3 | L3(`/target_joint_cmds`)와의 차이 | `check_servo_labels` [D] | 판정 없음 — 차이와 최적 이동을 기록한다(예상은 §0 표) |

종료 코드: `servo_setpoints_probe.py` 는 혼입 · 전달 누락이 있으면 1, servo 원본을 한 건도 못 받으면 2. `is_servo_idle.py` · `fb_servo_idle.py` 는 유휴 판정을 어기면 1, 측정을 못 하면 2. `check_servo_labels.py` 는 [A] · [B] · [C] 중 하나라도 어긋나면 1, 점검을 못 하면 2. [D] 와 1-2 는 판정하지 않는다 — 표를 채우는 값이다.

## 2. 준비

### 2.1 빌드 · 데이터 루트

```bash
cd ~/development/ros/rdfp_ws
colcon build --packages-select robot_control rdfp
source ./.rdfprc
export P1A_ROOT=/data/rdfp/p1a_<isaac|fb>_$(date +%Y%m%d)
mkdir -p "$P1A_ROOT"
```

검증용 수집은 평소 데이터와 섞지 않는다. Isaac 은 재기동마다 sim 시계가 0 으로 되감기므로, 같은 `rosbag_dir` 에 옛 bag 이 있으면 에피소드 키가 겹쳐 적재가 거부되거나 속이 빈다. 수집 스크립트(`--data-root`)가 그 아래에 `rosbag` · `dataset.yaml` 을 만든다. ⚠️ **그 `dataset.yaml` 은 `RDFP_DB_DSN` 을 그대로 써서 검증 에피소드가 주 DB 에 들어간다** — 따로 두려면 적재 전에 `db.dsn_env` 를 다른 DB 로 바꾸고, 아니면 끝난 뒤 `rdfpctl db delete` 로 지운다.

**펑션베이는 씬과 보상 상태를 적어 둔다.** 프로파일의 `sim_scene`, 빌드 이름, 그 씬의 중력 보상이 우리 것인지 벤더 것인지(`sim_scenes.<씬>.motion.gravity_compensation` 이 블록이면 우리 것, `null` 이면 벤더 것)를 결과 표에 남긴다. `t1` 은 P2 반영 뒤 이 절차를 한 번 더 돌린다 — servo 가 처짐을 되읽지 않아 같은 키로 더 빨리 움직이고(`r2` 에서 1.55배), §3.2 의 주기 · 구간과 손 느낌이 바뀐다. 합격 기준은 같다.

### 2.2 띄우는 순서

**Isaac** — [isaac_bringup_runbook.md](../backends/isaac/isaac_bringup_runbook.md) §2 와 같다. 트윈은 띄우지 않는다 — teleop 과 같은 컨트롤러를 두고 싸우고, 트윈 연산이 섞이면 에피소드가 `mixed_command_sources` 로 빠진다.

| 터미널 | 명령 |
|---|---|
| 1 | `rdfpctl sim isaac --gui` |
| 2 | `rdfpctl stack up panda_isaac` |
| T (teleop) | `rdfpctl teleop keyboard panda_isaac` |
| M (측정 · 수집) | 아래 명령 |

**펑션베이** — [펑션베이_시뮬레이터_사용법.md](../backends/functionbay/펑션베이_시뮬레이터_사용법.md) §2 ①~⑥ 과 같다: **솔버 → 시뮬레이터 → `ros_tcp_endpoint` → `/scene/start` → 로봇 스택 → 차트 종료 대기.** 차트가 끝나기 전에 `/input/*` 로 명령이 가면 차트가 끊기므로 teleop 키 · `fb_ready.py` 는 ⑥ 뒤에 쓴다.

| 터미널 | 명령 |
|---|---|
| (Windows) · 1 | 솔버 · 시뮬레이터 · `ros_tcp_endpoint` · `/scene/start` (사용법 §2 ①~④) |
| 2 | `rdfpctl stack up panda_functionbay` → 다른 터미널에서 `./scripts/functionbay/fb_wait_chart.py` |
| 3 | `rdfpctl twin up rdfp01` — §3.4 부터 (수집 전 점검이 트윈을 요구한다) |
| T (teleop) | `rdfpctl teleop keyboard panda_functionbay` |
| M (측정 · 수집) | 아래 명령 |

펑션베이 트윈은 **띄우되 연산을 내리지 않는다** — `/input/panda_joint` 로 teleop 과 같은 팔을 두고 싸우고, 에피소드 안에서 섞이면 `mixed_command_sources` 로 빠진다. 차트가 끝난 뒤 팔을 처음 움직이기 전에 `./scripts/functionbay/fb_ready.py` 로 그리퍼를 열고 `ready` 로 간다(사용법 §2 ⑥).

### 2.3 배선 확인

```bash
# Isaac — servo 가 전용 토픽으로 내고 기록 노드가 JTC 로 relay 한다
ros2 node list | grep servo_setpoint_recorder
ros2 topic info -v /servo_node/joint_trajectory            # 발행 servo_node, 구독 servo_setpoint_recorder
ros2 topic info -v /panda_arm_controller/joint_trajectory  # 발행자에 servo_setpoint_recorder 가 있다

# 펑션베이 — 기록 노드가 bridge 옆에서 탭 구독한다
ros2 node list | grep -E 'servo_setpoint_recorder|servo_command_bridge'
ros2 topic info -v /servo_node/commands   # 구독 servo_command_bridge 와 servo_setpoint_recorder
ros2 topic info -v /input/panda_joint     # 발행자에 servo_command_bridge (기록 노드는 없다 — 탭이다)
```

Isaac 에서 JTC 입력의 발행자에 `servo_node` 가 보이거나, 펑션베이에서 `/servo_node/commands` 구독자에 `servo_setpoint_recorder` 가 없으면 옛 빌드(2026-12-11 전)로 띄운 스택이다. 펑션베이는 그래도 teleop 이 멀쩡히 돌아 다른 증상으로는 알 수 없다.

## 3. 1단계 — 기록 · 적재

### 3.1 전달과 조작감 (1-1)

터미널 M 에서 측정을 걸고 터미널 T 에서 이동 키를 몇 번 눌렀다 뗀다.

```bash
./scripts/servo_setpoints_probe.py --backend <panda_isaac|panda_functionbay> --seconds 60 --csv "$P1A_ROOT/live_relay.csv"
```

[2] 의 `전달 안 된 원본` 이 0 이어야 한다. [2] 의 `지연` 은 측정 노드가 두 토픽을 받은 timestamp의 차이다.

- **Isaac** — 지연이 servo 주기(34 ms)에 비해 작은지 본다(DDS 전달 한 번 + relay 콜백 하나).
- **펑션베이** — 두 값을 더 본다. `velocity 가 비어 나간 전달` 이 0 이어야 한다(비면 시뮬레이터가 메시지를 통째로 버린다 — 루트 CLAUDE.md 의 `velocity` 항목). `bridge 가 버린 원본(길이 · NaN)` 은 보통 0 이고, 0 이 아니면 servo 내부 상태가 깨진 것이다(bridge 와 기록 노드는 같은 조건으로 버린다). [3] 의 `기록 안 된 기록 대상 원본` 이 0 이면 탭이 bridge 와 같은 메시지를 모두 받은 것이다. 기록 노드는 bridge 를 거치지 않으므로 bridge 지연은 기록에 들어가지 않는다 — §5 의 예상 이동이 0 근처인 이유다.

**조작감 (Isaac 만).** teleop 이 servo 를 자동 시작하므로 **터미널 T 의 teleop 을 끄고** 잰다. 래칫 수정 뒤 기준값(입력 1.0 · 0.5 · 0.25 에서 130 · 63 · 28 mm/s, [servo_vs_planned_motion.md](../teleop/servo_vs_planned_motion.md) §4)과 견준다.

```bash
for v in 1.0 0.5 0.25; do
    ./scripts/isaac/is_servo_push.py --label "relay_$v" --input "$v" --seconds 1.5
done
```

속도가 기준과 비슷하고 입력에 비례하면 relay 가 조작감을 바꾸지 않은 것이다. 펑션베이는 기록 노드가 명령 경로에 없어 이 시험을 하지 않는다.

### 3.2 servo 원본의 성질 (1-2)

teleop 을 띄운 채 같은 측정에서 **키를 3 초 누르고 떼고 5 초 쉬기**를 세 번 한다.

```bash
./scripts/servo_setpoints_probe.py --backend <백엔드> --seconds 40 --csv "$P1A_ROOT/live_idle.csv"
```

[1] 에서 기록한다.

1. **stamp · `time_from_start` (Isaac).** `header.stamp == 0` 비율 — 0 이면 기록 노드가 수신 timestamp 를 기준으로 쓴다(초안 §2.3.3 의 어느 갈래를 탔는지 남긴다). `time_from_start` 가 `publish_period`(34 ms)와 같은지. 펑션베이는 `Float64MultiArray — stamp · time_from_start 없음` 이 정상이다(목표 timestamp = 수신 timestamp, 초안 §2.3.1).
2. **주기.** `간격(벽시계)` 의 중앙값이 servo 주기다. Isaac 은 sim 시계가 약 0.94배속이라 [3] 의 `기록 간격(목표 timestamp)` 이 조금 짧게 나올 수 있다.
3. **발행 구간 수.** 세 번 눌렀으면 구간이 **세 개**여야 servo 가 무입력에서 발행을 멈춘 것이다. **하나로 이어지면** 쉬는 동안에도 발행이 계속된 것이고, export 의 공백 분할이 서지 않아 servo 활성 구간 전체가 연산 하나가 된다(초안 §2.4 규칙 2). 2026-12-11 Isaac 첫 회차가 그랬다 — `teleop_keyboard` 가 twist 를 벽시계로 찍어 sim 시계 servo 에서 명령이 낡지 않았다(지금은 프로파일 `use_sim_time` 을 따른다).
4. **WSL 정지로 갈린 구간.** 이 개발 환경은 한때 약 34 초마다 시스템 전체가 약 1 초 멈췄다. 누르는 도중에 정지가 오면 한 번 누른 것이 두 구간으로 갈린다. 구간 수가 누른 횟수보다 많으면 늘어난 구간의 경계 공백이 약 1 초인지 본다 — 그렇다면 servo 문제가 아니다. export 에서도 연산이 둘로 나뉘지만(공백 임계가 간격 중앙값 × 2) 그동안 팔도 명령을 못 받으므로 레이블이 실제와 어긋나지는 않는다.

### 3.3 혼입과 시계 (1-3)

측정을 걸어 둔 채, teleop 이 쉬는 동안 **servo 가 아닌 발행자**로 하류 토픽에 명령을 보낸다. 3.2 에서 무입력 발행이 멈추는 것을 확인한 뒤에 한다 — 아니면 그 명령과 servo 가 같은 팔을 두고 싸운다.

**Isaac** — 지금 자세를 JTC 에 하나 보낸다(팔은 움직이지 않는다).

```bash
./scripts/servo_setpoints_probe.py --backend panda_isaac --seconds 30 &
sleep 3
# 지금 팔 자세를 관절 이름으로 골라 panda_joint1~7 순서로 낸다 (손가락 관절이 섞여 있어 순서로 자르지 않는다)
Q=$(timeout 10 python3 - <<'PY'
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node('p1a_pose'); got = []
n.create_subscription(JointState, '/joint_states', got.append, 10)
while not got:
    rclpy.spin_once(n, timeout_sec=1.0)
q = dict(zip(got[0].name, got[0].position))
print([q[f'panda_joint{i}'] for i in range(1, 8)])
PY
)
ros2 topic pub --once /panda_arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
    "{joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
      points: [{positions: $Q, time_from_start: {sec: 1}}]}"
# 그다음 teleop 키를 몇 번 눌렀다 뗀다
wait
```

**펑션베이** — `fb_ready.py` 가 그 역할에 맞다(50 Hz 로 보간한 `JointState` 를 `velocity` 0 으로 채워 보내고 중력 보상도 더한다).

```bash
./scripts/servo_setpoints_probe.py --backend panda_functionbay --seconds 40 &
sleep 3
./scripts/functionbay/fb_ready.py        # 그리퍼를 열고 5 초에 걸쳐 ready 로
# 그다음 teleop 키를 몇 번 눌렀다 뗀다
wait
```

합격은 [2] 의 `servo 가 아닌 … 입력` 이 1 이상(보낸 명령이 보였다)이면서 [3] 의 `혼입` 이 0 이고 종료 코드가 0 인 것이다. 재생 GUI(`measured`) · `target_joint_cmds_executor` · 트윈 연산도 같은 하류 토픽에 쓴다 — 3.4 에서 적재한 에피소드가 생긴 뒤 재생 GUI 를 `measured` 로 돌리며 같은 측정을 하면 실제 소비자로도 확인된다.

[3] 의 `목표 timestamp − 원본 수신 timestamp` 는 Isaac 이면 `time_from_start`(34 ms) 근처(sim 시계 tick 16.7 ms 단위로 흔들린다), 펑션베이면 **0 근처**(DDS 전달 순서만큼 ± 수 ms)여야 한다. **음수이거나 수 초 이상 어긋나면** 기록 노드가 다른 시계로 찍고 있는 것이고, 그 기록은 에피소드 창 밖으로 떨어져 적재에서 전부 조용히 빠진다(펑션베이 스택은 `use_sim_time` 을 켜지 않으므로 누가 켰는지 본다). 이 값이 선택지 C 에서 DB 에 남지 않는 "수신과 목표의 차이"를 대신 잰 것이다(초안 §2.3.2).

### 3.4 경계와 적재 (1-4)

수집 계층과 rosbag 을 띄운다(터미널 M; 펑션베이는 터미널 3 의 트윈을 먼저 띄운다).

```bash
rdfpctl collect start <panda_isaac|panda_functionbay> --data-root "$P1A_ROOT"
```

펑션베이는 사전 점검 출력에서 두 줄을 본다. ⑦ `servo 설정값 기록 노드` 가 **구독 중**이어야 한다 — 경고가 나오면 멈추고 §2.3 으로 돌아간다(이대로 모으면 teleop 에피소드에 설정값이 하나도 없다). ② `/joint_states` stamp 가 벽시계여야 한다(체크리스트 C-4) — 기록 노드도 벽시계로 찍으므로 두 축이 같아야 에피소드 창이 맞는다.

**teleop 은 수집 계층이 뜬 뒤에 (다시) 띄운다.** `teleop_keyboard` 는 기동할 때 `session_control` 서비스를 한 번만 찾고, 없으면 세션 · 에피소드 키를 끈 채 돈다(`'<' ignored: session_control not available`).

teleop 에서 `<` 로 세션을 열고, 다음 세 종류의 에피소드를 각각 두세 번 모은다. 경계 사례는 키를 누른 채 에피소드를 열고 닫아야 하는데, 터미널에서는 다른 키를 누르는 순간 누르던 키의 반복이 끊기므로 **다른 터미널에서 서비스로** 열고 닫는다.

| 종류 | 방법 | 보는 것 |
|---|---|---|
| 보통 | `[` → 이동 키 몇 번 → `S` | 기본 경로 |
| 시작 경계 | 이동 키를 **누른 채** 다른 터미널에서 `ros2 service call /session_control/start_episode std_srvs/srv/Trigger` → 계속 움직이다 `S` | 첫 설정값 지연 ≤ servo 주기 |
| 종료 경계 | `[` → 이동 키를 **누른 채** 다른 터미널에서 아래 `stop_episode` 호출 | 종료 뒤 설정값이 이 에피소드에 안 들어간다 |

```bash
ros2 service call /session_control/stop_episode rdfp_msgs/srv/StopEpisode \
    "{outcome: '', metadata: '{\"demonstration_source\": \"teleop_keyboard\"}'}"
```

서비스로 닫은 에피소드는 teleop 이 출처를 싣지 못하므로 위처럼 직접 넣는다. 안 넣으면 export 에서 `--demonstration-source unknown` 을 함께 줘야 한다. 펑션베이는 **에피소드 안에서 `fb_ready.py` 도 트윈 연산도 쓰지 않는다** — `fb_ready` 는 R1 을 남기지 않아 레이블에 없는 움직임이 되고, 트윈 연산은 teleop 과 섞여 `mixed_command_sources` 로 빠진다.

모은 뒤 `>` 로 세션을 닫고 터미널 M 의 수집을 Ctrl-C 로 끝낸다. 그다음 적재하고 점검한다.

```bash
export CFG="$P1A_ROOT/dataset.yaml"
rdfpctl bag topics --rosbag-dir "$P1A_ROOT/rosbag"   # /servo_setpoints 가 있고 건수가 0 이 아닌가
rdfpctl import --config "$CFG"
rdfpctl db episodes --config "$CFG"
./scripts/check_servo_labels.py --config "$CFG" --episodes <id 목록>
```

[A] 에서 에피소드마다 `창 밖` 이 0 인지, 시작 경계 회차의 `첫 설정값 시작 +…` 가 servo 주기(약 0.034 s) 이하인지 본다(펑션베이는 목표 timestamp가 수신 timestamp라 Isaac 보다 `time_from_start` 만큼 앞당겨진 값이 나온다). 보통 회차는 사람이 늦게 누른 만큼 길어지므로 판정하지 않는다. 종료 경계 회차는 `마지막 설정값 종료 −…` 가 0 근처면 된다 — 종료 뒤 설정값은 어느 창에도 속하지 않아 적재되지 않는다(초안 §2.3.4). 레코더가 하나면 `--camera-topic` 은 주지 않아도 된다.

### 3.5 유휴 드리프트 (1-5, P5)

teleop 수집에서는 servo 가 에피소드 내내 켜져 있다. 쉬는 동안 servo 가 발행하면 팔이 흐르고, 그 움직임이 `/servo_setpoints` 에 **사람이 한 적 없는 연산**으로 기록된다([servo_vs_planned_motion.md](../teleop/servo_vs_planned_motion.md) §6 의 옛 실측). 3.2 가 "키를 뗀 뒤 발행이 멈추는가"를 본다면, 여기서는 **오래 쉬어도 그대로인가 · 팔이 실제로 서 있는가 · 기록이 남지 않는가**를 본다. 측정 스크립트(`IDLE` = `./scripts/isaac/is_servo_idle.py` 또는 `./scripts/functionbay/fb_servo_idle.py`)는 두 백엔드에서 인자 · 출력 · 판정이 같고 토픽만 다르다.

| 경우 | 상황 | 명령 |
|---|---|---|
| A | `start_servo` 만, 입력 0 건 | `$IDLE --seconds 30` |
| B | 0 twist 한 번 뒤 무입력 | `$IDLE --prime --seconds 30` |
| C | +z 로 1 초 민 뒤 0 한 번 (키를 눌렀다 뗀 것) | `$IDLE --prime 0.3 --seconds 30` |
| D | teleop 을 띄운 채 키를 눌렀다 떼고 쉰다 | `$IDLE --observe-only --seconds 60` |
| E | D 와 같고, 물체를 쥐고 조금 들어 올린 채 | `$IDLE --observe-only --settle 2 --seconds 60` |

3.4 의 수집을 끝낸 뒤(세션을 닫고 수집 계층을 내린 뒤) 한다 — 측정 스크립트가 servo 를 켜고 끄므로 에피소드 중에 하지 않는다.

**A~C 의 준비.** `ready` 에 간 뒤(Isaac 은 teleop `/`, 펑션베이는 `fb_ready.py` 뒤 몇 초 기다려 그 명령이 건수에 안 들어가게) **터미널 T 의 teleop 을 끈다**. 켜 두면 twist 토픽에 발행자가 있어 "입력 0 건" 조건이 깨지고, 측정 끝의 `stop_servo` 가 teleop 의 servo 를 끈다. 각 측정은 마지막에 `stop_servo` 를 부르고 5 초를 더 세므로, 그 구간의 관절 변화가 **시뮬레이터 정지 잡음의 기준선**이다.

**D · E.** A~C 가 끝나면 servo 는 `stop_servo` 된 채다. teleop 을 다시 띄우면 자동 시작이 servo 를 깨운다. 이동 키를 한 번 눌렀다 뗀 직후 측정을 건다. 측정 중에는 키를 누르지 않는다. 처짐 되읽기가 부하에서 크므로 **부하가 걸린 E 가 가장 나쁜 경우**다 — 펑션베이 servo 는 Isaac(명령 위치를 본다)과 달리 관측 `/joint_states` 를 보므로 더 그렇다. `--settle 2` 는 쥔 직후의 정착을 세지 않으려는 것이다.

- Isaac E — 블록을 쥐고 2~3 cm 들어 올린다(teleop 그리퍼 키 또는 트윈 `pick`).
- 펑션베이 E — **고정물(`peg_tray` · `peg_hole`)에 꽂힌 peg 를 쥐고 1 cm 만** 들어 올린다(`fb_grasp_hold.py 0.010 110` 도 된다). peg 아래쪽이 보어 안에 남아야 한다 — 고정물 밖으로 꺼내 놓으면 안 된다(루트 CLAUDE.md 의 `r2` 접촉 항목). 측정 뒤에는 그대로 내려 꽂고 그리퍼를 연다. 빈손 `close` 로 대신하지 않는다 — 부하가 없어 E 의 뜻이 사라진다.

**판정.** 각 경우 출력 끝의 `판정:` 줄을 본다.

1. **servo 출력 · 기록이 0 건**이어야 한다. 0 이 아니면 쉬는 동안에도 발행한다 — 3.2 의 발행 구간도 하나로 이어졌을 것이고, export 의 공백 분할이 서지 않는다.
2. **최대 관절 변화 ≤ 0.5 mrad.** 넘으면 같은 회차의 `stop_servo 뒤` 값과 견준다. 그쪽도 비슷하면 servo 가 아니라 시뮬레이터(접촉 · 물리)의 움직임이다. 출력의 `마지막 관절 명령 − 관측`(처짐)은 참고값이다.
3. **관절 명령 건수**는 판정하지 않는다. D · E 에서 servo 가 아닌 발행자가 없으면 servo 출력과 같아야 한다.

위반이 나오면 초안 §4.6(P5)에 값과 함께(펑션베이는 씬 · 보상 상태도) 적는다. 대응 후보는 teleop 이 유휴 시 `stop_servo` 를 부르는 것이다.

## 4. 2단계 — 레이블 재구성

### 4.1 경유점 (2-1)

3.4 의 같은 명령 출력의 [B] 를 본다. 각 설정값의 목표 timestamp에서 `PlanLabel.at()` 이 그 관절값을 1e-9 rad 안에서 돌려주면 합격이다. 함께 찍히는 `export 레이블: 연산 twin 0 · servo N, 출처 간 겹침 0` 이 teleop 에피소드로서 정상인 모습이다 — `N` 이 누른 횟수보다 크면 3.2 의 4번(WSL 정지)부터 의심한다.

### 4.2 두 형식 (2-2)

같은 에피소드를 두 형식으로 내보낸다. R1 이 없는 에피소드라 관절 순서는 둘 다 `/servo_setpoints` 에서 자동으로 추론된다(`--arm-joints` 를 주지 않는다). 펑션베이는 그 이름이 프로파일 `arm_command.joint_names` 에서 왔다.

```bash
rdfpctl export --config "$CFG" --episodes <id 목록> --demonstration-source teleop_keyboard \
    --out "$P1A_ROOT/export_npz"
rdfpctl export --config "$CFG" --episodes <id 목록> --demonstration-source teleop_keyboard \
    --format lerobot_v3 --fps 10 --out "$P1A_ROOT/export_lerobot"
```

먼저 `episodes.jsonl`(NPZ)과 `manifest.json`(LeRobot)에서 에피소드가 제외되지 않았는지 본다. 제외됐다면 사유가 남는다 — `no_usable_operation` 이면 설정값이 적재되지 않은 것이다. 그다음 대조한다. NPZ 는 ROS 파이썬으로, LeRobot 은 pyarrow 가 있는 LeRobot 파이썬으로 돌린다.

```bash
./scripts/check_servo_labels.py --config "$CFG" --episodes <id 목록> --npz "$P1A_ROOT/export_npz"
PYTHONPATH="$PWD/src/rdfp:$PYTHONPATH" "$RDFP_LEROBOT_PYTHON" scripts/check_servo_labels.py \
    --config "$CFG" --episodes <id 목록> --lerobot "$P1A_ROOT/export_lerobot"
```

[C] 는 NPZ 의 action 을 그 평가 timestamp(`τ_j = t_i + Δ + j·T_a`)에서, LeRobot 의 action 을 격자 timestamp(`t_i = origin + i/fps`)에서 export 와 같은 레이블 함수로 다시 평가해 견준다. 두 형식이 같은 함수와 1e-5 rad(float32) 안에서 일치하면, 평가 timestamp가 겹치는 지점에서 두 형식도 서로 일치한다. 관절 순서는 NPZ `metadata.json` 의 `spec.arm_joints` 와 LeRobot `manifest.json` 의 `arm_joints` 를 각각 설정값 순서와 견준다.

### 4.3 트윈 전용 회귀 (2-3)

백엔드와 무관한 코드 경로라 한 번이면 된다(2026-12-11 Isaac 에서 통과). P1b 이전에 만든 트윈 전용 export 가 있으면 같은 에피소드를 지금 코드로 다시 내보내 값이 같은지 본다. 예: `/data/rdfp/datasets/v1_lerobot`(트윈 47 에피소드, LeRobot v3, 10 fps).

```bash
OLD=/data/rdfp/datasets/v1_lerobot
CFG_OLD=<그 export 에 쓴 dataset_config>
IDS=$(python3 -c "import json; print(','.join(str(e['source_episode_id']) for e in json.load(open('$OLD/manifest.json'))['episodes']))")
rdfpctl export --config "$CFG_OLD" --episodes "$IDS" --format lerobot_v3 --fps 10 \
    --out "$P1A_ROOT/regress_lerobot"
```

`--demonstration-source` 를 주지 않는다 — 옛 export 와 같은 선택이어야 한다. 그다음 두 산출물의 action · state 를 비교한다.

```bash
"$RDFP_LEROBOT_PYTHON" - "$OLD" "$P1A_ROOT/regress_lerobot" <<'EOF'
import glob, sys
import numpy as np, pandas as pd, pyarrow.parquet as pq
def load(root):
    files = sorted(glob.glob(f'{root}/dataset/data/**/*.parquet', recursive=True))
    t = pd.concat([pq.read_table(f, columns=['index', 'action', 'observation.state']).to_pandas()
                   for f in files]).sort_values('index')
    return np.stack(t['action']), np.stack(t['observation.state'])
(a0, s0), (a1, s1) = load(sys.argv[1]), load(sys.argv[2])
print('rows', len(a0), len(a1))
if a0.shape == a1.shape:
    print('action max diff', np.abs(a0 - a1).max(), ' state max diff', np.abs(s0 - s1).max())
EOF
```

행 수가 같고 차이가 0 이면 합격이다. 행 수가 다르면 두 `manifest.json` 의 `excluded` 와 에피소드별 `frames` 를 먼저 견준다 — export 품질 검사가 바뀌었을 수 있다(P1b 의 회귀가 아닐 수 있으므로 원인을 가린다).

## 5. 3단계 — L3 교차 비교

3.4 · 4.2 의 `check_servo_labels.py` 출력의 [D] 를 본다. servo 연산 구간 안의 `/target_joint_cmds` 를 레이블과 견주고, 차이의 중앙값을 가장 줄이는 시간 이동을 찾는다.

```text
  [D] L3 389건: 차이 median 2.454 p95 5.265 max 5.656 mrad; 중앙값을 가장 줄이는 이동 +42 ms → median 0.069 p95 2.026 max 2.928 mrad
```

이동 `s` 는 `L3(t) ≈ 레이블(t − s)` 의 `s` 다 — 양수면 L3 가 레이블보다 늦다.

**Isaac.** L3 는 JTC **입력**이 아니라 **출력**이다 — `target_joint_cmds_publisher` 의 입력이 프로파일 `ros2_control.joint_commands_topic`(`/isaac/arm_command`, JTC 가 100 Hz 로 보간해 내는 명령)이고 받은 timestamp로 stamp 한다. JTC 는 단일점 궤적을 `time_from_start` 에 걸쳐 따라가므로 출력이 설정값에 닿는 것은 목표 timestamp 무렵이고, 거기에 제어 주기 · 토픽 전달 · sim 시계 tick 이 더해져 **L3 가 수십 ms 늦는 것**이 예상이다. 이 차이에는 JTC 보간과 L3 의 수신 지연이 함께 들어 있으므로, 이동 뒤 남는 작은 차이를 보간 효과만으로 해석하지 않는다.

**펑션베이.** L3 는 `target_joint_cmds_publisher` 가 `/input/panda_joint`(bridge 출력)를 받은 timestamp로 stamp 하고, 레이블은 기록 노드가 bridge 의 **입력**을 받은 timestamp에 같은 값을 둔다. bridge 는 값을 그대로 옮기고 시간차는 bridge 한 단계뿐이라 **이동 0 근처에서 차이가 거의 0** 이 예상이다(탐색 간격이 2 ms 라 보통 0 ms 나 −2 ms). 벤더 중력 보상은 솔버 안에서 일어나므로 이 비교에 나타나지 않는다 — 그 효과는 관측(`/joint_states` 가 명령에 붙는가)에서 보인다.

예상과 다르면 다음 순서로 본다.

1. **이동은 예상대로인데 이동 뒤 차이가 0 에 가깝지 않다** — L3 와 레이블이 다른 명령을 보고 있다. 같은 구간에 servo 가 아닌 하류 입력(3.3 — Isaac 의 JTC 직접 명령, 펑션베이의 `fb_ready` · 트윈 연산)이 있었는지 본다. 펑션베이에서 이동과 무관하게 일정한 차이가 남으면 bridge 가 값을 바꾸고 있는지(누가 보상을 넣었는지) 본다.
2. **이동이 음수(Isaac)이거나 범위 끝(±100 ms)에 붙는다** — 시계가 다르다. 3.3 의 `목표 − 원본 수신` 을 다시 본다.

## 6. 결과

두 백엔드 모두 통과했다. 원자료는 검증 뒤 지웠다. 무입력 발행이 멈추지 않거나 3.5 에서 위반이 나오면 초안 §4.6(P5)과 §2.4 규칙 2 의 가정을 함께 고친다.

### 6.1 Isaac — 2026-12-11

headless 로 스크립트가 servo 에 twist 를 넣고(30 Hz, 크기 0.3) 세션 · 에피소드를 서비스로 열고 닫았다(보통 · 시작 경계 · 종료 경계 각 2회). 2회차에 실제 `teleop_keyboard` 로 다시 확인했다.

| 항목 | 값 |
|---|---|
| relay 지연 (중앙 / p95 / max), 누락 | 0.26 / 1.56 / 6.45 ms, 0 |
| 조작감 (1.0 · 0.5 · 0.25 → mm/s) | 115 · 60 · 29 (기준 130 · 63 · 28) — 1.0 만 −12 %, 회차 흔들림 6 % · sim 배속 0.891 탓으로 본다. 비례 유지 |
| servo stamp 0 비율 / `time_from_start` | 전부 0 / 34.0 ms — 수신 timestamp 갈래 |
| 무입력 시 발행 중단 | 첫 회차 ❌(twist 벽시계 stamp) → `teleop_keyboard` 가 `use_sim_time` 을 따르게 고친 뒤 누름 3 = 구간 3 |
| 혼입 / 목표 − 원본 수신 | 0 / 34.00 ms (17.33 ~ 50.67, sim tick 단위) |
| 유휴 드리프트 A~E | 모두 출력 0 · 기록 0 · 0.00 mrad (E 는 트윈 `pick` 으로 블록을 10 cm 든 채) |
| [A] 창 밖 | 0 (6/6) |
| [B] 최대 차이 | 1.8e-15 rad — 처음엔 3/6 실패(sim 60 Hz tick 에 목표 timestamp 중복). export 가 같은 timestamp 의 마지막 값만 쓰도록 고쳤다 |
| [C] NPZ · LeRobot | 1.19e-7 · 1.19e-7 rad, 관절 순서 일치 (6/6) |
| 트윈 전용 회귀 | `v1_lerobot` 47 에피소드 13,695 행 비트 단위 동일 |
| [D] 최적 이동 / 이동 뒤 차이 | +40 ~ +58 ms / 중앙 0.07 ~ 0.31 mrad |

### 6.2 펑션베이 `t1` — 2026-12-12 (P2 재확인의 비교 기준)

`teleop_keyboard` 를 pty 에 띄워 키를 넣었다(누르는 동안 30 Hz). 보통 · 시작 경계 · 종료 경계 각 2회.

| 항목 | 값 |
|---|---|
| 빌드 · 씬 · 중력 보상 | `MMR-Build_261209` · `t1` · 우리 (P2 반영 전) |
| bridge 지연 (중앙 / p95 / max) | 0.27 / 0.52 / 0.89 ms |
| 전달 안 된 원본 / velocity 빈 전달 / bridge 가 버린 원본 | 0 / 0 / 0 |
| servo 주기 | 34.0 ms |
| 무입력 시 발행 중단 (구간 / 누름) | 3 / 3, WSL 정지로 늘어난 구간 0 |
| 혼입 / 기록 안 된 기록 대상 원본 | 0 / 0 (`fb_ready` 의 하류 입력 450건) |
| 목표 − 원본 수신 (median / 범위) | −0.03 ms / −0.30 ~ +0.40 ms |
| 수집 전 점검 ⑦ · ② | 구독 중 · 벽시계 축 |
| 유휴 드리프트 A~E | 모두 출력 0 · 기록 0 — 0.00 · 0.02 · 0.13 · 0.00 · 0.00 mrad (E 는 꽂힌 peg 를 10 mm 든 채, \|effort\| 13.7 N·m) |
| [A] 창 밖 / 시작 경계 첫 설정값 지연 | 0 (6/6) / 10 · 12 ms |
| [B] 최대 차이, 연산 수 | 1.1e-16 rad, 연산 수 = 누른 횟수 |
| [C] NPZ · LeRobot | 1.19e-7 · 1.18e-7 rad, 관절 순서 일치 |
| [D] 최적 이동 / 이동 뒤 차이 | 0 ms (6/6) / 중앙 0.024 ~ 0.046 mrad |
