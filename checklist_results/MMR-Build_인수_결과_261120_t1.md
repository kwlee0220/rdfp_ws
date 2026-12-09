# MMR-Build_261120 인수 결과 — `t1` (Crisp)

| 항목 | 값 |
|---|---|
| 일시 | 2026-12-07 |
| 빌드 | `D:\MMR-Build_261120` — 실행 파일 `sim\build_1120\MetaMotionRobot.exe`, DB `MMR_Database` |
| 이름 | **Crisp-261120** |
| 씬 | `t1` 만 (`SolverConfig.json` `MsFile` = `t1_ms.json`) |
| 솔버 | `solver\Crisp\CrispSolver.exe` — **새 실행 파일**(11-20, `crisp-x86-64-v3.dll` 동봉). json 씬(`t1_ms.json`)을 읽는다 — 261125 에서 막혔던 지점이 풀렸다 |
| 기동 | 솔버 → 시뮬레이터(`-Scene LAB_ETRI -Model t1_ms -Role Host`, PowerShell `Start-Process`) → `/scene/start`. `FB_BUILD_DIR='D:\MMR-Build_261120' ./scripts/functionbay/fb_sim_restart.sh t1` (§2.4) |
| 연동 | 관절 토픽이 합본이라 **`fb_topic_adapter`** 가 `/output/*` · `/input/*` 로 나눈다(§2.2). 스택 없이 `fb_*` 를 돌릴 때는 어댑터를 따로 띄운다 |
| 중력 보상 주체 | **우리** (`sim_scenes.t1.motion.gravity_compensation`, `kp` 20000) |
| 시작 차트 | 우리 `rdfp_ready_t1` (`<Joint Name>` 형식) |
| 보고 주기 설정 | 관절 50 Hz · 카메라 10 Hz (`t1_ms.json`) |
| 인터페이스 timestep | **A · B 는 0.2**(배포값 · 261002 와 같다), **C 부터 0.02** — 지금 설정은 **0.02** (§3.2.1) |
| 대조 대상 | [MMR-Build_인수_결과_261002_t1.md](MMR-Build_인수_결과_261002_t1.md) (12-04) |
| 원자료 | `misc/fb_build_261120/` · stamp 원자료 `misc/fb_stamp/t1_20261207.json` · 솔버 콘솔 `D:\MMR-Build_261120\crisp_t1_solver.log`(첫 기동) · `solver_t1.log`(`fb_sim_restart.sh`) |
| 판정 | **A · B · C 완료. timestep 0.02 · 어댑터 · 그리퍼 이름 바로잡기 조건에서 수집 가능.** 단 주기적 정지(A-17)가 회귀해 수용 기준 불합격 |

## 1. 결론

- **수집은 된다** — timestep 0.02 · `fb_topic_adapter`(그리퍼 이름 바로잡기 포함) 조건에서 명령 · 관측 · 영상이 한 시간축(벽시계)에 모이고(C-4 · C-10), 정착 · 처짐 · 한계 · 파지 · peg-in-hole 이 261002 와 같다.
- **벤더 쪽 문제가 셋이다.**
  1. **A-17 주기적 정지 회귀** — 261002 에서 0회였던 것이 180 s 에 5회 · 3 s 급(8.7 %)으로 돌아왔다. timestep 과 무관하다. 영상에 3 s 공백이 생긴다.
  2. **그리퍼 오른쪽 세 관절의 이름표 어긋남**(§2.3) — 우리 어댑터가 바로잡는다. [요청 B-15](../docs/backends/functionbay/펑션베이_요청_목록.md#b-15).
  3. **timestep 0.2 에서 관절 상태가 5 Hz 계단**(§3.2.1) — 0.02 로 바꿔 쓴다. 0.02 가 안전한지 모른다. [요청 B-16](../docs/backends/functionbay/펑션베이_요청_목록.md#b-16).
- **연동 방식이 바뀌었다** — 관절 토픽이 합본(`/out_/joint_states` · `/in_/joint_command`)이 되어 어댑터를 새로 만들었다(§2.2).
- **우리 쪽 문제 둘을 인수 중에 고쳤다** — 레코더 QoS 기동 경합(C-10), B-16 되꽂기의 파지 오프셋 미보정(§2.4).

### 1.1 직전(261002 t1)과 달라진 것

| 판정 | 항목 | 261120 | 261002 | 수집에 미치는 영향 |
|---|---|---|---|---|
| **회귀 (벤더)** | A-17 주기적 정지 | **5회 · 2.8~3.3 s · 약 35 s 주기 · 8.7 %** | 0회 | 영상 · 관절이 3 s 씩 끊긴다(C-10 에서 0.5 s 넘는 영상 공백 2회). 260929(5회 · 1.6 s · 4.4 %)보다 나쁘다 |
| **결함 (벤더)** | 그리퍼 오른쪽 세 관절 이름 | 시뮬레이터가 이름을 **잘못 붙인다** (보고 · 명령 모두) | (분리 토픽이라 이름을 안 썼다) | 이름대로 닫으면 오른쪽 손가락이 안 닫히고 effort ±145 포화. **어댑터가 바로잡는다**(§2.3) |
| **변경 (벤더)** | 인터페이스 timestep 0.2 의 동작 | 관절 상태가 **약 200 ms 마다 한 번** 바뀐다 — 50 Hz 보고 안에서 5 Hz 계단 | 같은 0.2 에서 매끄러웠다 | 0.2 면 dead time 324 ms 로 원격 조작 · servo 가 끊긴다. **0.02 로 바꿔 쓴다**(dead 53 · τ 89 ms) |
| **변경 (연동)** | 관절 토픽 | `/out_/joint_states` · `/in_/joint_command` **합본 13관절** (이름 대응, 일부 관절만 보내도 나머지 유지) | `/output/*` · `/input/*` 분리 | **`fb_topic_adapter` 로 연결**(§2.2) |
| 변경 | 씬 형식 | `ModelSystem/t1_ms.json` 하나 | vm.xml 여러 개 | 우리 도구(`sim_db` · `chart_wait` · `fb_gains` · `fb_sim_restart`)를 json 에 맞췄다(§2.4) |
| 변경 (0.02) | C-8 servo 변위 | +z 0.5 × 1 s 에 **+70.4 mm** (옆 0.54) | +47.3 mm (옆 0.3) | 같은 지령에 1.5배 간다 — 응답이 빨라진 결과. 원격 조작 `linear_step` 체감이 달라진다 |
| 변경 (0.02) | B-7 팔 τ | 88.8 ms | 202.0 ms | 261002 보다 빠르다 |
| 미확인 | 솔버 시간 | 솔버 콘솔이 `solver time = unity time / 2` 로 찍는다 | — | τ 가 오히려 빨라 "물리가 절반 속도"로는 안 읽힌다. B-16 에 질문으로 실었다 |
| 환경 | A-4 카메라 | 9.61 Hz · stamp 간격 중앙 **104.06 ms** | 8.72 Hz · 116.7 ms | 100 ms + 4.2 ms — 화면 주사율 240 Hz 의 1틱(261002 §3.4 와 같은 규칙, 요청 B-10) |
| 변경 | A-15 `/clock` | 72.00 Hz | 60.00 Hz | 없다 |
| 변경 | A-16 물체 TF | 28.0 Hz | 20.6 Hz | 260929(28.6 Hz)와 같은 대역 |
| 변경 | A-5 손끝 | `/out_/endeffector` (`PoseStamped`) + `/out_/ft_state` (`WrenchStamped`) 신설, 10 Hz | `/output/endeffector` 50 Hz | 우리는 쓰지 않는다 |

나머지 항목(게인 · 처짐 · 가동범위 · 한계 강제 · 그리퍼 개폐 · 파지 · 말림 · peg-in-hole · 스택 통합)은 261002 와 같다.

## 2. 빌드 간 차이와 우리 쪽 변경

### 2.1 형식

씬 설정이 `ModelSystem/<씬>_ms.json` 하나로 바뀌었다(`VariableModel/` 이 없다 — **시뮬레이터가 실행 중에 빈 `VariableModel/` · `BlockParameter/` · `SimulationConfig/` 폴더를 만든다**). 게인은 `Force` 의 `JointDriver` 블록이 모델 id(`Kp20000` · `Kp200`)를 고르고 값은 `ConstantModel/controls/joint_parameters_01.json` 에 있다. 차트는 `<Joint Name="…">` 형식이다(261125 와 같다). 261125 와의 차이: `t1_ms.json` 에서 `Charuco_1` · `kin_robotiq_arg85_1` 블록이 없고 `end_effector.rotation: rpy` 가 더해졌다. 벤더 차트 `panda_peginhole_file.xml` 은 261125 와 바이트 동일.

### 2.2 합본 관절 토픽과 어댑터

시뮬레이터가 팔 7 · 그리퍼 6 관절을 **한 메시지**로 낸다(`/out_/joint_states`, `JointState`, position · velocity · effort 채움). 명령도 하나다(`/in_/joint_command`, `JointState`) — **이름으로 대응**하므로 일부 관절만 보내도 되고 나머지는 자리를 지킨다. 단위는 라디안.

우리 스택은 분리 토픽(`/output/panda_joint` · `/output/gripper_joint` · `/input/panda_joint` · `/input/gripper_joint` — 그리퍼 명령은 `Float64MultiArray`)을 전제하므로 **`fb_topic_adapter`** 가 그 사이를 잇는다. 프로파일 `simulator.native` 가 있으면 `panda_functionbay.launch.py` 가 게이트보다 먼저 띄운다.

- 상태: 합본을 팔 · 그리퍼로 나눠 header 를 그대로 옮긴다 — stamp 항목은 영향이 없고 수신 시각에 중계 한 단계가 더해진다.
- 명령: 팔(`JointState`) · 그리퍼(`Float64MultiArray`)를 합본 하나로 합치고 velocity · effort 를 0 으로 채운다. **이름 없는 팔 명령**(위치 7개)은 팔 관절 순서로 이름을 채운다 — 옛 시뮬레이터가 받던 형태이고 B-1(`fb_raw`)이 쓴다. 처음에는 버려서 B-1 이 0/7 이었다.

### 2.3 그리퍼 이름 어긋남 (벤더 결함 — 요청 B-15)

솔버는 그리퍼 6칸을 **URDF 순서**(`finger, left_inner_knuckle, left_inner_finger, right_inner_knuckle, right_inner_finger, right_outer_knuckle` — 벤더 메모 `SignalChart/panda_robotiq_조인트이름순서.txt` 와 같다)로 쓰는데, 시뮬레이터는 오른쪽 세 칸에 `right_outer_knuckle, right_inner_knuckle, right_inner_finger` 로 이름을 단다. 같은 어긋남이 보고와 명령 양쪽에 걸린다.

| 시험 (빈손, 2026-12-07) | right_outer_knuckle | right_inner_knuckle | right_inner_finger |
|---|---|---|---|
| 이름대로 닫기 (−0.725 · −0.725 · +0.725) | −0.556 (eff −33.7) | **0.000 (eff −145.0)** | **0.000 (eff +145.0)** |
| 칸 순서로 닫기 (−0.725 · +0.725 · −0.725) | −0.725 (eff 0.000) | +0.725 (eff 0.000) | −0.725 (eff 0.004) |

(값은 시뮬레이터가 붙인 이름 아래 보고된 것이다.) ±145 = Kp 200 × 0.725 — 두 관절이 반대 방향으로 지령되어 URDF 한계에 막혔다. 씬 json 의 `Joints_1.Target.joints` 순서를 URDF 순서로 바꾸고 앱을 다시 띄워도 **이름표는 바뀌지 않았다**(되돌렸다). 그래서 어댑터의 `label_map`(시뮬레이터 이름 → 실제 관절)으로 보고 · 명령 양쪽을 바로잡는다:

```
right_outer_knuckle_joint=right_inner_knuckle_joint
right_inner_knuckle_joint=right_inner_finger_joint
right_inner_finger_joint=right_outer_knuckle_joint
```

⚠ **벤더가 고친 빌드에 `label_map` 을 남기면 정상 이름을 다시 뒤섞어 같은 증상이 거꾸로 난다.** 새 빌드는 `label_map` 을 지우고 B-12 를 먼저 본다(§5).

### 2.4 우리 쪽에서 고친 것

**시뮬레이터 · 솔버 설정** (원본: `MMR_Database/rdfp_backup_20261207/`):

- `sim/build_1120/database_config.txt` → `D:\MMR-Build_261120\MMR_Database`
- `solver/{Crisp,RecurDyn,KHU}/DirectoryInfoDataBase.json` → `D:\\MMR-Build_261120\\MMR_Database\\Database`
- `SolverConfig/SolverConfig.json` `MsFile` `f2_ms.json` → `t1_ms.json`
- `ModelSystem/t1_ms.json` (BOM · CRLF 유지)
  - `Chart_File_Name` `panda_peginhole_file` → `rdfp_ready_t1`
  - 관절 보고 `Hz` 10 → 50. 카메라 두 대는 배포값이 이미 10 Hz
  - `SNU_1.Interface.timestep` 0.2 → **0.02** (C 단계부터, 사용자 결정 — §3.2.1)
- `SignalChart/rdfp_ready_t1.xml` 설치 (261125 때 `<Joint Name>` 형식으로 바꾼 것)

**연동 코드** (이 빌드에 붙이려고):

- `robot_control/functionbay/topic_adapter{,_node}.py` (신규, console script `fb_topic_adapter`) — §2.2 · §2.3
- `config/backends/panda_functionbay.yaml` — `simulator.database_dir` 을 261120 으로, `simulator.native` 블록(`state_topic` · `command_topic` · `label_map`) 추가. `backend_profiles.py` 가 `native` 키를 받게 했다
- `launch/panda_functionbay.launch.py` — `simulator.native` 가 있으면 어댑터를 띄운다
- `functionbay/sim_db.py` — json 씬 읽기 · 쓰기(floating 배치 · 게인 · 차트 이름). 판별은 "그 씬의 vm.xml 이 있는가"다(시뮬레이터가 만드는 빈 폴더 때문)
- `functionbay/chart_wait.py` — json 씬의 차트 이름, `<Joint Name>` 형식 차트
- `scripts/functionbay/fb_gains.py` — json 씬의 게인
- `scripts/functionbay/fb_sim_restart.sh` — PowerShell `Start-Process` · `-Role Host` · json 로드 줄 · 솔버 콘솔 로그

**인수 중 드러난 우리 쪽 문제 — 고쳤다:**

- **레코더 QoS 기동 경합** (C-10) — `rdfp_image_recorder` 가 `input_format: mjpeg` 에서 타입을 미리 알아 발행자를 보기 전에 구독했고, `image_reliability: auto` 가 발행자 없음 → BEST_EFFORT 로 굳었다(RELIABLE 발행자에). 이제 `auto` 면 발행자가 보일 때까지 미룬다 — `robot_control.camera.qos.ready_to_subscribe`(뷰어와 같은 규칙). 실스택 확인: `reliability=reliable (auto; publishers: reliable)` (`C10_collect_qosfix.log`).
- **B-16 되꽂기의 파지 오프셋 미보정** — `fb_grasp_hold` 가 들었던 경로를 그대로 되짚어 파지 때 밀린 양이 남았다. 이제 든 높이에서 `aim_for`(`fb_move_peg` 와 같은)로 peg 을 입구 중심에 맞춘 뒤 내린다. timestep 0.02 에서 2/2 앉음 (`B16_fix_{1,2}.txt`).

## 3. 측정

### 3.1 A — 수동 관측 (timestep 0.2)

`fb_checkup.py 180` · `fb_stamp.py 180` · `fb_stall_when.py 180` 동시 실행. **관절 토픽은 어댑터를 거친 `/output/*`** 다(§2.2).

| # | 항목 | 261120 (12-07) | 261002 (12-04) | 판정 |
|:-:|---|---|---|---|
| A-1 | 명령 구독자 | `/in_/joint_command` 1 (Unity). `/input/*` 의 1 은 어댑터다 | panda 1 · gripper 1 · ee 0 | 변경 (합본) |
| A-2 | 팔 보고 주기 | 49.65 Hz (정지 제외 54.25) · stamp 간격 20 ms (최대 21) | 50.00 Hz (정지 제외 50.08) | 같은 대역. 정지 사이 과속이 돌아왔다 |
| A-3 | 그리퍼 보고 주기 | 팔과 같은 메시지 (8937 대 8937) | 같은 틱 | 같음 (합본이라 정의상 같다) |
| A-4 | 카메라 주기 | **9.61 Hz** (정지 제외 10.50) · stamp 간격 중앙 104.06 ms (100.2~106.9) | 8.72 Hz · 116.7 ms | 환경 (주사율) |
| A-5 | 손끝 | `/out_/endeffector` 발행 (10 Hz) · `/out_/ft_state` 신설 | `/output/endeffector` 50 Hz | 변경 |
| A-6 | 메시지 타입 | `JointState`(합본) · `CompressedImage` ×2 · `Clock` · `PoseStamped` · `WrenchStamped` | — | 변경 |
| A-7 · 8 | 이름 · 길이 | 채움 · 13/13/13 (어댑터 뒤 팔 7/7/7 · 그리퍼 6/6/6) | 7/7/7 · 6/6/6 | 같음 |
| A-9 | stamp 기준 | 경과시간 (전 토픽) | 경과시간 | 같음 (회차 속성) |
| **A-10** | stamp 잔차 | **std 0.90 s · p2p 3.43 s · R=0.058 톱니** | std 0.0107 s · R=1.28 백색잡음 | **회귀** (정지의 결과) |
| A-11 | stamp 진행률 | 1.00287 (`fb_stamp` 회귀) · 1.00057 (`fb_checkup`) | 1.00002 | 정지+과속 톱니 |
| A-12 | 카메라 형식 | jpeg · 24.8 KB · `camera_link` | jpeg · 24.2 KB | 같음 |
| A-13 | `camera_info` | 없음 | 없음 | 같음 |
| A-14 | QoS | 전 토픽 RELIABLE / VOLATILE (`/out_/*` · `/in_/*` · 카메라 둘 · `/clock` · `/tf`) | 같음 | 같음 |
| A-15 | `/clock` | 72.00 Hz (정지 제외 78.69) · 경과시간 | 60.00 Hz | 변경 |
| A-16 | 물체 TF | `world → peg_round_16` 하나 · 28.0 Hz · 역행 0 · 로봇 링크 미발행 | 20.6 Hz | 주기만 변경 |
| **A-17** | 주기적 정지 | **5회 · 15.36 s (8.7 %)** · 2.78 / 2.97 / 3.04 / 3.33 / 3.24 s · 간격 35.0~35.5 s (`fb_stall_when` · `fb_checkup` 일치). timestep 0.02 에서도 5회 · 3.1~3.2 s · 8.7 % | 0회 | **회귀 — 수용 기준 불합격** |
| A-18 | 토픽 간 stamp 정합 (팔 기준) | 카메라 **+8.3 ms** · 그리퍼 −0.2 ms | +14.5 · −0.2 | 카메라 −6 ms (주사율 틱 차) |
| A-19 | 제어 게인 | 팔 20000 / 2000 · 그리퍼 6축 200 / 20 — 우리 설정 일치 (종료 코드 0) | 같음 | 같음 |
| A-20 | 접촉 정의 | 3건 — `peg_hole_round_16_sdf` 1e6 / 0.35 · `peg_round_16_sdf` 0 / 0.15 · `peg_tray_round_16_sdf` 1e6 / 0.35. 솔버 step 0.005 · `max_iter` 20 · `con_erp` 0.1 · `con_margin` 0.001 0.001 0.002 · 인터페이스 timestep 0.2. peg ↔ 탁자 없음 | 같음 | 같음 |
| A-21 | 관절 보고 묶음 | 1.71건/묶음 (1건 1490 · 2건 3729 · 3건 2) · 묶음 간격 중앙 31.8 ms · p90 38.3 · 5 ms 미만 42 % | 1.87건 · 33.2 ms · 47 % | 같은 대역 |

### 3.2 B — 능동 확인 (timestep 0.2)

B-1~B-5 · B-10~B-15 는 스택 없이 단독 어댑터로, B-8 · B-9 · B-16~B-18 은 `run_panda_functionbay.sh`(어댑터를 launch 가 띄운다)로 쟀다. **timestep 은 261002 와 같은 0.2** 다 — B-6 만 진단을 위해 0.02 로도 쟀다(§3.2.1).

| # | 항목 | 261120 (12-07) | 261002 (12-04) | 판정 |
|:-:|---|---|---|---|
| B-1 | 명령 반응 (`fb_raw.py 0.20`) | 7/7 반응 · 이동률 100 % | 7/7 | 같음 (어댑터 수정 뒤 — §2.2) |
| B-2 | name 유무 | B-1 과 넷째 자리까지 동일 | 동일 | 같음 |
| B-3 | 정착 · 유지 (`fb_hold.py 15`) | 1.5 s 안 수렴 · 15 s 불변 · 처짐 j4 −0.0010 | 같음 | 같음 |
| B-4 | 자세별 처짐 OFF → ON | ready 0.0010 → 0.0000 · extended 0.0002 → 0.0000 · horizontal 0.0026 (j2) → 0.0000 | 같음 | 같음 (게인 · 보상 불변) |
| B-5 | 중력 중립축 | j1 · j7 세 자세 0.0000 | 같음 | 같음 |
| **B-6** | 팔 dead time (`fb_step.py 0.05 12 7`) | **0.2: 324 ms (242~397) · 11/12** / 0.02: 53.0 ms (33.2~69.2) · 11/12 | 80.1 ms (57.2~101.9) | **0.2 에서 계단 — §3.2.1** |
| **B-7** | 팔 시정수 τ | **0.2: 0.7 ms** (계단이라 의미 없음) / 0.02: **88.8 ms** (69.6~110.3) | 202.0 ms | **0.2 에서 계단** · 0.02 는 261002 보다 빠르다 |
| **B-8** | 추종 (`extended`, 50 s) | 1회: 최적 lag **0.300 s(상한)** · 평균 0.0214 · 최대 0.1749 · 무보정 0.4357 rad / 2회(탐색 1 s): lag 0.135 s · 평균 0.0516 · 최대 0.3199 · 무보정 0.4363 rad · 정착 0.00014 / **0.02 (2회, 261125 와 대조하려고 다시 잼)**: lag **0.145 s** · 평균 **0.0025 · 0.0030** · 최대 **0.0193 · 0.0165** · 무보정 0.1404 · 0.1395 rad · 정착 0.00021 | lag 0.27 s · 평균 0.0043 · 최대 0.0461 · 무보정 0.2531 | **0.2 에서 나쁘다** — 5 Hz 계단 + 이동 12 s 안에 3 s 정지(A-17). **0.02 에서는 261002 보다 낫다**(`B8_probe_ts002_{1,2}`) |
| B-9 | 방향 의존 (±20 mm, 2회) | +20.00 / −20.00 mm · 차 0.00 mm (우리 보상) | 차 0.00 | 같음 |
| B-10 | 실효 가동범위 | j7+ +3.1500 (지령 +3.2171) · j4− −3.0718 (지령 −3.3916) | 같음 | 같음 |
| B-11 | 관절 한계 강제 (j4+) | +0.0698 에서 선다 (URDF +0.0873 안쪽) | 같음 | 같음 (강제) |
| B-12 | 그리퍼 개폐 (2회씩) | close 0.7250 (6축, 부호 규약대로) · open 0.0001 · 빈손 \|eff\| 0.004~0.01 · 2사이클 동일 | 같음 | 같음 — **`label_map` 을 켠 상태에서** |
| **B-13** | 그리퍼 계단 응답 (`fb_gripper_step.py 10`) | dead **363.6 ms** (283~383) · τ 1.1 ms · 99 % **1084 ms** (1006~1125) · 10/10 | 79.9 · 201.9 · 1023 ms | dead · τ 는 B-6 과 같은 계단. 99 % 도달은 비슷 |
| B-14 | 파지 판정 | 빈손 0.010 → 파지 13.538 → 유지 끝 13.515 N·m | 0.010 → 13.54 → 13.52 | 같음 |
| B-15 | 복구 경로 (`fb_recover.py 5.0`) | `ready` 복귀 최대 오차 0.0000 | 같음 | 같음 |
| **B-16** | 파지 유지 (+78 mm · 30 s, `peg_tray`) | peg +78.0 mm · 간격 변화 0.00 mm · \|eff\| 13.515 유지. 되꽂기: **수정 전 2회 중 1회 미착석**(peg z +0.0482 · 밀림 +2.91 mm → 쥔 채 정지). **수정 후(0.02) 2/2 앉음** — 정렬 후 수평 오차 (−0.02, +0.00) · (+0.15, −0.05) mm · 밀림 −0.00 mm | 간격 변화 0.01 · 되꽂기 −0.01 mm | 유지는 같음 · 되꽂기는 스크립트 문제였다(§2.4) |
| B-17 | 수직 이동 중 말림 (+45 mm) | 말림 0.000 mm (이동 중 최대 \|dx\| 0.131) · 도달 0.00 mm | 0.000 (0.147) · 0.00 | 같음 (보상 작동) |
| B-18 | peg-in-hole 왕복 | tray→hole (−0.30, −0.02) · hole→tray (−0.32, −0.02) mm · 하강 각 1회 · 파지 오프셋 (+0.16, +0.09) · (+0.08, +0.08) mm | (−0.03, +0.02) · (−0.18, +0.05) | 통과 — 삽입 오차 x 가 −0.3 mm 로 조금 크다(반경 여유 0.5 mm) |

**재시도 · 복구**

- B-8 1회차는 `fb_move.py` 가 `/compute_cartesian_path` 대기에서 끝났다 — MoveIt 이 필요한 항목이라 스택을 띄운 뒤 다시 쟀다. 그 회차의 최적 lag 가 상한(0.300 s)에 걸려 `LAG_STEPS` 를 201(1.0 s)로 늘려 한 번 더 쟀다(실행 시에만 바꿨고 스크립트는 그대로다).
- B-16 수정 전 1회차 미착석 뒤 peg 을 쥔 채로 두고 **시뮬레이터 재시작으로 씬을 되돌렸다**(peg → `peg_tray`). 시뮬레이터를 다시 띄우면 시계가 되감기므로 ROS 스택도 다시 띄웠다. 그 상태에서 B-17 · B-18 ×2 · B-16 2회차를 쟀다.
- B-6 의 0.2 원자료 파일은 0.02 측정이 덮어썼다 — 0.2 수치는 이 문서에만 있고, 남은 파일은 `B6_ts002.txt`(0.02)다. 0.2 계단의 원자료는 `B7_trace.txt` 다.

**B-16 되꽂기 실패의 해석** — 파지 순간 peg 이 x 로 +0.4 mm 밀렸고(0.5000 → 0.5004), 수정 전 `fb_grasp_hold` 는 들어 올린 경로를 그대로 되짚어 파지 오프셋을 보정하지 않았다. 모따기 없는 `peg_tray` 의 반경 여유 0.5 mm 와 거의 같아 걸린 것으로 본다. 오프셋을 보정하는 B-18 은 같은 트레이에 2/2 앉았고, 수정 전 2회차는 밀림이 같았는데도 앉아 **경계선의 간헐 실패**였다. 수정 후 확인은 0.02 에서 2회뿐이라, 0.2 의 계단이 실패에 보탰는지는 가르지 않았다.

#### 3.2.1 인터페이스 timestep 0.2 — 5 Hz 계단 (요청 B-16)

`t1_ms.json` 의 `SNU_1.Interface.timestep` 은 261002 와 같은 **0.2** 인데, 이 빌드에서는 솔버가 관절 상태를 **약 200 ms(보고 약 10건)마다 한 번** 바꾼다. 보고는 50 Hz 로 오지만 그 사이 값이 같다(`B7_trace.txt` — stamp 21 ms 간격으로 같은 `q7` 이 10번 나오고 뛴다; 계단마다 오차가 ×0.36 줄어든다). 그래서 `fb_step` 이 dead time 을 "첫 계단까지의 시간"(324 ms)으로, τ 를 계단 하나의 상승 시간(0.7 ms)으로 읽는다. **0.02 로 바꾸고 재기동하면 매끄럽다**(`B7_trace_ts002.txt` — 명령 뒤 60~100 ms 에 움직이기 시작해 약 400 ms 에 90 %, 800 ms 에 정착).

| timestep | dead time | τ | A-17 정지 (180 s) |
|---|---|---|---|
| 0.2 (배포 · 261002 값) | 324 ms (242~397) | 0.7 ms | 5회 · 2.8~3.3 s · 8.7 % |
| 0.02 | 53.0 ms (33.2~69.2) | 88.8 ms (69.6~110.3) | 5회 · 3.1~3.2 s · 8.7 % (`stall_when_ts002.txt`) |

정지(A-17)는 timestep 과 무관하다. 정착 · 처짐 · 한계 · 도달 · 말림 · peg-in-hole(B-3~B-5 · B-9~B-12 · B-14~B-15 · B-17~B-18)은 0.2 에서도 261002 와 같다 — 계단은 **과도 응답**(B-6 · B-7 · B-8 · B-13)에만 보인다. 수집에서는 원격 조작 · servo 처럼 연속 지령을 내는 경로가 0.3 s 늦게 5 Hz 로 끊겨 반응하게 된다. 그래서 **C 단계부터 0.02 를 쓴다**(사용자 결정). 지금 설정도 0.02 다. timestep 의 뜻과 0.02 가 안전한지는 벤더에 묻는다.

### 3.3 C — 스택 통합 (timestep 0.02)

시뮬레이터를 재기동한 직후 `run_panda_functionbay.sh` 를 띄웠다(로그 `C_stack.log`). C-10 은 `rdfp_collect backend:=panda_functionbay enable_image_viewer:=false image_recorder_output_dir:=/tmp/recordings_t1` 위에서 세션 · 에피소드를 열고 `fb_step.py 0.05 12 7` 을 돌리며 `c10_probe.py`(261002 것)로 `/target_joint_cmds` · `/joint_states` 를 75 s 기록했다. `/data/rdfp` 대신 `/tmp` 에 썼다.

| # | 항목 | 261120 (12-07, timestep 0.02) | 261002 (12-04) | 판정 |
|:-:|---|---|---|---|
| C-1 | `readiness_gate` | `got 7 joint position(s)` · `Scene check passed: 6 gripper axes` · clean exit. 첫 보고까지 약 12 s (`Still waiting` 5 s · 10 s 두 줄) | 같음 | 같음 — 대기는 시뮬레이터 재기동 직후라서다 |
| C-2 | `joint_state_fusion` | `input provides joint names; using them as-is` · `panda_finger_joint1=0.04` 추가 · `stamp offset established: +1796611312.945 s (elapsed-since-start)` | 같음 | 같음 |
| C-3 | `/joint_states` (10 s) | 54.55 Hz · 8관절 (정지 없는 창) | 49.9 Hz | 정지 사이 과속이 돌아왔다 (A-2 와 같은 원인) |
| C-4 | `/joint_states` stamp | **벽시계** · 역행 0 · 수신보다 8.3 ms 앞섬 (0.3~24.4) | 벽시계 · 19.2 ms 앞섬 | 같음 (수집 성립) |
| C-5 | TF | `panda_link8` (+0.307, 0.000, +0.590) · `grasp_center` z +0.441 | 같음 | 같음 |
| C-6 | `/ee_pose` | 50.00 Hz · `panda_link0` · (+0.3065, −0.0002, +0.4405) | 같음 | 같음 |
| C-7 | `move_group` | `You can start planning now!` | 같음 | 같음 |
| **C-8** | servo 경로 (+z 0.5 × 1 s, `linear_scale` 0.8, 우리 보상) | 명령 28건 · EE **+70.41 mm** (옆 −0.54 · −0.02) · 복귀 0.0000 | 28건 · +47.3 mm (옆 +0.3) | **변경** — 1.5배. 옆 이동은 0.5 mm 대 |
| C-9 | launch WARN/ERROR | 기동: ERROR 2 (octomap) · WARN 목록대로. **목록 밖** — `readiness_gate` `Still waiting` 2 · `camera_restamp` `no stamp pairs from joint_state_fusion yet; dropping camera frame` 2 (둘 다 첫 보고 전 기동 경합) · 사용 중 `camera_restamp` `no newer joint pair within max_hold; using the nearest known offset` 3 (정지 A-17 때). `Found empty JointState` · `cartesian_interpolator` 0 (이 스택에서는 계획을 안 했다) | ERROR 2 · 목록 밖 2줄(scene_state 기동 경합) | 새 줄은 기동 경합 · 정지의 결과 |
| **C-10** | 수집 계층 | `/target_joint_cmds` 1375건 / 29.0 s · 이름 7 · 벽시계(수신과 0.4 ms) · 역행 0 · **stamp 만으로 dead 43.5 ms (23.7~65.9) · τ 91.1 ms (74.5~98.1)** · 13/13 (같은 회차 수신 기준 54.5 / 86.7 ms · 12/12) · 레코더 **736장 / 75.9 s (9.68 Hz)** · `frames_written` 736 · 드롭 0 · sidecar 역순 0 · 간격 중앙 95.8 ms · **0.5 s 공백 2회 (3.03 · 3.51 s)** | 1462건 / 29.0 s · dead 66.4 · τ 201.1 · 366장 / 42.4 s (8.61 Hz) · 간격 116.6 ms · 공백 0회 | 명령 · 관측 · 영상이 한 축 — **같음**. 공백 2회는 76 s 안의 A-17 정지 수와 맞다 |

**C-10 레코더 QoS** — 이 측정의 메타데이터 `qos_reliability` 는 `best_effort` 였다(261002 는 `reliable`). 로그가 `reliability=best_effort (auto; publishers: none yet)` 라, 레코더가 `/camera_image_aligned/compressed` 발행자(`camera_restamp`, RELIABLE)를 **발견하기 전에** 구독을 걸었다. 압축 프레임(약 25 KB)이라 정지 말고 빈 곳은 없었다. 빌드가 아니라 우리 쪽 문제였고 **고쳤다**(§2.4) — 고친 뒤 같은 스택에서 `reliable` 로 붙는다.

원자료: `C_stack.log` · `C3_C6.txt` · `C8.txt` · `C10_collect.log` · `C10_step.txt` · `c10.json` · `C10_analysis.txt` · `session_20261207-114427.004{.jsonl,_metadata.json}` · `C10_collect_qosfix.log` (mp4 는 `/tmp/recordings_t1/`).

## 4. 남은 일

**벤더** — [요청 목록](../docs/backends/functionbay/펑션베이_요청_목록.md)

1. **A-17 정지 회귀를 요청 A-5 에 적고 독촉한다** — 요청 목록 A-5 는 아직 `t1 잔여` 로만 되어 있고, 261002 에서 0회였던 것과 261120 에서 3 s 급으로 돌아온 것이 빠져 있다. 솔버가 바뀐 빌드라 솔버 쪽을 의심하지만 확정하지 않았다.
2. **B-15 발송** — 그리퍼 오른쪽 세 관절의 이름표(§2.3). 미발송.
3. **B-16 발송** — timestep 의 뜻 · 권장값 · 0.02 의 안전성, 솔버 콘솔의 `solver time = unity time / 2` 의 뜻(§3.2.1). 미발송.

**우리**

4. **원격 조작 감도** — timestep 0.02 에서 servo 가 같은 지령에 1.5배 간다(C-8). 원격 조작 전에 `teleop_keyboard` 의 `linear_step` 체감을 확인한다.
5. **B-16 회신에 따라 timestep 을 다시 정한다** — 지금 0.02 는 뜻을 모르고 고른 값이다. 권장값이 오면 B-6 · B-7 · C-8 을 다시 잰다.

## 5. 다음 회차에서 볼 것

1. **그리퍼 이름표** — 새 빌드는 먼저 프로파일 `simulator.native.label_map` 을 **지우고** B-12 를 본다. 6관절이 0.725 에 닿고 effort 가 0 근처면 벤더가 고친 것이니 그대로 둔다. ±145 로 포화되면 결함이 남은 것이니 `label_map` 을 되살린다.
2. **timestep** — 배포값이 무엇인지, 그 값에서 관절 보고가 매 보고마다 바뀌는지(`B7_trace` 같은 원자료로) 본다. 우리 설정 0.02 는 새 빌드를 받으면 사라진다.
3. **A-17** — 정지 횟수 · 길이. 0.3 s 넘는 공백 0회가 수용 기준이다.
4. **토픽 형식** — 합본 토픽 이름(`/out_/joint_states` · `/in_/joint_command`)과 13관절 구성이 그대로인지. 바뀌면 어댑터 설정(`simulator.native`)부터 맞춘다.
5. **레코더 QoS** — C-10 로그의 `reliability=` 가 `reliable (auto; publishers: reliable)` 인지.
