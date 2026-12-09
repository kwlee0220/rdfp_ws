# MMR-Build_261125 인수 결과 — `t1` (Crisp)

| 항목 | 값 |
|---|---|
| 일시 | 2026-12-07 |
| 빌드 | `D:\MMR-Build_261125` — 실행 파일 `sim\build_1125\MetaMotionRobot.exe`, DB `MMR_Database` |
| 씬 | `t1` 만 (`SolverConfig.json` `MsFile` = `t1_ms.json`) |
| 솔버 | `solver\Crisp\CrispSolver.exe` — **261120 과 바이트 동일**(md5 `14286f2c…`). 12-04 에 이 빌드를 막았던 옛 솔버(json 씬을 못 읽음)가 아니다 |
| 기동 | 솔버 → 시뮬레이터(`-Scene LAB_ETRI -Model t1_ms -Role Host`) → `/scene/start` → 차트. `FB_BUILD_DIR='D:\MMR-Build_261125' ./scripts/functionbay/fb_sim_restart.sh t1` |
| 연동 | 261120 과 같다 — 합본 관절 토픽을 **`fb_topic_adapter`** 가 나누고 그리퍼 이름을 `label_map` 으로 바로잡는다 |
| 중력 보상 주체 | **우리** (`sim_scenes.t1.motion.gravity_compensation`, `kp` 20000) |
| 시작 차트 | 우리 `rdfp_ready_t1` (261120 에서 복사) |
| 보고 주기 설정 | 관절 50 Hz · 카메라 10 Hz (`t1_ms.json`) |
| 인터페이스 timestep | **처음부터 0.02** (A · B · C 모두 — 261120 의 결론을 따랐다) |
| 대조 대상 | [MMR-Build_인수_결과_261120_t1.md](MMR-Build_인수_결과_261120_t1.md) (같은 날, timestep 0.02 수치와 비교) |
| 원자료 | `misc/fb_build_261125b/` · stamp 원자료 `misc/fb_stamp/t1_20261207_261125.json` · 솔버 콘솔 `D:\MMR-Build_261125\solver_t1.log` |
| 판정 | **A · B · C 전 항목 완료. 261120(timestep 0.02)과 같은 조건에서 수집 가능.** 주기적 정지(A-17)는 2 s 급으로 줄었으나 남아 수용 기준 불합격. 그리퍼 이름 어긋남은 그대로다 |

## 1. 결론

- **12-04 에 막혔던 것이 풀렸다** — 솔버가 261120 것으로 바뀌어 json 씬을 읽고 팔이 움직인다.
- **동작은 261120(timestep 0.02)과 같다** — 처짐 · 한계 · 그리퍼 · 파지 · 말림 · peg-in-hole · 스택 통합이 전부 같은 값이고, 응답(B-6 · B-7 · B-13)도 같은 대역이다.
- **추종(B-8)은 261120 과 같다** — 최적 lag 0.135 s 에서 평균 0.0023 · 최대 0.0223 rad 로 261002(0.0043 · 0.0461)보다 낫다. 261120 을 같은 0.02 로 다시 재니 lag 0.145 s · 평균 0.0025~0.0030 · 최대 0.0165~0.0193 rad 로 같은 대역이었다 — 261120 결과가 나빴던 것은 **timestep 0.2 때문**이다.
- **벤더 쪽 문제 셋은 그대로다.**
  1. **A-17 주기적 정지** — 5회 · **2.03~2.12 s** · 약 34.5 s 주기 · 5.8 %. 261120(3 s 급 · 8.7 %)보다 짧지만 261002(0회)로는 안 돌아왔다. 영상에 2~3 s 공백이 생긴다(C-10).
  2. **그리퍼 오른쪽 세 관절 이름표 어긋남** — 261120 과 같은 증상(이름대로 닫으면 effort ±145 포화). `label_map` 으로 바로잡는다. 요청 [B-15](../docs/backends/functionbay/펑션베이_요청_목록.md#b-15).
  3. **timestep 의 뜻 · 권장값** — 배포값은 다시 0.2 였다. 0.02 로 바꿔 썼고 0.2 는 이번에 재지 않았다. 요청 [B-16](../docs/backends/functionbay/펑션베이_요청_목록.md#b-16).
- **우리 쪽에서 하나를 고쳤다** — `fb_stamp.py` 가 노드 생성 직후 그래프를 한 번만 봐서 늦게 발견되는 카메라 토픽을 "그래프에 없다"로 빼먹었다(두 번 연속). 이제 최대 5 s 기다린다(§2.2).
- **레코더 QoS 수정이 이 스택에서도 확인됐다** — `reliability=reliable (auto; publishers: reliable)`, 메타데이터 `qos_reliability: reliable`.

### 1.1 직전(261120 t1)과 달라진 것

| 판정 | 항목 | 261125 | 261120 | 수집에 미치는 영향 |
|---|---|---|---|---|
| **개선 (벤더)** | A-17 주기적 정지 | **5회 · 2.03~2.12 s · 5.8 %** | 5회 · 2.8~3.3 s · 8.7 % | 공백이 짧아졌다. 여전히 수용 기준(0.3 s 넘는 공백 0회) 불합격 |
| 변경 | 씬 json | `Charuco_1` · `kin_robotiq_arg85_1` 블록 있음, `end_effector.rotation: rpy` 없음 | 반대 | 없다 (접촉 · 게인 · 솔버 파라미터 같음) |
| 같음 | 그리퍼 이름 어긋남 | 그대로 | 있음 | `label_map` 유지 |
| 같음 | timestep 배포값 | 0.2 | 0.2 | 0.02 로 바꿔 쓴다 |
| 환경 | A-4 카메라 | 9.63 Hz (정지 제외 10.21) · stamp 간격 104.06 ms | 9.61 Hz · 104.06 ms | 같다 (주사율 1틱) |
| 변경 | A-12 카메라 크기 | 30.2 KB | 24.8 KB | 화면 내용 차이로 본다(Charuco 보드 등) |

나머지 항목은 261120 과 같다.

## 2. 우리 쪽 변경

### 2.1 시뮬레이터 · 솔버 설정 (원본: `MMR_Database/rdfp_backup_20261207/`)

- `sim/build_1125/database_config.txt` → `D:\MMR-Build_261125\MMR_Database` (배포값 `D:\A_Work\MMR_DataBase`)
- `solver/{Crisp,KHU,RecurDyn}/DirectoryInfoDataBase.json` → 261125 DB — 배포본은 **261120 DB 를 가리켰다**(솔버 폴더를 261120 에서 복사해 온 것으로 보인다). 그대로 두면 261120 의 씬을 읽는다
- `ModelSystem/t1_ms.json` (BOM · CRLF 유지)
  - `Chart_File_Name` `panda_peginhole_file` → `rdfp_ready_t1`
  - 관절 보고 `Hz` 10 → 50. 카메라 `Publish_Frequency` 는 배포값이 이미 10
  - `SNU_1.Interface.timestep` 0.2 → **0.02**
- `SignalChart/rdfp_ready_t1.xml` 설치 (261120 것 복사)
- `SolverConfig.json` `MsFile` 은 배포값이 이미 `t1_ms.json`

**프로파일**: `config/backends/panda_functionbay.yaml` 의 `simulator.database_dir` 을 `/mnt/d/MMR-Build_261125/MMR_Database` 로 바꿨다. `simulator.native` (`label_map` 포함)는 261120 그대로다.

### 2.2 `fb_stamp.py` 발견 경합

`StampProbe` 가 노드를 만든 직후 `get_topic_names_and_types()` 를 한 번만 보고, 없는 토픽은 구독하지 않았다. endpoint 가 내는 카메라 토픽은 같은 머신의 어댑터가 내는 `/output/*` 보다 늦게 발견되어 두 번 연속 빠졌다(`stamp_try1_discarded.txt` · `stamp.txt` — 카메라 없음). 이제 모든 토픽이 보일 때까지 최대 `DISCOVERY_SEC`(5 s) 동안 spin 하며 기다린다(`fb_checkup` 과 같은 방식). 고친 뒤 카메라가 들어왔다(`stamp_cam.txt`).

`/output/endeffector` 는 계속 없다 — 이 빌드는 손끝을 `/out_/endeffector` 로 내고 어댑터는 그것을 옮기지 않는다(우리는 쓰지 않는다 — A-5).

## 3. 측정

### 3.1 A — 수동 관측 (timestep 0.02)

`fb_checkup.py 180` · `fb_stall_when.py 180` 동시 실행, `fb_stamp.py 120`(카메라 포함은 수정 후 회차). 관절 토픽은 단독 어댑터를 거친 `/output/*` 다.

| # | 항목 | 261125 (12-07) | 261120 (12-07) | 판정 |
|:-:|---|---|---|---|
| A-1 | 명령 구독자 | `/in_/joint_command` 1 (Unity) · `/input/endeffector` 0 | 같음 | 같음 |
| A-2 | 팔 보고 주기 | 49.29 Hz (정지 제외 52.28) · stamp 간격 20~21 ms | 49.65 Hz (54.25) | 같은 대역 |
| A-3 | 그리퍼 보고 주기 | 팔과 같은 메시지 (8872 대 8872) | 같음 | 같음 |
| A-4 | 카메라 주기 | **9.63 Hz** (정지 제외 10.21) · stamp 간격 중앙 104.06 ms (100.3~106.9) | 9.61 Hz · 104.06 ms | 같음 (주사율) |
| A-5 | 손끝 | `/out_/endeffector` (`PoseStamped`, `world`) · `/out_/ft_state` (`WrenchStamped`, `robotiq2panda`, 빈손 0) — 둘 다 11.3 Hz | 10 Hz | 같음 — 우리는 쓰지 않는다 |
| A-6 | 메시지 타입 | `JointState`(합본) · `CompressedImage` ×2 · `Clock` · `PoseStamped` · `WrenchStamped` | 같음 | 같음 |
| A-7 · 8 | 이름 · 길이 | 채움 · 어댑터 뒤 팔 7/7/7 · 그리퍼 6/6/6 | 같음 | 같음 |
| A-9 | stamp 기준 | 경과시간 (전 토픽) | 경과시간 | 같음 (회차 속성) |
| A-10 | stamp 잔차 | std 0.59 s (`fb_checkup`) · 0.84 s · p2p 3.00 s · R=0.056 톱니 (`fb_stamp`) | std 0.90 s · p2p 3.43 s · R=0.058 | 정지의 결과 — 정지가 짧아진 만큼 작다 |
| A-11 | stamp 진행률 | 0.99934 (`fb_checkup`) · 1.00143 (`fb_stamp`) | 1.00057 · 1.00287 | 정지+과속 톱니 |
| A-12 | 카메라 형식 | jpeg · 30.2 KB · `camera_link` | jpeg · 24.8 KB | 같음 (크기만 다르다) |
| A-13 | `camera_info` | 없음 | 없음 | 같음 |
| A-14 | QoS | 전 토픽 RELIABLE / VOLATILE | 같음 | 같음 |
| A-15 | `/clock` | 72.21 Hz (정지 제외 76.60) · 경과시간 | 72.00 Hz | 같음 |
| A-16 | 물체 TF | `world → peg_round_16` · 28.27 Hz · 경과시간 · 역행 0 | 28.0 Hz | 같음 |
| **A-17** | 주기적 정지 | **5회 · 10.38 s (5.8 %)** · 2.117 / 2.028 / 2.088 / 2.030 / 2.119 s · 간격 34.4~34.6 s | 5회 · 15.36 s (8.7 %) · 2.8~3.3 s | **짧아졌다 — 그래도 불합격** |
| A-18 | 토픽 간 stamp 정합 (팔 기준) | 카메라 **+7.7 ms** · 그리퍼 −0.2 ms | +8.3 · −0.2 | 같음 |
| A-19 | 제어 게인 | 팔 20000 / 2000 · 그리퍼 6축 200 / 20 — 일치 (종료 코드 0) | 같음 | 같음 |
| A-20 | 접촉 정의 | 3건 — `peg_hole_round_16_sdf` 1e6 / 0.35 · `peg_round_16_sdf` 0 / 0.15 · `peg_tray_round_16_sdf` 1e6 / 0.35. 솔버 step 0.005 · `max_iter` 20 · `con_erp` 0.1 · `con_margin` 0.001 0.001 0.002. peg ↔ 탁자 없음 | 같음 | 같음 |
| A-21 | 관절 보고 묶음 | 1.67건/묶음 (1건 1159 · 2건 2330 · 3건 1) · 묶음 간격 중앙 34.0 ms · p90 38.1 · 5 ms 미만 40 % · 카메라 0 % | 1.71건 · 31.8 ms · 42 % | 같은 대역 |

**그리퍼 이름 확인** (`grip_label.txt`, 어댑터 없이 `/in_/joint_command` 에 이름대로 닫기 지령): `right_inner_knuckle` 0.000 / eff −145.0, `right_inner_finger` −0.000 / eff +145.0, `right_outer_knuckle` −0.564 / eff −35.2 — 261120 과 같은 어긋남이다. 열기는 전 관절 0 · eff 0.01 이하.

### 3.2 B — 능동 확인 (timestep 0.02)

B-1~B-5 · B-10~B-13 · B-15 는 스택 없이 단독 어댑터(`label_map` 포함)로, B-8 · B-9 · B-14 · B-16~B-18 은 `run_panda_functionbay.sh` 로 쟀다. 재시도 · 복구는 없었다.

| # | 항목 | 261125 (12-07, 0.02) | 261120 (12-07) | 판정 |
|:-:|---|---|---|---|
| B-1 | 명령 반응 (`fb_raw.py 0.20`) | 7/7 반응 · 이동률 100 % | 7/7 | 같음 |
| B-2 | name 유무 | B-1 과 넷째 자리까지 동일 | 동일 | 같음 |
| B-3 | 정착 · 유지 (`fb_hold.py 15`) | 1.5 s 안 수렴 · 15 s 불변 · 처짐 j4 −0.0010 | 같음 | 같음 |
| B-4 | 자세별 처짐 OFF → ON | ready 0.0010 → 0.0000 · extended 0.0002 → 0.0000 · horizontal 0.0026 → 0.0000 | 같음 | 같음 |
| B-5 | 중력 중립축 | j1 · j7 세 자세 0.0000 | 같음 | 같음 |
| B-6 | 팔 dead time (`fb_step.py 0.05 12 7`) | **55.2 ms** (35.3~57.8) · 11/12 | (0.02) 53.0 ms (33.2~69.2) · 11/12 | 같음 |
| B-7 | 팔 τ | **89.1 ms** (54.6~94.0) | (0.02) 88.8 ms | 같음 |
| **B-8** | 추종 (`extended`, 50 s) | 최적 lag **0.135 s** · 평균 **0.0023** · 최대 **0.0223** · 무보정 0.1362 rad · 정착 0.00021 | (0.02, 2회) lag 0.145 · 평균 0.0025 · 0.0030 · 최대 0.0193 · 0.0165 · 무보정 0.140 rad | 같음 — 둘 다 261002(0.0043 · 0.0461)보다 낫다. 261120 의 0.2 측정(평균 0.021~0.052)은 timestep 탓 |
| B-9 | 방향 의존 (±20 mm, 2회) | +20.00 / −20.00 mm · 차 0.00 mm (우리 보상) | 같음 | 같음 |
| B-10 | 실효 가동범위 | j7+ +3.1500 · j4− −3.0718 | 같음 | 같음 |
| B-11 | 관절 한계 강제 (j4+) | +0.0698 에서 선다 | 같음 | 같음 |
| B-12 | 그리퍼 개폐 (2회씩) | close 0.7250 (6축, 부호 규약대로) · open 0.0001 · 빈손 \|eff\| 0.004~0.01 · 2사이클 동일 | 같음 | 같음 — `label_map` 을 켠 상태에서 |
| B-13 | 그리퍼 계단 응답 (`fb_gripper_step.py 10`) | dead **54.4 ms** (34.8~58.7) · τ **90.5 ms** (60.9~112.6) · 99 % **464 ms** (463~504) · 10/10 | (0.2) 363.6 · 1.1 · 1084 ms | 0.02 에서는 팔과 같은 대역. 261002(79.9 · 201.9 · 1023)보다 빠르다 |
| B-14 | 파지 판정 | 빈손 0.010 → 파지 13.538 → 유지 끝 13.516 N·m | 같음 | 같음 |
| B-15 | 복구 경로 (`fb_recover.py 5.0`) | `ready` 복귀 최대 오차 0.0000 | 같음 | 같음 |
| B-16 | 파지 유지 (+78 mm · 30 s, `peg_tray`) | peg +78.0 mm · 간격 변화 0.00 mm · \|eff\| 13.516 유지. 되꽂기 1/1 앉음 — 파지 오프셋 (+0.08, +0.08) mm · 정렬 후 수평 오차 (−0.03, −0.00) mm · 밀림 −0.00 mm | 같음 (수정 후 2/2) | 같음 |
| B-17 | 수직 이동 중 말림 (+45 mm) | 말림 0.000 mm · 도달 0.00 mm | 같음 | 같음 |
| B-18 | peg-in-hole 왕복 | tray→hole (−0.03, −0.03) · hole→tray (+0.08, +0.00) mm · 하강 각 1회 · 파지 오프셋 (−0.02, +0.06) · (−0.01, +0.06) mm | (−0.30, −0.02) · (−0.32, −0.02) | 통과 — 삽입 오차가 261120 보다 작다 |

### 3.3 C — 스택 통합 (timestep 0.02)

B 단계에 쓴 `run_panda_functionbay.sh` 스택(로그 `stack.log`) 위에서 쟀다 — 시뮬레이터 재기동 직후가 아니다. C-10 은 `rdfp_collect backend:=panda_functionbay enable_image_viewer:=false image_recorder_output_dir:=/tmp/recordings_t1_1125` 위에서 세션 · 에피소드를 열고 `fb_step.py 0.05 12 7` 을 돌리며 `c10_probe.py` 로 75 s 기록했다.

| # | 항목 | 261125 (12-07) | 261120 (12-07, 0.02) | 판정 |
|:-:|---|---|---|---|
| C-1 | `readiness_gate` | `got 7 joint position(s)` · `Scene check passed: 6 gripper axes` · clean exit (1 s) | 같음 (12 s — 재기동 직후) | 같음 |
| C-2 | `joint_state_fusion` | `input provides joint names; using them as-is` · `panda_finger_joint1=0.04` 추가 | 같음 | 같음 |
| C-3 | `/joint_states` (10 s) | 52.42 Hz · 8관절 | 54.55 Hz | 같음 (정지 사이 과속) |
| C-4 | `/joint_states` stamp | **벽시계** · 역행 0 · 수신보다 7.3 ms 앞섬 (0.3~23.0) | 8.3 ms (0.3~24.4) | 같음 (수집 성립) |
| C-5 | TF | `panda_link8` (+0.307, 0.000, +0.590) · `grasp_center` z +0.441 | 같음 | 같음 |
| C-6 | `/ee_pose` | 50.00 Hz · `panda_link0` · (+0.3068, −0.0002, +0.4410) | 같음 | 같음 |
| C-7 | `move_group` | `You can start planning now!` | 같음 | 같음 |
| C-8 | servo 경로 (+z 0.5 × 1 s, `linear_scale` 0.8) | 명령 28건 · EE **+70.37 mm** (옆 −0.54 · −0.02) | +70.41 (−0.54 · −0.02) | 같음 |
| C-9 | launch WARN/ERROR | ERROR: octomap 2 · `Found empty JointState` 28 (계획마다 — 목록대로). WARN: `cartesian_interpolator` 짧은 경로 18 (목록대로) · `camera_restamp` `no newer joint pair within max_hold` 7 (정지 A-17 때) · 그 밖 기동 고정 WARN | 같은 종류 | 같음 — 목록 밖 새 줄 없음 |
| **C-10** | 수집 계층 | `/target_joint_cmds` 1462건 / 29.0 s · 이름 7 · 벽시계(수신과 0.4 ms) · 역행 0 · **stamp 만으로 dead 43.0 ms (21.7~65.1) · τ 91.4 ms (70.3~100.2)** · 13/13. 레코더 **806장 / 85.0 s (9.48 Hz)** · `frames_written` 806 · 드롭 0 · sidecar 역순 0 · 간격 중앙 95.7 ms · **0.5 s 공백 3회 (2.34 · 3.06 · 2.33 s)** · `qos_reliability: reliable` | 1375건 · dead 43.5 · τ 91.1 · 736장 / 75.9 s · 공백 2회 | 명령 · 관측 · 영상이 한 축 — **같음**. 공백은 85 s 안의 A-17 정지 수와 맞다 |

원자료: `stack.log` · `C3_C6.txt` · `C5_tf{,2}.txt` · `C8.txt` · `C10_collect.log` · `C10_step.txt` · `c10.json` · `C10_analysis.txt` · `session_20261207-130745.041{.jsonl,_metadata.json}` (mp4 는 `/tmp/recordings_t1_1125/`).

## 4. 남은 일

**벤더** — [요청 목록](../docs/backends/functionbay/펑션베이_요청_목록.md)

1. **A-17** — 요청 A-5 에 261120(3 s 급) → 261125(2 s 급)를 함께 적어 독촉한다. 같은 솔버에서 길이가 달라져 시뮬레이터 쪽 변화로도 볼 수 있다.
2. **B-15 · B-16 발송** — 이 빌드에도 그대로 해당한다(이름표 어긋남 재현, timestep 배포값 0.2).
3. **배포본의 솔버 DB 경로** — `solver/*/DirectoryInfoDataBase.json` 이 다른 빌드(261120)의 DB 를 가리킨 채 배포됐다. 설치 절차에 "DB 경로 확인"을 적어 두거나 벤더에 알린다.

**우리**

4. 261120 의 남은 일(원격 조작 감도 · timestep 재결정)이 그대로다.

## 5. 다음 회차에서 볼 것

261120 결과 §5 와 같다 — 그리퍼 이름표(`label_map` 을 지우고 B-12), timestep 배포값과 계단, A-17, 합본 토픽 형식, 레코더 QoS. 더해서 **솔버 · 시뮬레이터의 DB 경로 세 곳**(`database_config.txt` · `DirectoryInfoDataBase.json` ×3)이 그 빌드를 가리키는지 먼저 본다.
