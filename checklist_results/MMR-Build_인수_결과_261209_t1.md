# MMR-Build_261209 인수 결과 — `t1` (Crisp)

| 항목 | 값 |
|---|---|
| 일시 | 2026-12-09 |
| 빌드 | `D:\MMR-Build_261209` — 실행 파일 `sim\build_1209\MetaMotionRobot.exe`, DB `MMR_Database` |
| 씬 | `t1` — **261125 에서 운용하던 수정본을 옮겨 썼다**(사용자 지시): `ModelSystem/t1_ms.{json,xml}` · `t1.urdf` 를 261125 것으로 교체. 카메라 `RealSenseD435_1` 1280×720 · 체커보드 없음 · 로봇 (−3.4425, −0.35, 0.8567) 이동 · 물체 transform 로봇과 동일 |
| 솔버 | `solver\Crisp\CrispSolver.exe` — **새 바이너리**(md5 `f9752b27…`, 261125 는 `14286f2c…`). 릴리즈노트: SignalChart 입력을 조인트 이름으로 연결하도록 수정 |
| 기동 | 솔버 → 시뮬레이터(`-Scene LAB_ETRI -Model t1_ms -Role Host`) → `/scene/start` → 차트. `FB_BUILD_DIR='D:\MMR-Build_261209' ./scripts/functionbay/fb_sim_restart.sh t1` |
| 연동 | 합본 관절 토픽을 `fb_topic_adapter` 가 나눈다. **그리퍼 `label_map` 없이**(이번 빌드에서 이름표가 고쳐졌다) |
| 중력 보상 주체 | **우리** (`sim_scenes.t1.motion.gravity_compensation`, `kp` 20000) |
| 시작 차트 | 우리 `rdfp_ready_t1` |
| 보고 주기 설정 | 관절 50 Hz · 카메라 10 Hz (`t1_ms.json`) |
| 인터페이스 timestep | 0.02 (배포값 0.2) |
| 화면 주사율 | RTX 4090 **143 Hz** |
| 대조 대상 | [MMR-Build_인수_결과_261125_t1.md](MMR-Build_인수_결과_261125_t1.md) (timestep 0.02, 배포 원본 t1 씬) |
| 원자료 | `misc/fb_build_261209/` · stamp 원자료 `misc/fb_stamp/t1_20261209_261209.json` · 솔버 콘솔 `D:\MMR-Build_261209\solver_t1.log` · endpoint 로그 `/data/rdfp/logs/tcp_endpoint_261209.log` |
| 판정 | **A · B · C 전 항목 완료 — 수집 가능.** 벤더 수정 셋이 확인됐다(그리퍼 이름표 · 카메라 주기 · 카메라 잔상). 주기적 정지(A-17)는 **1 s 급으로 짧아졌으나** 남아 수용 기준 불합격 |

## 1. 결론

- **그리퍼 이름표 어긋남(요청 B-15)이 고쳐졌다.** 어댑터 없이 이름대로 닫으면 6축이 모두 지령(±0.725)에 닿고 effort 는 0.004 이하다(261125: 오른쪽 두 관절 effort ±145 포화). 어댑터를 `label_map` 없이 띄워 B-12 · B-14 · B-16 · B-18 이 모두 통과했으므로 **그리퍼 규약의 `native_label_map` 을 지웠다**(§2.2).
- **카메라 · 상태 토픽 주기가 설정값에 닿는다(요청 B-10).** 카메라 9.97 Hz · stamp 간격 중앙 97.2 ms(261125: 9.63 Hz · 104.06 ms — 주사율 1틱이 붙었다). 손끝 · 힘 토픽 9.78 Hz(261125 11.3 Hz). 릴리즈노트의 "발행 누산기 초과분 이월" 수정과 맞는다.
- **카메라 잔상(요청 B-17)이 고쳐졌다.** 같은 날 추가 확인(§3.4) — peg-in-hole 1회 동안 검은 배경에 그려진 화소 120,792개 중 끝 프레임에 남은 것은 팔 부품 윤곽 7개뿐이다(12-08 261125: 56 % 가 남았다).
- **A-17 주기적 정지는 남았다** — 180 s 에 6~7회 · **0.9~1.05 s** · 약 33.4 s 주기 · 3.3~3.5 %. 261125(2.03~2.12 s · 5.8 %)보다 짧다. 영상에 1.3 s 공백이 생긴다(C-10).
- **나머지는 261125 와 같다** — 처짐 · 보상 · 한계 · 응답 · 파지 · 말림 · peg-in-hole · 스택 통합이 같은 값 또는 같은 대역이다.
- 첫 관절 메시지가 스택 기동 뒤 **10 s 늦게** 왔다(`readiness_gate` 가 5 · 10 s 에 대기 WARN). 60 s 한도 안이라 기동은 정상이고, 그 지연에서 파생된 기동 WARN 세 종류가 C-9 목록 밖으로 새로 보였다.

### 1.1 직전(261125 t1)과 달라진 것

| 판정 | 항목 | 261209 | 261125 | 수집에 미치는 영향 |
|---|---|---|---|---|
| **개선 (벤더)** | 그리퍼 이름표 (`grip_label`) | 6축 지령 도달 · eff ≤ 0.004 | 오른쪽 셋 어긋남 · eff ±145 | `label_map` 을 지웠다. 옛 빌드로 돌아가면 되살려야 한다 |
| **개선 (벤더)** | A-4 카메라 주기 | **9.97 Hz** · 간격 중앙 97.2 ms | 9.63 Hz · 104.06 ms | 영상 fps 가 설정 10 Hz 에 맞는다(레코더 CFR 선언과 일치) |
| **개선 (벤더)** | A-17 주기적 정지 | **6~7회 · 0.9~1.05 s · 3.3~3.5 %** | 5회 · 2.03~2.12 s · 5.8 % | 공백이 절반 길이. 여전히 불합격 |
| **개선 (벤더)** | 카메라 잔상 (B-17) | 지나간 자리가 지워진다 (남은 화소 7 / 120,792) | 배경 56 % 에 흔적 누적 | 영상에 팔 궤적이 쌓이지 않는다. 261125 녹화본에는 들어 있다 |
| 개선 (벤더) | A-5 손끝 · 힘 주기 | 9.78 Hz | 11.3 Hz | 우리는 쓰지 않는다 |
| 변경 (벤더) | 솔버 바이너리 | 새 md5 | 261120 과 동일 | 동작 차이 없음 (B 전 항목 같다) |
| 변경 (우리) | 씬 | 261125 운용 수정본 | 배포 원본 | A-12 카메라 크기 · B-16 · B-18 의 고정물 자리가 다르다 |
| 새 관찰 | 스택 기동 첫 관절 | 10 s 대기 | 1 s | 기동 WARN 세 줄 (C-9). 기동은 정상 |

## 2. 우리 쪽 변경

### 2.1 시뮬레이터 · 솔버 설정 (원본: `MMR_Database/rdfp_backup_20261209/`)

배포본 첫 점검(`fb_build_prep.py`, `prep_before.txt`):

```
[!!] build_1209/database_config.txt: 'D:\\A_Work\\MMR_DataBase' (기대 'D:\\MMR-Build_261209\\MMR_Database')
[!!] solver/Crisp/DirectoryInfoDataBase.json: 'D:\\A_Work\\MMR_DataBase\\Database'
[!!] solver/KHU/DirectoryInfoDataBase.json: 'D:\\A_Work\\MMR_DataBase\\Database'
[!!] solver/RecurDyn/DirectoryInfoDataBase.json: 'D:\\A_Work\\MMR_DataBase\\Database'
[!!] t1_ms.json "Chart_File_Name": ['panda_peginhole_file'] (기대 'rdfp_ready_t1', 1곳)
[!!] t1_ms.json "Hz": ['10'] (기대 '50', 1곳)
[OK] t1_ms.json "Publish_Frequency": ['10', '10'] (기대 '10', 2곳)
[!!] t1_ms.json "timestep": ['0.2'] (기대 '0.02', 1곳)
[!!] SignalChart/rdfp_ready_t1.xml: 없다
[!!] profile simulator.database_dir: /mnt/d/MMR-Build_261125/MMR_Database
```

- 솔버 세 곳의 DB 경로가 이번에는 **벤더 작업 폴더(`D:\A_Work\MMR_DataBase`)** 를 가리켰다(261125 는 다른 빌드 DB 였다). 이 빌드 DB 로 고쳤다.
- 배포 `t1_ms.json` 은 261125 배포본과 **바이트 동일**하다. `--apply` 로 차트 · 50 Hz · 0.02 를 넣은 뒤, 사용자 지시로 **261125 의 운용 수정본 `t1_ms.{json,xml}` · `t1.urdf`** 로 교체했다(수정본에 같은 설정이 이미 있다 — 교체 후 점검 `prep_after_t1copy.txt` 전부 일치). 교체 전 파일은 백업 폴더에 `t1_ms.prep_applied.json` · `t1_ms.xml` · `t1.urdf` 로 남겼다.
- `SignalChart/rdfp_ready_t1.xml` 설치 (스킬 자산 복사).
- 그 밖 DB 차이(261125 대비): `assets/panda/franka/Franka_Link*_assy` 해시가 다르고 `rby1_1*` 가 바뀌었다. t1 동작에는 차이가 보이지 않았다.

**프로파일**: `config/backends/panda_functionbay.yaml` 의 `simulator.database_dir` 을 `/mnt/d/MMR-Build_261209/MMR_Database` 로 바꿨다.

### 2.2 그리퍼 이름표 보정 삭제

`src/robot_control/config/functionbay_gripper_crisp.json` 에서 `native_label_map` 을 지웠다(되살릴 값은 같은 파일 `_native_note` 에 적었다). launch 가 어댑터에 `label_map` 을 넘기지 않게 되어 스택 로그가 `label fix none` 이다. 출하 규약에 보정이 있다고 단언하던 시험(`test_label_map_stays_within_its_own_scene`)을 "없다"로 고쳤다 — `robot_control` 그리퍼 · 펑션베이 시험 122 passed.

**261125 이하로 돌아가면 이 보정을 되살려야 한다** — 남겨 두면 이번 빌드에서 오른쪽 세 관절이 거꾸로 뒤섞인다.

## 3. 측정

### 3.1 A — 수동 관측 (timestep 0.02)

`fb_checkup.py 180` · `fb_stamp.py 180` · `fb_stall_when.py 180` 동시 실행. 관절 토픽은 단독 어댑터(`label_map` 포함 — 이름표 확인 전)를 거친 `/output/*` 다. 첫 시도는 배포 원본 씬으로 시작했다가 사용자 지시로 중단하고, 수정본 씬으로 재기동한 뒤 다시 쟀다.

| # | 항목 | 261209 (12-09) | 261125 (12-07) | 판정 |
|:-:|---|---|---|---|
| A-1 | 명령 구독자 | `/in_/joint_command` 1 (Unity) · `/input/endeffector` 0 | 같음 | 같음 |
| A-2 | 팔 보고 주기 | 49.87 Hz (정지 제외 51.55) · stamp 간격 19~21 ms | 49.29 Hz (52.28) | 같은 대역 |
| A-3 | 그리퍼 보고 주기 | 팔과 같은 메시지 (8976 대 8976) | 같음 | 같음 |
| **A-4** | 카메라 주기 | **9.97 Hz** (정지 제외 10.30) · stamp 간격 중앙 **97.2 ms** (55.3~189.4) | 9.63 Hz · 104.06 ms | **개선 — 주사율 1틱이 사라졌다** |
| A-5 | 손끝 | `/out_/endeffector` (`world`) · `/out_/ft_state` (`robotiq2panda`) — 둘 다 **9.78 Hz** | 11.3 Hz | 설정 10 Hz 쪽으로 — 우리는 쓰지 않는다 |
| A-6 | 메시지 타입 | `JointState`(합본) · `CompressedImage` ×2 · `Clock` · `PoseStamped` · `WrenchStamped` · `/kin_robotiq/*` | 같음 (토픽 목록 동일) | 같음 |
| A-7 · 8 | 이름 · 길이 | 채움 · 팔 7/7/7 · 그리퍼 6/6/6 | 같음 | 같음 |
| A-9 | stamp 기준 | 경과시간 (전 토픽) | 경과시간 | 같음 |
| A-10 | stamp 잔차 | std 0.289 s · p2p 1.04 s · R=0.074 | std 0.84 s · p2p 3.00 s | 정지가 짧아진 만큼 작다 |
| A-11 | stamp 진행률 | 1.00033 | 0.99934 · 1.00143 | 정지+과속 톱니 |
| A-12 | 카메라 형식 | jpeg · **57.6 KB** · `camera_link` | jpeg · 30.2 KB | 씬 카메라 1280×720 (수정본) — 같은 조건 아님 |
| A-13 | `camera_info` | 없음 | 없음 | 같음 |
| A-14 | QoS | 전 토픽 RELIABLE / VOLATILE | 같음 | 같음 |
| A-15 | `/clock` | 69.44 Hz (정지 제외 71.79) · 경과시간 | 72.21 Hz | 같은 대역 |
| A-16 | 물체 TF | `world → peg_round_16` · 28.40 Hz · 경과시간 · 역행 0 · 로봇 링크 없음 | 28.27 Hz | 같음 |
| **A-17** | 주기적 정지 | `fb_checkup` **6회 · 5.97 s (3.3 %) · 최대 1.05 s**, `fb_stall_when` **7회 · 6.29 s (3.5 %)** — 0.32 (관측 시작 직후) / 0.90 / 1.01 / 0.99 / 1.05 / 0.99 / 1.03 s · 간격 33.1~33.6 s | 5회 · 10.38 s (5.8 %) · 2.03~2.12 s | **짧아졌다 — 그래도 불합격** |
| A-18 | 토픽 간 stamp 정합 (팔 기준) | 카메라 **+1.8 ms** · 그리퍼 −0.3 ms | +7.7 · −0.2 | 개선 |
| A-19 | 제어 게인 | 팔 20000 / 2000 · 그리퍼 6축 200 / 20 — 일치 (종료 코드 0) | 같음 | 같음 |
| A-20 | 접촉 정의 | 씬 json 이 261125 수정본과 동일 — 3건, 솔버 step 0.005 · `max_iter` 20 · `con_erp` 0.1. peg ↔ 탁자 없음 | 같음 | 같음 |
| A-21 | 관절 보고 묶음 | 1.73건/묶음 (1건 1413 · 2건 3769) · 간격 중앙 33.6 ms · p90 40.4 · 5 ms 미만 42 % · 카메라 0 % | 1.67건 · 34.0 ms · 40 % | 같은 대역 |

**그리퍼 이름 확인** (`grip_label.txt`, 어댑터 없이 `/in_/joint_command` 에 이름대로 지령): 닫기 6축 모두 ±0.7250 도달 · \|eff\| ≤ 0.004, 열기 전 관절 0 · \|eff\| ≤ 0.010 — **"이름표 정상 — label_map 불필요"**. 릴리즈노트 3절(조인트 입력을 이름으로 연결)과 맞는다.

### 3.2 B — 능동 확인 (timestep 0.02)

B-1~B-5 · B-10~B-13 · B-15 는 스택 없이 단독 어댑터(**`label_map` 없이**)로, B-8 · B-9 · B-14 · B-16~B-18 은 `run_panda_functionbay.sh` 로 쟀다. 재시도 · 복구는 없었다.

| # | 항목 | 261209 (12-09, 0.02) | 261125 (12-07, 0.02) | 판정 |
|:-:|---|---|---|---|
| B-1 | 명령 반응 (`fb_raw.py 0.20`) | 7/7 반응 · 이동률 100 % | 7/7 | 같음 |
| B-2 | name 유무 | B-1 과 넷째 자리까지 동일 | 동일 | 같음 |
| B-3 | 정착 · 유지 (`fb_hold.py 15`) | 15 s 불변 · 처짐 j4 −0.0010 | 같음 | 같음 |
| B-4 | 자세별 처짐 OFF → ON | ready 0.0010 → 0.0000 · extended 0.0002 → 0.0000 · horizontal 0.0026 → 0.0000 | 같음 | 같음 |
| B-5 | 중력 중립축 | j1 · j7 세 자세 0.0000 | 같음 | 같음 |
| B-6 | 팔 dead time (`fb_step.py 0.05 12 7`) | **56.5 ms** (32.9~78.1) · 11/12 | 55.2 ms (35.3~57.8) | 같음 |
| B-7 | 팔 τ | **86.2 ms** (49.1~109.7) | 89.1 ms | 같음 |
| B-8 | 추종 (`extended`, 50 s) | 최적 lag **0.155 s** · 평균 **0.0033** · 최대 **0.0246** · 무보정 0.1536 rad | 0.135 s · 0.0023 · 0.0223 · 0.1362 | 같은 대역 (261002 0.0043 · 0.0461 보다 낫다) |
| B-9 | 방향 의존 (±20 mm, 2회) | +20.00 / −20.00 mm · 차 0.00 mm | 같음 | 같음 |
| B-10 | 실효 가동범위 | j7+ +3.1500 · j4− −3.0718 | 같음 | 같음 |
| B-11 | 관절 한계 강제 (j4+) | +0.0698 에서 선다 | 같음 | 같음 |
| **B-12** | 그리퍼 개폐 (2회씩) | close 0.7250 (6축, 부호 규약대로) · open 0.0001 · 빈손 \|eff\| 0.004~0.01 · 2사이클 동일 — **`label_map` 없이** | 같은 값 (`label_map` 켬) | 같음 — 보정 없이 된다 |
| B-13 | 그리퍼 계단 응답 (`fb_gripper_step.py 10`) | dead **52.5 ms** (39.4~57.6) · τ **93.0 ms** (81.6~113.3) · 99 % **486 ms** (475~505) · 10/10 | 54.4 · 90.5 · 464 ms | 같은 대역 |
| B-14 | 파지 판정 | 빈손 0.010 → 파지 13.894 → 유지 끝 13.516 N·m | 13.538 → 13.516 | 같음 |
| B-15 | 복구 경로 (`fb_recover.py 5.0`) | `ready` 복귀 최대 오차 0.0000 | 같음 | 같음 |
| B-16 | 파지 유지 (+78 mm · 30 s) | peg +78.0 mm · 간격 변화 0.00 mm · \|eff\| 13.516 유지. 되꽂기 1/1 앉음 — 파지 오프셋 (−0.01, +0.06) mm · 정렬 후 수평 오차 (+0.07, +0.01) mm · 밀림 −0.00 mm | 같음 | 같음 |
| B-17 | 수직 이동 중 말림 (+45 mm) | 말림 0.000 mm · 도달 0.00 mm | 같음 | 같음 |
| B-18 | peg-in-hole 왕복 | 1회 (+0.02, −0.00) · 2회 (+0.18, +0.02) mm · 하강 각 1회 · 파지 오프셋 (−0.07, +0.05) · (−0.09, +0.04) mm | (−0.03, −0.03) · (+0.08, +0.00) | 통과 (고정물 자리는 수정본 씬 배치) |

### 3.3 C — 스택 통합 (timestep 0.02)

B 단계의 `run_panda_functionbay.sh` 스택(로그 `stack.log`) 위에서 쟀다. C-10 은 `rdfp_collect backend:=panda_functionbay enable_image_viewer:=false image_recorder_output_dir:=/tmp/recordings_t1_261209` 위에서 세션 · 에피소드를 열고 `fb_step.py 0.05 12 7` 을 돌리며 `c10_probe.py` 로 75 s 기록했다.

| # | 항목 | 261209 (12-09) | 261125 (12-07) | 판정 |
|:-:|---|---|---|---|
| C-1 | `readiness_gate` | `got 7 joint position(s)` · `Scene check passed: 6 gripper axes` · clean exit — **첫 관절까지 10 s** (5 · 10 s 대기 WARN) | 같음 (1 s) | 통과 — 대기만 길다 |
| C-2 | `joint_state_fusion` | `input provides joint names; using them as-is` · `panda_finger_joint1=0.04` 추가 · stamp offset 확립(경과시간) | 같음 | 같음 |
| C-3 | `/joint_states` (10 s) | 51.38 Hz · 8관절 | 52.42 Hz | 같음 |
| C-4 | `/joint_states` stamp | **벽시계** · 역행 0 · 수신보다 13.6 ms 앞섬 (0.3~31.1) | 7.3 ms (0.3~23.0) | 같음 (수집 성립) |
| C-5 | TF | `panda_link8` (+0.307, 0.000, +0.590) · `grasp_center` z +0.441 | 같음 | 같음 |
| C-6 | `/ee_pose` | 50.00 Hz · `panda_link0` · (+0.3068, −0.0002, +0.4410) | 같음 | 같음 |
| C-7 | `move_group` | `You can start planning now!` | 같음 | 같음 |
| C-8 | servo 경로 (+z 0.5 × 1 s, `linear_scale` 0.8) | 명령 28건 · EE **+69.12 mm** (옆 −0.52 · −0.02) | +70.37 (−0.54 · −0.02) | 같음 |
| C-9 | launch WARN/ERROR | 목록대로: octomap ERROR 2 · `Found empty JointState` 28 · `cartesian_interpolator` 18 · 기동 고정 WARN. **목록 밖 (기동 때만)**: `readiness_gate` `Still waiting` 2 · `camera_restamp` `no stamp pairs from joint_state_fusion yet` 2 · `functionbay_scene_state` `no transform … peg_round_16` / `0/1 object(s) resolved` 각 1 — 모두 첫 관절 10 s 지연에서 나온다. `camera_restamp` `max_hold` 는 0회(정지가 짧아졌다) | octomap 2 · 28 · 18 · `max_hold` 7 | 같음 + 기동 일시 줄 |
| **C-10** | 수집 계층 | `/target_joint_cmds` 1462건 / 30.2 s · 이름 7 · 벽시계(수신과 0.4 ms) · 역행 0 · **stamp 만으로 dead 36.5 ms (23.1~46.2) · τ 97.1 ms (94.4~106.5)** · 12/13. 레코더 **773장 / 76.6 s (10.08 Hz)** · 1280×720 mjpeg 무손실 · `frames_written` 773 · sidecar 역순 0 · 간격 중앙 96.8 ms · **0.5 s 공백 2회 (1.29 · 1.31 s)** · 구독 `reliability=reliable (auto; publishers: reliable)` · metadata `qos_reliability: reliable` | 1462건 · dead 43.0 · τ 91.4 · 806장 / 85.0 s (9.48 Hz) · 공백 3회 (2.3~3.1 s) | 명령 · 관측 · 영상이 한 축 — **같음**. 영상 fps 가 10 Hz 에 닿았고 공백은 짧아졌다 |

원자료: `stack.log` · `C1_C2_C7.txt` · `C3_C6.txt` · `C5_tf.txt` · `C8.txt` · `C9.txt` · `C10_collect.log` · `C10_step.txt` · `C10_probe.txt` · `c10.json` · `C10_analysis.txt` · `session_20261209-171017.471{.jsonl,_metadata.json}` (mp4 는 `/tmp/recordings_t1_261209/`).

### 3.4 추가 확인 — 카메라 잔상 (요청 B-17)

인수 뒤 같은 날 시뮬레이터 · 스택을 다시 띄워 `fb_move_peg.py`(tray → hole) 1회를 돌리며 원본 `/camera_image/compressed` JPEG 을 디코드 없이 저장했다(`b17_capture.py`, 1170 프레임 · 120 s). 삽입 오차 (−0.03, −0.02) mm 로 앉았다.

| 지표 | 값 | 12-08 (261125) |
|---|---|---|
| 이동 중 배경에 그려진 화소 → 끝(`ready`)에 남은 화소 | 120,792 → **7** | 시작 검은 배경의 **56 %** 가 끝에서 검지 않다 |
| 시작 · 끝 배경 차이 | 평균 0.013 · p99.9 4 · 10 초과 48개(최대 61 — 전부 `ready` 에서도 보이는 팔 부품의 윤곽) | — |
| 정지한 마지막 20 프레임 연속 차 | 0 | 0 (흔적은 남은 채) |

요청 목록 [B-17](../docs/backends/functionbay/펑션베이_요청_목록.md#b-17) 의 수용 기준 1 · 2 를 충족해 해결로 닫았다. 원자료: `b17_frames/` · `b17_analysis.txt` · `b17_start_vs_end.jpg` · `b17_max_frame.jpg` · `b17_residual_zoom.png` · `b17_move_peg.txt` · `b17_stack.log`.

## 4. 남은 일

**벤더** — [요청 목록](../docs/backends/functionbay/펑션베이_요청_목록.md)

1. **B-15(그리퍼 이름표) · B-10(카메라 주기) · B-17(카메라 잔상)** — 이번 빌드에서 해결 확인, 요청 목록에서 닫았다.
2. **A-17** — 요청 A-5 에 261125(2 s 급) → 261209(1 s 급)를 적어 독촉한다. 같은 회차의 DB 재생 비교(2026-12-09, 261125)에서 **우리 프로세스가 보낸 명령 수신까지 함께 끊긴** 관찰이 있어, 원인이 시뮬레이터가 아니라 호스트(WSL 전체 정지)일 가능성도 함께 전한다.
3. **배포본 DB 경로** — 이번에는 세 솔버가 벤더 작업 폴더(`D:\A_Work\...`)를 가리켰다. 설치 절차에 경로 확인을 넣어 달라고 요청한다.
4. **B-16(timestep 배포값)** — 배포값은 다시 0.2 였다.

**우리**

5. 스택 기동 뒤 첫 관절 10 s 지연의 원인을 본다(재현 여부부터 — 단독 어댑터를 내리고 스택 어댑터가 뜬 직후였다).
6. 체크리스트 C-9 의 알려진 목록에 기동 일시 줄 세 종류를 더할지 정한다(지연이 재현될 때만).

## 5. 다음 회차에서 볼 것

- 그리퍼 이름표 — 이번에 지운 `native_label_map` 이 계속 불필요한지 `grip_label` 로 먼저 본다.
- 카메라 주기 — 9.97 Hz · 간격 중앙 약 100 ms 가 유지되는지(주사율과 무관해야 한다).
- A-17 길이 · 횟수, 스택 기동 첫 관절 대기 시간.
- DB 경로 세 곳 · timestep 배포값 · 씬 파일(운용 수정본을 옮겨 쓸지).
