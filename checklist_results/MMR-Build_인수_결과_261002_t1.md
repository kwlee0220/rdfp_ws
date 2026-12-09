# MMR-Build_261002 인수 결과 — `t1` (Crisp)

| 항목 | 값 |
|---|---|
| 일시 | 2026-12-04 |
| 빌드 | `D:\MMR-Build_261002` — 실행 파일 `sim\build_1002\MetaMotionRobot.exe`, DB `MMR_Database`(`database_config.txt` 가 가리킨다) |
| 이름 | **Crisp-261002** |
| 씬 | `t1` 만 (r2 는 이번 회차에서 보지 않았다) |
| 솔버 | `solver\Crisp\CrispSolver.exe` — **260929 와 바이트 동일**(`RecurDyn\SolverTCPServer.exe` 도 동일) |
| 기동 | `FB_BUILD_DIR='D:\MMR-Build_261002' FB_MMR_DATABASE=/mnt/d/MMR-Build_261002/MMR_Database ./scripts/functionbay/fb_sim_restart.sh t1` |
| 중력 보상 주체 | **우리** (`sim_scenes.t1.motion.gravity_compensation`, `kp` 20000) |
| 시작 차트 | 우리 `rdfp_ready_t1` (이번 회차에 설치 — §2) |
| 대조 대상 | [MMR-Build_비교_결과_260929.md](MMR-Build_비교_결과_260929.md) §2 의 `t1` 열 (09-29) |
| 판정 | **A 21 · B 18 · C 10 모두 진행했고, 수집에 걸리는 결함은 없다.** 정지(A-17)가 사실상 사라졌다(개선). 카메라 주기는 빌드가 아니라 **이 머신의 화면 주사율**을 따른다(60 · 120 · 240 Hz 에서 8.7 · 9.1 · 9.5 Hz, §3.4) |
| 원자료 | `misc/fb_build_261002/` · stamp 원자료 `misc/fb_stamp/t1_20261204.json` |

## 1. 요약 — 직전(260929 t1)과 달라진 것

| 판정 | 항목 | 261002 | 260929 | 수집에 미치는 영향 |
|---|---|---|---|---|
| **개선** | A-17 주기적 정지 | `fb_stall_when` **0회**, `fb_checkup` 0.32~0.40 s 공백 **1회** | 5회 · 1회 약 1.6 s · 34 s 주기 | 영상 공백 · 실시간 무반응이 없어진다. A-10 · A-11 · C-4 · C-10 이 함께 좋아졌다 |
| **환경** | A-4 카메라 주기 | **8.72 Hz** (stamp 간격 100 ms 와 116.7 ms 둘) | 9.63 Hz (정지 제외 10.07) | **mp4 의 fps 선언(10)보다 소스가 14 % 느리다.** 같은 날 260929 도 8.72 Hz — 빌드 변경이 아니다 (§3.4) |
| **변경** | A-6 손목 카메라 신설 | `RGBCamera_2` → `/camera_image_2/compressed` (`robotiq_85_base_link` 부착, 8.77 Hz) | 없음 | 아직 수집하지 않는다 |
| 환경 | A-15 `/clock` 주기 | 60.00 Hz | 72.14 Hz | 없다 (우리 스택은 `/clock` 을 쓰지 않는다). 같은 날 260929 도 60.00 Hz |
| 환경 (추정) | A-16 물체 TF 주기 | 20.6 Hz | 28.62 Hz | `/scene/objects` 의 원천 주기가 준다. 60 Hz 루프의 1/3 이라 같은 원인으로 보인다 (260929 로 재지 않았다) |
| 변경 의심 | B-6 · B-13 dead time | 팔 80.1 · 그리퍼 79.9 ms | 62.7 · 62.8 ms | +17 ms. τ 는 그대로 — §4 |

나머지 항목(게인 · 처짐 · 가동범위 · 한계 강제 · 그리퍼 · 파지 · peg-in-hole · 스택 통합)은 260929 와 같다.

## 2. 빌드 간 차이 — `t1` 에 걸리는 것

`diff -rq MMR-Build_260929/MMR_Database MMR-Build_261002/MMR_Database` (`.meta` 제외)에 걸린 파일:

| 파일 | 내용 |
|---|---|
| `ModelSystem/t1_ms.xml` | `RGBCamera_2`(prefab `RGBCamera`) 블록 추가 — `Transform Position="-3.25 -0.35 1.65" Rotation="0 120 0"` |
| `VariableModel/t1__RGBCamera_2_vm.xml` · `BlockParameter/t1__RGBCamera_2_bp.json` (신규) | `Attached Body="robotiq_85_base_link"` · 640×480 · `Publish_Frequency="10"` · 토픽 `/camera image 2`(실제 `/camera_image_2/compressed`) |
| `BlockSystem/t1_bs.json` | 위 카메라 등록으로 보인다 |
| `ModelSystem/r2_ms.xml` · `VariableModel/r2__RGBCamera_1_vm.xml` · `BlockParameter/r2__RGBCamera_1_bp.json` · `BlockSystem/r2_bs.json` | r2 카메라 — 이번 회차 범위 밖 |
| `Database/Database/` (신규 폴더) | 중첩된 폴더. 우리 쪽에서 쓰지 않는다 |

**같은 것** — 씬 형식(XML, 261125 의 json 형식이 아니다), `t1` 의 게인 · 접촉 3건 · 솔버 블록(`t1__SNU_1_vm.xml` step · `max_iter` · `con_margin`), 벤더 차트 `panda_peginhole_file.xml`(바이트 동일 — 우리 차트의 `q0` 를 고칠 필요가 없다).

**배포값이 되돌아온 것** (함정 9 · 17) — `t1__panda_robotiq_ref_1_vm.xml` 이 `Chart_File_Name="panda_peginhole_file"` · `Hz="10"` 으로 왔다.

### 우리 쪽에서 고친 것 (시뮬레이터 DB)

원본은 `MMR_Database/rdfp_backup_20261204/{r2,t1}__panda_robotiq_ref_1_vm.xml` 에 있다.

- `VariableModel/t1__panda_robotiq_ref_1_vm.xml` — `Chart_File_Name` `panda_peginhole_file` → `rdfp_ready_t1`, `Hz` `10` → `50`. BOM · CRLF 유지.
- `SignalChart/rdfp_ready_{r2,t1}.xml` — 설치(`scripts/functionbay/charts/` 원본). r2 의 vm.xml 은 고치지 않았다.
- ⚠️ `BlockParameter/t1__panda_robotiq_ref_1_bp.json` 의 `Hz` 는 **고치지 않았다** — 모델러로 씬을 저장하면 10 으로 되돌아갈 수 있다(함정 9).

시작 확인: `Player.log` 에 `Operation 로드: … Chart_File_Name=rdfp_ready_t1`, `BuildUserInputs` 경고 **0**, 솔버 연결 `127.0.0.1:10002`. 차트는 7.7 s 에 `ready` 에서 끝났다(`fb_wait_chart` 종료 코드 0).

## 3. 측정

### 3.1 A — 수동 관측

`fb_checkup.py 180` · `fb_stamp.py 180` · `fb_stall_when.py 180` 을 동시에 돌렸다. `fb_stamp` 첫 회는 세 토픽을 못 받아(함정 16) 버리고 단독으로 다시 돌렸다 — 재실행에서도 `/output/endeffector` 는 못 받아 그 값은 `fb_checkup` 으로 채웠다.

| # | 항목 | 261002 (12-04) | 260929 (09-29) | 판정 |
|:-:|---|---|---|---|
| A-1 | `/input/*` 구독자 | panda 1 · gripper 1 · ee 0 | 같음 | 같음 |
| A-2 | 팔 보고 주기 | 50.00 Hz (정지 제외 50.08) · stamp 간격 20 ms | 50.17 Hz (정지 제외 52.48) | 같은 대역. 정지 사이 과속이 없어졌다 |
| A-3 | 그리퍼 보고 주기 | 팔과 같은 틱 (8968 대 8969건) | 같음 | 같음 |
| **A-4** | 카메라 주기 | **8.72 Hz** · stamp 간격 중앙 116.65 ms (최소 100.0 · 최대 116.7) | 9.63 Hz (정지 제외 10.07) | **변경** |
| A-5 | `/output/endeffector` | 발행 (50 Hz) | 발행 | 같음 |
| A-6 | 메시지 타입 | 같음 + `/camera_image_2/compressed` | — | **변경** (손목 카메라) |
| A-7 · 8 | 이름 · 길이 | 채움 · 팔 7/7/7 · 그리퍼 6/6/6 | 같음 | 같음 |
| A-9 | stamp 기준 | 경과시간 (전 토픽) | 경과시간 | 같음 (회차 속성) |
| **A-10** | stamp 잔차 | **std 0.0107 s · p2p 0.109 s · R=1.28 백색잡음** | std 0.4395 s · p2p 1.65 s · R=0.066 톱니 | **개선** (정지 소멸의 결과) |
| **A-11** | stamp 진행률 | **1.00002** | 0.99923 | **개선** |
| A-12 | 카메라 형식 | jpeg · 24.2 KB · `camera_link` (손목 23.4 KB · 같은 `frame_id`) | jpeg · 25.9 KB | 같음. ⚠️ 두 카메라의 `frame_id` 가 같다 |
| A-13 | `camera_info` | 없음 | 없음 | 같음 |
| A-14 | QoS | 전 토픽 RELIABLE / VOLATILE (손목 카메라 포함) | 같음 | 같음 |
| A-15 | `/clock` | **60.00 Hz** · 경과시간 · 잔차 std 0.0140 s | 72.14 Hz | 변경 |
| A-16 | 물체 TF | `world → peg_round_16` 하나 · 역행 0 · 로봇 링크 미발행 · **20.6 Hz** | 28.62 Hz | 주기만 변경 |
| **A-17** | 주기적 정지 (0.3 s 초과 공백) | `fb_stall_when` (`/output/panda_joint`) **0회** · `fb_checkup` 토픽마다 1회 0.32~0.40 s (0.2 %) | **5회 · 8.0 s (4.4 %)** · 1회 약 1.6 s | **개선** — 수용 기준의 경계 |
| A-18 | 토픽 간 stamp 정합 (팔 기준) | 카메라 **+14.5 ms** · 그리퍼 −0.2 ms | +9.9 · −0.3 | 카메라 +4.6 ms (상수라 보정 가능) |
| A-19 | 제어 게인 | 팔 20000 / 2000 · 그리퍼 6축 200 / 20 — 우리 설정 일치 (종료 코드 0) | 같음 | 같음 |
| A-20 | 접촉 정의 | 3건 (구멍 · peg · 트레이), 강성 1e6 / 0 / 1e6, 마찰 0.35 / 0.15 / 0.35. 솔버 step 0.2 · 0.005 · `max_iter` 20 · `con_margin` 0.001 0.001 0.002. peg ↔ 탁자 없음 | 같음 | 같음 |
| A-21 | 관절 보고 묶음 | 1.87건/묶음 (1건 606 · 2건 4197 · 6건 1) · 묶음 간격 중앙 33.2 ms · p90 49.9 · 5 ms 미만 47 % | 1.75건 · 33.1 ms · 43 % | 같은 대역 |

A-4 의 시뮬레이터 측 stamp 간격이 116.7 ms 로 몰린다는 것은 **전송 손실이 아니라 시뮬레이터가 그 주기로 만든다**는 뜻이다(stamp 는 sim 시각). A-15 · A-16 이 함께 낮아졌고, 측정 중 WSL load average 는 1.2 였다(12코어).

### 3.2 B — 능동 확인

| # | 항목 | 261002 (12-04) | 260929 (09-29) | 판정 |
|:-:|---|---|---|---|
| B-1 · 2 | 명령 반응 · name 유무 | 7/7 · 이동률 100 % · name 유무 넷째 자리까지 동일 | 같음 | 같음 |
| B-3 | 정착 · 유지 (보상 안 얹음) | 1.5 s 안 수렴 · 15 s 불변 · joint4 −0.0010 | 같음 | 같음 |
| B-4 | 자세별 처짐 | 보상 OFF: `ready` j4 −0.0010 · `extended` 최대 0.0002 · `horizontal` j2 **−0.0026** j4 +0.0010 / 보상 ON: 세 자세 0.0000 | 같음 | 같음 |
| B-5 | 중력 중립축 | joint1 · joint7 세 자세 ±0.0000 | 같음 | 같음 |
| **B-6** | 팔 dead time (`fb_step.py 0.05 12 7`) | **80.1 ms** (57.2~101.9) · 12/12 유효 | 62.7 ms (42.0~80.1) · 11/12 | **+17 ms** |
| B-7 | 팔 시정수 τ | 202.0 ms (178.8~221.0) | 199.6 ms (178.7~201.9) | 같음 |
| B-8 | 추종 성능 (`extended`, 50 s) | 최적 lag 0.27 s · 평균 0.0043 · 최대 0.0461 rad · 무보정 최대 0.2531 | 0.24 s · 0.0035 · 0.0402 · 0.2317 | 조금 나쁘다 (B-6 과 같은 방향) |
| B-9 | 방향 의존 (±20 mm, 2회) | +20.00 / −20.00 mm · 차 0.00 mm (우리 보상) | 차 0.01 mm | 같음 |
| B-10 | 실효 가동범위 | j7+ +3.1500 (지령 +3.2171) · j4− −3.0718 (지령 −3.3916) | 같음 | 같음 |
| B-11 | 관절 한계 강제 (j4+) | +0.0698 에서 선다 (URDF 상한 +0.0873 안쪽) | 같음 | 같음 (강제) |
| B-12 | 그리퍼 개폐 | close 0.7250 (6축) · open 0.0001 · 빈손 \|eff\| 0.004~0.01 · 2사이클 동일 | 같음 | 같음 |
| **B-13** | 그리퍼 계단 응답 | dead **79.9** · τ 201.9 · 99 % **1023.0 ms** · 10/10 유효 | 62.8 · 190.7 · 944.6 ms · 9/10 | **+17 ms** (팔과 같은 폭) |
| B-14 | 파지 판정 | 빈손 0.010 → 파지 13.54 → 유지 끝 13.52 N·m | 0.010 → 13.58 → 13.52 | 같음 |
| B-15 | 복구 경로 | `ready` 복귀 최대 오차 0.0000 | 같음 | 같음 |
| B-16 | 파지 유지 (+78 mm · 30 s, `peg_tray`) | peg +78.0 mm · 간격 변화 0.01 mm · 되꽂기 밀림 −0.01 mm | 같음 | 같음 |
| B-17 | 수직 이동 중 말림 (+45 mm) | 말림 0.000 mm (이동 중 최대 \|dx\| 0.147) · 도달 0.00 mm | 같음 | 같음 (보상 작동) |
| B-18 | peg-in-hole 왕복 | tray→hole (−0.03, +0.02) · hole→tray (−0.18, +0.05) mm · 하강 11.1 · 11.0 s 각 1회 · 파지 오프셋 (−0.06, +0.04) · (+0.01, +0.07) mm | (−0.08, +0.05) · (−0.10, +0.03) · 11.0 · 11.1 s | 같음 |

재시도: B-12 의 첫 `open` 이 `No JointState received on /output/gripper_joint`(함정 16)로 명령 없이 끝났다. 그래서 다음 `close` 가 이미 닫힌 상태에서 시작됐으므로 close · open 한 사이클을 더 돌려 두 사이클을 채웠다.

### 3.3 C — 스택 통합

| # | 항목 | 261002 (12-04) | 260929 (09-29) | 판정 |
|:-:|---|---|---|---|
| C-1 | `readiness_gate` | `got 7 joint position(s)` · `Scene check passed: 6 gripper axes` · clean exit | 같음 | 같음 |
| C-2 | `joint_state_fusion` | `input provides joint names; using them as-is` · `panda_finger_joint1=0.04` 추가 · `stamp offset established: +1796392276.210 s (elapsed-since-start)` | 같음 | 같음 |
| C-3 | `/joint_states` (10 s) | 49.9 Hz · 8관절 | 53.5 Hz · 8관절 | 같음 (정지 사이 과속이 없어졌다) |
| **C-4** | `/joint_states` stamp | **벽시계** · 역행 0 · 간격 중앙 20.0 ms (**19~21 ms 98 %** · 16~19 ms 1 % · 13 ms 미만 0 %) · 수신보다 19.2 ms 앞섬 (0.2~37.1) | 벽시계 · 19~21 ms 69 % · 13 ms 미만 10 % · 8.8 ms 앞섬 | **개선** — 간격이 고르다 |
| C-5 | TF | `panda_link8` (+0.3070, −0.0000, +0.5903) · `grasp_center` z +0.4410 | 같음 | 같음 |
| C-6 | `/ee_pose` | 50.0 Hz · `panda_link0` | 같음 | 같음 |
| C-7 | `move_group` | `You can start planning now!` | 같음 | 같음 |
| C-8 | servo 경로 (+z 0.5 × 1 s) | 명령 28건 · tip **+47.3 mm** (옆 +0.3) · 복귀 0.0000 | 28건 · +51.5 mm (옆 +0.4) | 같은 대역 |
| C-9 | launch WARN/ERROR | 기동: ERROR 2 (octomap) · WARN 목록대로. **목록 밖 2줄** — `functionbay_scene_state` 의 `no transform 'panda_link0' -> 'peg_round_16'` · `0/1 object(s) resolved` (기동 직후 한 번, 이후 `/scene/objects` 정상). 사용 중: `Found empty JointState` 27 · `cartesian_interpolator` WARN 17 | ERROR 2 · WARN 8 | 같음 (새 2줄은 기동 경합) |
| **C-10** | 수집 계층 | `/target_joint_cmds` 1462건 / 29.0 s · 이름 7 · 벽시계 · 역행 0 · **stamp 만으로 dead 66.4 ms · τ 201.1 ms** (같은 회차 수신 기준 79.1 / 206.2) · 레코더 **366장 / 42.4 s (8.61 Hz)** · 드롭 0 · sidecar 역순 0 · 간격 중앙 116.6 ms (최대 132.3) · **0.5 s 공백 0회** | 1082건 / 21.5 s · 50.1 / 187.8 ms · 397장 / 40.9 s · 간격 98.2 ms · 0.5 s 공백 1회 | 같음 — 명령 · 관측 · 영상이 한 축. 영상 공백이 없어졌다 |

C-10 조건: `rdfp_collect backend:=panda_functionbay enable_image_viewer:=false image_recorder_output_dir:=/tmp/recordings_t1` (`/data/rdfp` 가 이 머신에 없다). 레코더는 `/camera_image_aligned/compressed` 를 RELIABLE 로 받아 `mjpeg` 무손실(`-c:v copy`)로 썼다. 로그의 `dropped 60 frames with frame_ts < start_ts` 는 에피소드 시작 전 대기열을 버린 것이라 드롭이 아니다.

### 3.4 카메라 주기 원인 가르기 (같은 날 추가 측정)

`misc/fb_build_261002/cam_rate_probe.py` 로 수신 건수와 sim stamp 간격을 쟀다.

| 조건 | 고정 카메라 | `/clock` | 관절 보고 |
|---|---|---|---|
| 261002 · 손목 카메라 **뺌** (`t1_ms.xml` 에서 `RGBCamera_2` 블록 삭제, 앱 재기동) · 120 s | **8.72 Hz** · 간격 116.7 ms (×939) · 100.0 ms (×119) | 60.00 Hz · 16.7 ms | 50.0 Hz |
| **260929** · 같은 날 · 같은 머신 · 120 s | **8.72 Hz** · 116.7 ms (×930) · 100.0 ms (×115) | 60.00 Hz · 16.7 ms | 10.0 Hz (그 DB 는 `Hz="10"`) |
| 261002 · 손목 카메라 복원 · 60 s | 8.70 Hz (손목 8.70 Hz) | 60.00 Hz | 50.0 Hz |
| 261002 · **화면 120 Hz** · 실행 중 전환 · 60 s | **9.15 Hz** · 108.3 ms (×452) · 116.7 (×79) · 100.0 (×17) | 48.48 Hz · 16.7 / 25.0 ms | 50.0 Hz |
| 261002 · **화면 120 Hz** · 앱 재기동 · 120 s | **9.08 Hz** · 108.3 ms (×759) · 116.7 (×279) · 100.0 (×51) | 50.09 Hz · 16.7 / 25.0 ms | 50.0 Hz |
| 261002 · **화면 240 Hz** · 앱 재기동 · 120 s | **9.52 Hz** · 104.2 ms (×903) · 108.3 (×221) · 112.5 (×15) | 49.88 Hz · 20.8 / 12.5 ms | 50.0 Hz |

- **손목 카메라는 원인이 아니다** — 빼도 8.72 Hz 다.
- **빌드도 원인이 아니다** — 09-29 에 9.63 Hz · `/clock` 72.14 Hz 였던 260929 가 오늘은 8.72 Hz · 60 Hz 다.
- **카메라 간격이 60 Hz 틱(16.67 ms)의 정수배다** — 116.7 = 7틱, 100.0 = 6틱. 10 Hz 지령(100 ms)이 60 Hz 프레임 루프에 걸려 대부분 7틱 뒤에 나간다. `/clock` 도 그 루프로 60 Hz 다.
- **화면 주사율이 지금 60 Hz 다** — Windows `Win32_VideoController`: RTX 4060 · 3840×2160 · `CurrentRefreshRate 60` (`MaxRefreshRate 240`). 앱이 vsync 로 프레임을 묶는 것으로 보인다. 두 빌드 모두 코드에서 `targetFrameRate` 를 설정하지만 값은 읽지 못했다.
- **주사율을 따라 움직였다 — 원인 확정.** 카메라 간격의 중앙값이 **100 ms + 화면 틱 1개**다: 60 Hz 116.7 (= 100 + 16.7) · 120 Hz 108.3 (= 100 + 8.3) · 240 Hz 104.2 ms (= 100 + 4.2). 카메라가 직전 발행 뒤 100 ms 가 **지난 다음 첫 화면 틱**에 나가는 것으로 읽힌다 — 그래서 100 ms 가 틱의 정수배여도(60 Hz 6틱) 한 틱 늦게 나간다.
- **앱의 렌더 속도(`/clock` 약 50 fps)는 카메라 주기를 정하지 않는다** — 120 · 240 Hz 에서 `/clock` 이 약 50 Hz 로 같았는데 카메라는 9.08 → 9.52 Hz 로 올랐다. 240 Hz 에서 렌더 속도가 병목일 거라는 우리 예상(9.1~9.2 Hz)은 틀렸다.
- **이 방식으로는 주사율을 올려도 10 Hz 에 닿지 않는다** — 늘 한 틱이 붙는다(240 Hz 의 이론값 9.6 Hz, 실측 9.52). 근본 해결은 벤더가 직전 발행 기준이 아니라 **고정 시각표(누적 100 ms)**로 내는 것이다. 09-29 의 `/clock` 72 Hz 가 어떤 조건이었는지는 모른다.

## 4. 남은 일

1. **mp4 의 fps 선언과 카메라 실측이 14 % 어긋난다.** 레코더는 프로파일 `camera.fps`(10)로 CFR mp4 를 쓰는데 소스가 8.6 Hz 라 **42.4 s 녹화가 36.6 s 영상**이 된다. 데이터셋은 sidecar stamp 로 시각을 읽으므로 학습 데이터의 시간축은 맞지만, 사람이 영상을 볼 때 1.16배 빠르게 재생된다(`ffprobe`: `r_frame_rate=10/1`, `nb_frames=366`). 260929 에서는 9.6 대 10 이라 무시할 만했다. 손목 카메라는 원인이 아니다(§3.4). 선택지: 화면 주사율 조정(2) / 벤더 요청 / 프로파일 `camera.fps` 조정.
2. **A-4 의 원인 — 확인됐다** (§3.4). 카메라 간격 = 100 ms + 화면 틱 1개다(60 · 120 · 240 Hz 에서 8.7 · 9.1 · 9.5 Hz). 벤더에 **직전 발행 기준이 아니라 고정 시각표(sim 시각 0, 100, 200 ms …)로 카메라를 내는 것**을 요청한다 — [요청 목록 B-10](../docs/backends/functionbay/펑션베이_요청_목록.md#b-10)(2026-12-05 재개, 미발송). 그 전까지는 수집 머신을 **240 Hz** 로 두는 것이 가장 가깝다(9.5 Hz). 그 전까지는 수집 전에 주사율을 기록하고, 프로파일 `camera.fps` 를 실측에 맞출지 정한다.
3. **벤더 요청 A-5(정지)를 닫을지** — 수용 기준(0.3 s 초과 공백 0회)에 `fb_checkup` 의 0.32~0.40 s 한 번이 걸린다. 260929 의 1.6 s 정지와는 규모가 다르다. 다른 회차에서 한 번 더 180 s 를 재고 정한다. ⚠️ **정지 소멸이 빌드 개선인지도 아직 모른다** — 카메라 주기가 빌드가 아니라 환경을 따랐으므로(§3.4), 같은 날 260929 로 `fb_stall_when.py 180` 을 재서 그쪽에도 정지가 없으면 이것도 환경 차이다. 벤더에 알리기 전에 이것부터 가른다.
4. **dead time +17 ms (B-6 · B-13)** — 관절 보고 묶음 간격(33 ms)의 절반으로 측정 해상도 안쪽이다. τ 는 그대로이므로 제어가 아니라 파이프라인 성분이다. 다음 회차에서 다시 재 본다.
5. **손목 카메라를 수집할지** — 두 카메라의 `frame_id` 가 모두 `camera_link` 다. 수집에 넣으려면 `frame_id` 분리를 벤더에 요청하거나 우리 쪽에서 재stamp 노드에 frame 을 붙여야 한다.
