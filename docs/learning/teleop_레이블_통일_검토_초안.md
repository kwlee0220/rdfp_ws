# teleop · leader-follower 데이터의 학습 레이블 — 트윈 연산과 통일하는 방안 (검토 초안 2판)

| 항목 | 내용 |
|---|---|
| **문서 상태** | 임시 검토 초안 (2026-12-10, 2차 검토 반영 및 재구성 · 2026-12-11 사실 대조 보정 · 적재 경로 C 확정 · P1b · P1a 구현) — 전체 방안은 미확정 |
| **채택 시 후속 조치** | [결정_기록.md](결정_기록.md) · [미구현_목록.md](미구현_목록.md)로 이관 후 본 문서 삭제 |
| **현행 레이블 정본** | [학습_샘플_사양.md](학습_샘플_사양.md) §4.2 (`PlanLabel`, R1 · R2 기반) |
| **관련 코드** | `rdfp/dataset/export/{motion_label,servo_stream,command_label,writer,observation,lerobot_v3}.py`, `rdfp/dataset/db/plan_replayer.py`, `robot_control/moveit/target_joint_cmds_publisher.py`, `robot_control/isaac/servo_command_bridge_node.py` |

> **핵심 질문**
> 현재 모방 학습 데이터셋은 트윈 연산이 생성하는 관절-계획 레이블(`plan-exec`, R1·R2 기반 `plan(τ)`)로 구축된다.
> `teleop_keyboard`나 `teleop_mirror`(leader-follower)로 수집한 시연 데이터를 학습에 활용하려면 무엇이 추가로 필요한가? 현행 `PlanLabel`을 그대로 적용할 수 있으며, 트윈 연산과 teleop의 레이블 생성 방식을 하나로 통일할 수 있는가?
>
> **결론 요약**
> 현행 파이프라인을 그대로는 적용할 수 없다. 대신 **레이블 평가 함수는 `PlanLabel` 하나로 통일하고, `Operation`을 생성하는 입력 경로만 두 갈래로 분리**하는 방안을 제안한다.
> - **트윈 연산 (현행):** 녹화 시점에 발행되는 R1(`motion/trajectory`) · R2(`motion/event`)에서 `Operation`을 구성한다.
> - **teleop · leader-follower (추가):** `moveit_servo` 전용 출력 직후에 **설정값 기록 노드**를 두어 `/servo_setpoints` 스트림을 녹화하고, `export` 단계에서 에피소드 시간 창에 맞춰 연속 구간별로 `Operation`을 생성한다.
>
> 초안 1판에서 검토했던 "녹화 시점에 servo 출력을 고정 길이 조각 R1·R2로 발행하는 방식"은 에피소드 경계와 조각 경계에서 레이블 왜곡을 일으키므로 기각하였다(§3).

## 목차

1. [배경 및 현황 분석: 현행 방식을 그대로 쓸 수 없는 이유](#1-배경-및-현황-분석-현행-방식을-그대로-쓸-수-없는-이유)
2. [레이블 통일 아키텍처: 레이블 함수는 하나, 입력 경로는 둘](#2-레이블-통일-아키텍처-레이블-함수는-하나-입력-경로는-둘)
3. [기각한 대안: 녹화 시점에 분할한 조각 R1·R2](#3-기각한-대안-녹화-시점에-분할한-조각-r1r2)
4. [추가 구현 및 선결 과제 (우선순위 순)](#4-추가-구현-및-선결-과제-우선순위-순)
5. [레이블 통일 후에도 남는 데이터 분포 차이](#5-레이블-통일-후에도-남는-데이터-분포-차이)
6. [향후 실행 계획 (제안)](#6-향후-실행-계획-제안)
7. [부록 A. 검토 이력](#부록-a-검토-이력)

---

## 1. 배경 및 현황 분석: 현행 방식을 그대로 쓸 수 없는 이유

### 1.1 제어 경로의 차이 (R1·R2 미생성)

관절-계획 레이블 `plan(τ)`(`PlanLabel`)은 실행 궤적 **R1**(`/motion/trajectory`)과 연산 이벤트 **R2**(`/motion/event`)만을 입력으로 삼는다. 그러나 이 두 채널은 **MoveGroup 클라이언트**(JTC는 goal 전송 직전의 `MoveGroupJtcClient._begin_motion`, JGPC는 `TrajectoryStreamer.stream`)에서만 발행된다([실행_궤적_채널_구현.md](실행_궤적_채널_구현.md), [학습_샘플_사양.md](학습_샘플_사양.md) §2.1).

반면 `teleop_keyboard`와 `teleop_mirror`(`teleop_retarget` → `follower/target_pose` → `ee_twist_node`)는 모두 `moveit_servo`로 수렴하며 MoveGroup 클라이언트를 거치지 않는다. 따라서 teleop 에피소드에는 R1·R2 메시지가 단 한 건도 기록되지 않는다.

```mermaid
flowchart LR
    subgraph Twin["트윈 연산 경로 (현행)"]
        direction LR
        T1["robot_twin / MoveGroupClient<br/>(JTC · TrajectoryStreamer)"]
        T1 -->|명령| CTRL1["컨트롤러 / 시뮬레이터"]
        T1 -.->|"R1 (motion/trajectory)<br/>R2 (motion/event)"| DB1[("PostgreSQL DB")]
    end

    subgraph Teleop["teleop · leader-follower 경로 (현행)"]
        direction LR
        K["teleop_keyboard"] --> SV["moveit_servo"]
        L["teleop_retarget<br/>→ ee_twist_node"] --> SV
        SV -->|Isaac: JointTrajectory<br/>FB: Float64MultiArray → bridge| CTRL2["컨트롤러 / 시뮬레이터"]
        SV -.->|"R1 · R2 미발행"| X["(기록 없음)"]
    end
```

### 1.2 R1이 없는 에피소드의 export 동작과 해결 현황

R1이 없는 에피소드를 `joint_plan` 레이블로 export할 때, 기존에는 관절 순서가 이미 확보된 경우 `PlanLabel.at()`이 에피소드 전 구간에서 `initial_positions`(시작 자세)를 반환하여 **"전 구간 정지"라는 잘못된 레이블이 정상 데이터처럼 저장되는 조용한 실패**가 발생할 수 있었다.

이 문제는 **2026-12-10 구현으로 차단**되었으며(§4.2), 현행 R1 기반 `joint_plan`의 동작은 다음과 같다. *(teleop 전용 데이터셋의 관절 순서 추론 확장은 §2.5에서 다룬다.)*

| 상황 | 기존 동작 | 현재 동작 (2026-12-10 구현 후) |
|---|---|---|
| 첫 에피소드에 R1이 없고 `--arm-joints` 미지정 | `default_arm_joints`가 `ExportError`로 중단 | 관절명이 있는 첫 R1에서 순서를 추론하고, R1 없는 에피소드는 `no_usable_operation`으로 제외 (추론할 R1 관절명이 없으면 `ExportError`) |
| `--arm-joints`를 명시적으로 지정 | 관절 순서 추론을 건너뛰어 통과 → ⚠️ **조용한 실패** | `PlanLabel.usable_operations == 0`을 감지하여 `no_usable_operation`으로 제외 |
| 첫 에피소드에만 R1이 있고 이후 에피소드에 없음 | 첫 에피소드에서 관절 순서를 확정하므로 통과 → ⚠️ **조용한 실패** | 에피소드마다 `usable_operations`를 검사하여 R1 없는 에피소드를 `no_usable_operation`으로 제외 |

### 1.3 대안 검토: L3(`--label joint_command`)를 통일 레이블로 쓰지 않는 이유

관절-명령 레이블(`CommandLabel`, `/target_joint_cmds`, L3)은 컨트롤러로 전달되는 명령을 수집하므로 servo 출력도 포함해 당장 export가 가능하다. 그러나 다음 세 가지 이유로 트윈·teleop 통일 레이블로는 적합하지 않다.

1. **백엔드별 구독 위치와 보간 단계의 불일치:** `target_joint_cmds_publisher`는 모든 스택의 `header.stamp`를 **수신 timestamp**(DDS 전달 지연 포함)으로 재기록한다. 더 큰 문제는 `rdfp_collect.launch.py`의 `_backend_defaults()`가 백엔드 프로파일에 따라 컨트롤러 앞단 또는 뒷단 토픽을 선택적으로 구독하기 때문에, 같은 `/target_joint_cmds`라도 백엔드마다 기록되는 신호의 성격이 다르다는 점이다.

| 백엔드 | L3 구독 토픽 | 위치 | 트윈 연산 기록 내용 | servo 기록 내용 |
|---|---|:-:|---|---|
| `panda_mock` | `/panda_arm_controller/joint_trajectory` | 컨트롤러 **앞** | `JointTrajectory`의 **마지막 경유점 1개** | 약 34 ms마다 단일점 |
| `panda_mock_jgpc` | `/panda_arm_controller/commands` | 컨트롤러 **앞** | 스트리밍된 각 명령점 | 각 명령점 |
| `panda_isaac` | `/isaac/arm_command` | 컨트롤러 **뒤** | **JTC 보간 출력 (100 Hz)** | **JTC 보간 출력 (100 Hz)** |
| `panda_functionbay` | `/input/panda_joint` | 시뮬레이터 입력 | `TrajectoryStreamer` 선형 **50 Hz** (+ 중력 보상) | `servo_command_bridge` 출력 (보상 없음) |

2. **펑션베이의 중력 보상 오프셋 불일치:** 우리 쪽 보상을 쓰는 펑션베이 씬(`t1`)에서는 트윈(JGPC) 경로 명령에 중력 보상 오프셋(`−τ_g / Kp`)이 더해지는 반면, servo 경로에는 보상이 없어 같은 자세라도 출처에 따라 명령값이 갈린다([열린_결정.md](열린_결정.md) R8.9). **벤더가 `t1` 솔버에서 보상하도록 요청해 해소하기로 했다**(2026-12-11, §4.3).
3. **출처 구분 불가:** 트윈 명령과 servo 명령이 동일한 `/target_joint_cmds` 토픽에 합쳐지므로, 적재 이후에는 어느 출처에서 발생한 명령인지 분리할 수 없다.

---

## 2. 레이블 통일 아키텍처: 레이블 함수는 하나, 입력 경로는 둘

### 2.1 통일된 레이블의 정의

R1이 기록하는 L2의 본질은 "MoveIt이 생성한 계획"이라는 출처 자체가 아니라, **컨트롤러 보간과 중력 보상 적용 이전에 컨트롤러로 전달된 목표 관절 설정값 시퀀스**다. `moveit_servo`의 출력 역시 정확히 동일한 추상화 계층에 위치한다(Isaac: JTC로 전달되는 단일점 `JointTrajectory`, FunctionBay: `/servo_node/commands` → `servo_command_bridge`).

따라서 두 출처의 레이블을 다음과 같이 하나로 정의하고, 평가는 현행 `PlanLabel`이 일괄 담당한다.

> **통일 레이블 정의:** timestamp `τ`에서 컨트롤러가 추종하도록 지시받은 목표 관절 자세 (`plan(τ)`)

### 2.2 전체 데이터 흐름 및 두 입력 경로 비교

```mermaid
flowchart LR
    subgraph Twin["갈래 1: 트윈 연산 (현행)"]
        MG["MoveGroupClient"] -->|"R1 (motion_trajectories)<br/>R2 (motion_events)"| DB_R[("DB: motion_*")]
        DB_R --> LO["load_operations()"]
    end

    subgraph Teleop["갈래 2: teleop · leader-follower (추가)"]
        SV["moveit_servo"] -->|"servo 전용 토픽<br/>(Isaac: /servo_node/joint_trajectory<br/>FB: /servo_node/commands)"| REC["설정값 기록 노드<br/>(robot_control)"]
        REC -->|"Isaac: relay → JTC<br/>FB: servo_command_bridge"| CTRL["컨트롤러 / 시뮬레이터"]
        REC -->|"/servo_setpoints<br/>(JointState, header.stamp = target_stamp)"| DB_J[("DB: joint_states<br/>(topic_id 구분)")]
        DB_J --> SO["stream_to_operations()<br/>(에피소드 창 · 공백 분할)"]
    end

    LO -->|"list[Operation]"| MERGE["통합 Operation 목록<br/>(출처 간 중첩 검사)"]
    SO -->|"list[Operation]"| MERGE
    MERGE --> PL["PlanLabel<br/>(at · chunk)"]
    PL --> OUT[".npz / LeRobot v3<br/>episodes.jsonl · manifest.json"]
```

| 구분 | 트윈 연산 (현행) | teleop · leader-follower (추가) |
|---|---|---|
| **녹화 단위** | R1 · R2 (연산당 1건) | **servo 설정값 스트림** (설정값당 메시지 1건, 관절명 포함) |
| **에피소드 배정 기준 timestamp** | R1의 `header.stamp` = 연산 시작 timestamp `t0` | `header.stamp` = 경유점 목표 timestamp(`target_stamp`, §2.3.3) |
| **레이블 평가 timestamp** | `t0 + time_from_start` | 배정과 **같은** `header.stamp` (별도 필드 없음, §2.3.2) |
| **`Operation` 생성 시점** | 녹화 시점 (발행자) | **`export` 시점** — 에피소드 창 내 스트림을 연속 구간별로 `Operation`화 (§2.4) |
| **경유점 보간 방식** | 3차 Hermite (속도 포함 시) 또는 선형 | 선형 보간 (속도 미포함) |
| **레이블 평가 함수** | `PlanLabel` | **동일한 `PlanLabel`** (두 갈래의 `Operation`을 통합 입력) |

**참고: `Operation` 자료형 (`rdfp/dataset/export/motion_label.py`)**

`PlanLabel`이 입력으로 받는 "팔을 움직인 연산 1건"의 표준 구조체다. 현행 트윈 경로에서는 `load_operations(conn, episode_id)`가 `motion_trajectories`(R1)와 `motion_events`(R2)를 `operation_id`로 LEFT JOIN하여(궤적 기준) 생성한다.

| 필드 | 의미 | 트윈 경로 출처 | servo 스트림 경로 출처 |
|---|---|---|---|
| `t0` | 궤적 0초에 해당하는 절대 timestamp | R1 `header.stamp` | 구간의 첫 `target_stamp` |
| `joint_names` | 경유점의 관절 순서 | R1 `joint_names` | `/servo_setpoints` 관절명 |
| `waypoints` | 경유점 목록 (상대 시간, 관절값, 속도) | R1 궤적 경유점 | 구간 내 설정값들 (속도 미포함) |
| `end` | 실제 종료 절대 timestamp (`t0 + truncated_at`) | R2 *(부재 시 궤적 끝 가정)* | 구간의 마지막 `target_stamp` |
| `result` | 연산 상태 (`succeeded` / `aborted` / `failed`) | R2 실행 결과 | `succeeded` (유효한 설정값으로 레이블을 생성할 수 있음을 표시) |
| `operation_id` | R1·R2 연결 및 진단 식별자 | 두 채널 공통 UUID | 생성 구간 ID |
| *(추가)* `source` | 연산 출처 구분 (`twin` / `servo`) | `twin` | `servo` (출처 간 중첩 감지용, §2.4) |

servo의 `result`는 export가 `Operation`을 만들 때 부여하는 값이다. 컨트롤러의 추종 여부는 관절 관측으로 확인하고, 작업 성공 여부는 별도의 에피소드 `outcome`으로 기록한다(§4.4).

**`Operation`을 녹화 시점이 아닌 `export` 단계에서 생성하는 이유:**
에피소드의 정확한 시작·종료 경계를 아는 단계는 `export`(및 적재)뿐이다. 녹화 시점에 구간을 절단하려면 기록 노드가 `/session`을 구독해야 하지만, 제어 계층(`robot_control`) 노드는 계층 경계 규칙(`test_layer_boundary.py`)상 세션을 알 수 없다. 스트림 형태로 녹화해 두면 기록 노드는 세션을 몰라도 되며, 모든 경계 처리와 진단을 `export` 한 곳에 집중시킬 수 있다.

### 2.3 설정값 기록 노드 설계 및 타임스탬프 규약

**설정값 기록 노드**는 `moveit_servo`가 출력하는 관절 설정값을 수신해 적재·export 규격에 맞는 `/servo_setpoints`로 재발행하는 어댑터 노드다. 백엔드별 명령 형식을 통일하는 `target_joint_cmds_publisher`와 유사하되, 이를 `moveit_servo` 출력 직후에 배치한다.

**`moveit_servo` 원본 출력을 그대로 rosbag에 녹화하지 않고 기록 노드를 두는 이유 (5가지):**

1. **에피소드 배정 기준 timestamp 확보:** 적재는 `header.stamp`로 에피소드를 배정하는데, FunctionBay 출력(`Float64MultiArray`)에는 header가 없고 Isaac `JointTrajectory`는 stamp가 `0`일 수 있다. 기록 노드가 세션과 동일한 ROS 시계로 계산한 목표 timestamp를 `header.stamp`에 기입한다.
2. **레이블 목표 timestamp(`target_stamp`) 산출:** 경유점 평가 timestamp는 백엔드마다 계산 방식이 다르다(Isaac `stamp + time_from_start`, FunctionBay 수신 timestamp). 기록 노드가 이를 계산해 `header.stamp` 하나에 싣는다 — 에피소드 배정과 레이블 평가가 같은 값을 쓴다(§2.3.2 선택지 C).
3. **관절명 보완:** `Float64MultiArray`에는 관절 이름이 없으며, 이름 없는 관절 데이터는 export(`load_joint_series`)가 거부한다. 기록 노드가 설정된 관절 순서로 이름을 채운다.
4. **백엔드 형식 통일:** `JointTrajectory`와 `Float64MultiArray`를 `/servo_setpoints`(`sensor_msgs/JointState`) 단일 형식으로 통일한다. 기존 `JointStateWriter`와 `load_joint_series`를 그대로 쓰고 `stream_to_operations()`는 1벌로 유지한다.
5. **servo 명령만 선별:** Isaac은 기존 JTC 입력 토픽에 재생·추론 명령도 혼입되므로, servo 전용 토픽을 받아 relay하는 구조로 순수 servo 명령만 기록한다. FunctionBay는 servo 전용 토픽이 이미 있어 그것을 구독만 한다(§2.3.1).

#### 2.3.1 servo 출력 채널 분리 (Isaac: relay · FunctionBay: 탭 구독)

현재 Isaac 프로파일에는 `servo.command_out_topic`이 설정되어 있지 않아 `moveit_servo`가 JTC 입력 토픽(`/panda_arm_controller/joint_trajectory`)으로 직접 발행한다. 그러나 이 토픽은 여러 노드가 공유하므로 그대로 구독하면 비-servo 명령이 오염되어 들어온다.

| 공유 토픽의 다른 발행자 | 메시지 형태 |
|---|---|
| 재생 GUI `measured` (`JointCommandSink`) | 단일점 |
| 재생 GUI `plan-exec` (`JointTrajectoryRunner`) | 트윈 연산은 **다중점** 궤적, servo 연산은 단일점 순차(2026-12-12) |
| `target_joint_cmds_executor` (재생 launch) | 단일점 |
| 추론기 배치 어댑터 | 단일점 |

따라서 FunctionBay(`/servo_node/commands` → `servo_command_bridge`)와 동일하게 servo 전용 토픽을 분리한다.

```mermaid
flowchart LR
    subgraph Before["기존 구조 (채널 공유 → 오기록 위험)"]
        SV1["moveit_servo"] --> JTC1["/panda_arm_controller/joint_trajectory"]
        OT1["재생 GUI · 추론기"] --> JTC1
    end

    subgraph After["변경 구조 (전용 토픽 + relay)"]
        SV2["moveit_servo"] -->|"/servo_node/joint_trajectory<br/>(servo 전용)"| REL["설정값 기록 노드<br/>(relay 겸임)"]
        REL -->|"원본 그대로 전달"| JTC2["/panda_arm_controller/joint_trajectory"]
        REL -->|"기록용 발행"| SP["/servo_setpoints"]
        OT2["재생 GUI · 추론기"] --> JTC2
    end
```

- **프로파일 설정:** Isaac 프로파일에 `servo.command_out_topic: /servo_node/joint_trajectory`를 추가한다. *(⚠️ 프로파일의 servo 키는 `moveit_servo.` 접두사 없이 적는다 — launch 헬퍼가 내부적으로 병합함.)*
- **기동 위치 및 시계:** Isaac에서 기록 노드는 teleop의 필수 제어 경로(relay)를 겸하므로 `rdfp_collect`가 아니라 **제어 스택 launch(`panda_isaac`)**가 기동한다(수집 계층 없이 teleop만 실행할 때도 필요). 패키지 위치는 `robot_control`이며, 백엔드 프로파일의 `use_sim_time`(Isaac `true`)을 반드시 전달한다. `use_sim_time`을 누락하면 `header.stamp`가 벽시계로 찍혀 적재 단계에서 에피소드 시간 창 밖으로 판정되어 **오류 없이 전량 폐기**된다.
- **트레이드오프:** relay 홉이 하나 추가되어 지연이 소폭 늘어나고 relay 미기동 시 teleop이 동작하지 않지만, 즉각 인지되는 실패(fail-fast)가 조용한 데이터 오염보다 안전하다. relay 지연은 §4.1의 1단계에서 실측한다.

##### FunctionBay: relay 없이 탭 구독

FunctionBay는 servo 전용 토픽이 **이미 분리되어 있다.** 프로파일의 `servo.command_out_topic: /servo_node/commands`(`Float64MultiArray`)를 `servo_command_bridge`가 받아 `/input/panda_joint`(`JointState`)로 옮기며, `/servo_node/commands`의 발행자는 servo뿐이다. 트윈(`TrajectoryStreamer`) · 재생 GUI · `fb_*` 스크립트가 공유하는 토픽은 그 아래의 `/input/panda_joint`다. 따라서 기록 노드는 `/servo_node/commands`에 구독자를 하나 더 붙이기만 하면 되고, 제어 경로에 relay를 끼우지 않는다.

```mermaid
flowchart LR
    subgraph Before["기존 구조 (전용 토픽 이미 분리됨)"]
        SV1["moveit_servo"] -->|"/servo_node/commands<br/>(Float64MultiArray, servo 전용)"| BR1["servo_command_bridge"]
        BR1 --> IN1["/input/panda_joint<br/>(JointState)"]
        OT1["트윈 TrajectoryStreamer<br/>재생 GUI · fb_* 스크립트"] --> IN1
        IN1 --> SIM1["시뮬레이터"]
    end

    subgraph After["변경 구조 (탭 구독 추가, relay 없음)"]
        SV2["moveit_servo"] -->|"/servo_node/commands"| BR2["servo_command_bridge<br/>(보상 없음 — t1 도 벤더 보상으로, P2)"]
        SV2 -->|"/servo_node/commands<br/>(같은 토픽 추가 구독)"| REC["설정값 기록 노드<br/>(보상 전 값 · 벽시계 · 브리지와 같은 관절 순서)"]
        REC -->|"기록용 발행"| SP["/servo_setpoints"]
        BR2 --> IN2["/input/panda_joint"]
        OT2["트윈 · 재생 GUI · fb_* 스크립트"] --> IN2
        IN2 --> SIM2["시뮬레이터"]
    end
```

- **제어 경로 밖:** 기록 노드가 죽어도 teleop은 계속 동작하고 기록만 빠진다. 그래서 Isaac처럼 제어 스택 launch에 둘 이유는 약하며 `rdfp_collect`에서 기동해도 된다. 대신 기록 누락이 **증상 없이** 일어나므로, 기록 노드 동작 여부를 수집 전 점검 항목에 넣는다.
- **보상 전 값:** P2(§4.3)는 벤더가 솔버 안에서 보상하는 방식으로 하기로 했다(2026-12-11). 그러면 우리 쪽 servo 경로 어디에도 오프셋이 없어 기록 노드가 받는 값이 곧 보상 전 값이다(§2.3.2, R1과 같은 규약). 방침이 바뀌어 브리지에 보상을 넣게 되더라도 기록 노드는 브리지 입력을 받으므로 보상 전 값 기록은 구조적으로 유지된다. `/input/panda_joint`를 기록하면 트윈 명령(우리 보상 씬에서는 보상 후 값)이 함께 섞이므로 그 토픽은 쓰지 않는다.
- **시계:** FunctionBay 프로파일은 `use_sim_time: false`이고 `/joint_states`도 `joint_state_fusion`이 벽시계 축에 정렬한다. 기록 노드도 프로파일의 `use_sim_time`을 그대로 따른다 — Isaac처럼 `true`를 넘기면 안 된다.
- **관절 순서:** `Float64MultiArray`에는 관절명이 없어 배열 순서가 계약이다. 독립 노드로 만들든 브리지에 기록용 발행을 덧붙이든, 브리지와 **같은 설정값**에서 순서를 읽어야 이름이 조용히 어긋나지 않는다(§2.3.3).

#### 2.3.2 출력 스키마 및 DB 적재 경로 (확정: 선택지 C, 2026-12-11)

`/servo_setpoints`는 관절명 · 관절 위치와 timestamp를 담아 `config/recording_topics.list`에 등록한다. DB 적재 경로는 아래 세 대안 중 **C로 확정했다**(2026-12-11). export 쪽(P1b)은 이 규약으로 구현되어 있다.

| 선택지 | 구현 내용 | 장점 / 트레이드오프 |
|---|---|---|
| **A. 전용 메시지 + writer + 테이블** | `rdfp_msgs`(별도 저장소)에 `header.stamp`(수신)와 `target_stamp`(목표)를 함께 담는 메시지 추가, `sql/schema.sql`에 전용 테이블, `db/writers/`에 writer 추가 | 수신 timestamp를 진단용으로 보존 / 구현량이 가장 많고 스키마 변경이라 기존 DB에 `init-db` 재실행 필요. 배정(수신)과 평가(목표)가 갈려 §2.3.4의 경계 비대칭이 생긴다 |
| **B. JSONB 동적 매핑** | A의 메시지를 `rdfp mapping register`로 등록해 `payload` JSONB 단일 컬럼에 저장 | DB 스키마 변경 불필요 / 동적 매핑은 registry에 없는 타입을 담는 길이라 레이블 핵심 입력에 맞지 않는다. export가 JSONB에서 추출하는 별도 경로가 필요하고, 등록 시점의 `.msg` 지문이 바뀌면 적재 거부 |
| **C. `sensor_msgs/JointState` 재사용 (권장)** | `header.stamp`에 **목표 timestamp(`target_stamp`)** 를 싣는다. 새 메시지 · 테이블 · writer 없음 | 기존 `JointStateWriter`가 `joint_states` 테이블에 `topic_id`로 구분해 적재하고, export는 `load_joint_series(conn, episode_id, '/servo_setpoints')`로 읽는다 — `/target_joint_cmds`(L3)와 같은 경로다. 이름 없는 행은 기존 검사가 거부한다. 배정과 평가가 같은 timestamp라 경계 비대칭이 사라진다(§2.3.4) / **수신 timestamp를 잃는다** |

**C의 대가 — 수신 timestamp:** FunctionBay는 목표 = 수신이라 잃는 것이 없다. Isaac은 목표와 수신의 차이(relay · DDS 지연)를 잃는데, 레이블에는 쓰지 않는 진단값이므로 §4.1의 1단계에서 servo 원본 토픽을 함께 녹화해 한 번 잰다. 수신 timestamp가 레이블 품질 진단에 계속 필요하다고 판단되면 A로 바꾼다.

- **기록 전용 토픽:** `/servo_setpoints`는 명령 채널이 아니다. 어떤 노드도 이를 명령으로 구독하지 않으며, `velocity`는 비워 둔다(측정 · 명령 속도로 오해하지 않게). `joint_states` 테이블의 행 수 요약(`stats` · `db_inspect`)에 함께 잡히므로 토픽별로 본다.
- **테스트 주의:** A · B를 택하면 writer 테스트는 반드시 **실제 `rdfp_msgs` 타입**으로 작성한다. 스텁(`SimpleNamespace`)으로 테스트하면 `GripperCommandWriter` 사례처럼 `getattr` 기본값이 필드명 오타를 은폐해 빈 값만 적재되는 결함을 놓칠 수 있다. C는 writer를 새로 쓰지 않으므로 기록 노드가 내는 `JointState`(이름 · 위치 길이 · stamp)를 시험한다.
- **보상 전(pre-compensation) 값 기록:** 기록 노드는 반드시 **보상 전 값**을 기록한다(R1과 동일 규약). P2를 벤더 보상으로 해결하면(§4.3) 우리 쪽에 보상이 없어 저절로 성립한다. 우리 쪽 servo 경로에 보상을 넣는 방향으로 바뀌어도 이 규약은 그대로다.

#### 2.3.3 백엔드별 `target_stamp` 및 관절명 규약

**에피소드 배정과 레이블 경유점 평가 모두 목표 timestamp(`target_stamp`)를 쓰며, 이를 `/servo_setpoints`의 `header.stamp`에 싣는다**(§2.3.2 선택지 C). 아래 표는 `target_stamp`의 산정 규칙이다.

| 백엔드 | servo 원본 출력 | `target_stamp` 산정 규칙 | 관절명 채움 | 확인 · 유의 사항 |
|---|---|---|---|---|
| **Isaac** | `trajectory_msgs/JointTrajectory` (단일점, `/servo_node/joint_trajectory`) | `원본 header.stamp + points[0].time_from_start`<br/>*(원본 stamp가 `0`이면 기록 노드 수신 timestamp를 기준으로 사용)* | 메시지의 `joint_names` 그대로 사용 | 목표와 수신의 차이(relay · DDS 지연)는 기록하지 않으므로 §4.1의 1단계에서 한 번 잰다. 연속 명령 갱신 시 `open_loop_control: true` JTC의 실제 보간 동작을 실측 확인(§4.1). **경유점이 2개 이상인 메시지는 servo 출력이 아니므로 기록하지 않고(relay는 그대로 전달) 노드가 경고 로그로 센다** |
| **FunctionBay** | `std_msgs/Float64MultiArray` | **기록 노드 수신 timestamp** *(원본에 stamp · `time_from_start` 부재)* | `servo_command_bridge`와 동일한 설정 관절 순서 | 수신 timestamp를 목표 timestamp로 대체했다는 사실을 데이터셋 metadata에 명시 |

#### 2.3.4 에피소드 시작 · 종료 경계 처리

선택지 C에서는 적재가 `header.stamp`(= 목표 timestamp)로 `[start, stop)` 창에 배정하고 export도 같은 값으로 레이블을 평가하므로, **설정값은 목표 timestamp가 속한 에피소드에 들어간다.** 배정과 평가가 갈리지 않아 경계가 대칭이다.

```text
  [시작 경계: 20.000 s]                          [종료 경계: 10.000 s]
  수신(19.990) ──▶ 목표(20.024)                  수신(9.980) ──▶ 목표(10.014)
     │                                              │
     ▼                                              ▼
  에피소드 N에 배정 · 경유점으로 채택             에피소드 N에 배정되지 않음
  [20.000, 20.024)만 initial_positions           (다음 창 또는 어느 창에도 속하지 않음)
  (진단 기록: 첫 경유점의 timestamp − start)
```

인접 에피소드의 레이블은 각 에피소드에 귀속된 설정값만으로 독립 생성하며, 창 끝에 인위적 경유점을 합성하지 않는다. 에피소드 시작부터 첫 경유점까지는 `PlanLabel` 규칙대로 시작 자세(`initial_positions`)이고, 그 길이(정상이면 servo 주기 이하)를 진단으로 남긴다.

*(선택지 A를 택하면 배정은 수신 timestamp, 평가는 목표 timestamp로 갈린다. 그때는 시작 경계의 명령이 이전 창으로 빠져 초반이 시작 자세로 채워지고, 종료 경계의 명령은 원본만 적재되고 경유점에서 빠지므로 export가 목표 timestamp로 창 필터를 다시 걸고 제외 건수를 진단해야 한다.)*

### 2.4 Export 시점의 스트림 → `Operation` 변환 규칙

`export`는 에피소드 단위로 `/servo_setpoints` 스트림을 읽어 다음 6가지 규칙으로 `Operation` 목록을 생성한다.

1. **에피소드 배정 그대로 사용:** 적재가 `header.stamp`(= `target_stamp`)로 이미 `[start, stop)` 창에 배정했으므로, 해당 `episode_id`의 `/servo_setpoints` 행을 `load_joint_series`로 읽어 그대로 경유점으로 쓴다. 별도 창 필터와 창 밖 제외 집계는 필요 없다(§2.3.4). 창 끝에 경유점을 합성하지 않으며(마지막 유효 경유점 이후는 `PlanLabel` 규칙대로 유지), 구간 분할과 경유점 정렬은 `target_stamp` 순서를 따른다.
2. **공백(gap) 기준 구간 분할:** 인접한 두 설정값의 시간 간격이 임계값(**설정값 간격 중앙값 × 2**, `CommandLabel`의 `DEFAULT_GAP_FACTOR = 2.0`과 동일)을 초과하면 이전 구간을 `Operation` 하나로 마감하고 다음 설정값부터 새 `Operation`을 연다.
   - ⚠️ **실측 검증 필요 가정:** 두 백엔드 모두 같은 servo 설정(`moveit_resources_panda_moveit_config`의 `panda_simulated_config.yaml`, `launch_helpers/common.py`가 읽는다)을 쓰며, 설정상 servo는 입력이 끊기면 정지 메시지 4건(`num_outgoing_halt_msgs_to_publish: 4`)을 낸 뒤 멈추도록 되어 있다. 그러나 2026-09-06 Isaac 실측(래칫 수정 전)에서는 **무입력 상태로 10초간 293건**을 지속 발행했다. FunctionBay는 같은 측정이 없다.
   - **백엔드별 공백 오판 위험:** FunctionBay(WSL)에서는 약 34초마다 시스템 전체가 약 1초 멈추는 현상이 관측되었다(재생 GUI `plan-exec` 조사). 이 정지는 연속 조작 중에도 중앙값 × 2(약 68 ms)를 훨씬 넘는 공백을 만들어 하나의 조작을 두 `Operation`으로 가른다. 레이블 값은 공백 동안 직전 설정값을 유지하므로 틀리지 않지만, 공백 마감 구간 수(규칙 6)를 해석할 때 이 정지를 사용자 의도의 끊김과 구분해야 한다. Isaac은 `use_sim_time`이라 `target_stamp` 간격이 sim 시계(약 0.94배속)를 따르므로, 실측(§6의 1단계)에서 설정값 간격 분포를 함께 확인한다.
   - **발행이 멈추는 경우:** 데드맨 클러치 해제·servo 정지·출력 단절이 공백으로 나타나 자연스럽게 연산이 분할된다.
   - **지속 발행하는 경우:** 공백이 생기지 않아 servo 활성화 구간 전체가 단일 `Operation`이 된다. 레이블 값 자체는 원본 설정값을 따르므로 틀리지 않지만, 해당 연산이 에피소드 전체를 덮게 되어 트윈 연산이 1건이라도 섞인 에피소드는 규칙 5에 의해 모두 제외된다.
3. **연속 구간 1개 = `Operation` 1개:**
   - `t0` = 구간의 첫 `target_stamp`, 각 경유점의 상대 시간 `t` = `target_stamp − t0`, `end` = 구간의 **마지막 `target_stamp`**
   - 속도를 기록하지 않으므로 `_sample`에서 선형 보간된다.
   - 연속 구간을 임의로 쪼개지 않아 조각 경계 선행 점프가 없으며(§3), 구간 종료 후에는 `PlanLabel` 규칙대로 마지막 설정값을 유지한다.

```text
  /servo_setpoints (에피소드 창 내부, target_stamp 기준)
  t:   ●  ●  ●  ●  ●           ●  ●  ●  ●  ●  ●
       ├────────────┤  공백     ├───────────────┤
       t0_1       end_1 (>2×med) t0_2         end_2
       └ Operation 1 ┘          └ Operation 2 ──┘

  PlanLabel.at(τ) 평가:
  [시작 ~ t0_1) : initial_positions (에피소드 시작 관절 관측)
  [t0_1 ~ end_1]: Operation 1 선형 보간
  (end_1 ~ t0_2): Operation 1 끝점(end_1) 유지
  [t0_2 ~ end_2]: Operation 2 선형 보간
  (end_2 ~ 끝]  : Operation 2 끝점(end_2) 유지
```

4. **녹화 도중 단절 처리:** 스트림이 중간에 끊기면 마지막 유효 경유점까지만 `Operation`으로 닫힌다. R2 누락으로 끝까지 실행됐다고 추정하는 `assumed_full_duration`은 이 경로에 해당하지 않는다. 마지막 설정값과 에피소드 종료 timestamp의 간격은 진단 정보로 남기되, 정상적인 무입력 구간에서도 길어질 수 있으므로 단독으로 조기 단절을 판정하지 않는다.
5. **출처 간 중첩(cross-source overlap) 감지 및 제외:** 동일 에피소드 내에서 servo와 MoveGroup이 같은 컨트롤러에 동시에 명령하면([미구현_목록.md](미구현_목록.md) O3 위반), `PlanLabel`의 "나중에 시작한 연산 우선" 규칙이 실제 컨트롤러 반영 결과를 보장할 수 없다.
   - `Operation`에 출처(`twin` / `servo`)를 표기한다.
   - **출처가 다른 연산끼리 겹친 횟수만** 신규 카운터(`cross_source_overlap`)로 집계하고, `> 0`이면 신규 제외 사유(`mixed_command_sources`)로 기본 제외한다(`--keep-untrustworthy`로 해제 가능).
   - ⚠️ **기존 `LabelStats.overlapping`에 합산 금지:** `overlapping`은 트윈 연산끼리의 겹침이며 현행 정책은 경고만 남기고 제외하지 않는다. 합산하면 기존 트윈 전용 데이터셋의 export 동작이 바뀐다.
6. **진단 통계 기록 (`episodes.jsonl`):** 출처별 연산 수(`twin_operations` / `servo_operations`), `cross_source_overlap` 은 필드로, 설정값 수 · 공백 임계(중앙값 주기) · 첫 설정값의 에피소드 시작 대비 지연(§2.3.4)은 `notes` 로 기록한다. 공백 마감 구간 수는 `servo_operations − 1` 이다. *(다중점 메시지는 기록 노드가 거르고 로그로 센다 — §2.3.3)*

#### 2.4.1 원본 경유점과 포맷별 레이블 평가 timestamp

에피소드에 배정된 설정값은 원본 `target_stamp`(`header.stamp`)에 경유점으로 남긴다. 트윈 경로도 R1의 원본 경유점을 유지한다. 각 export 포맷은 필요한 timestamp에서 `PlanLabel`을 평가한다.

| 포맷 | 관측 기준 timestamp | action 저장 방식 |
|---|---|---|
| NPZ | 실제 카메라 프레임 timestamp `t_i` | `τ_j = t_i + Δ + j·T_a` (`j = 0, …, k−1`)에서 평가해 프레임마다 action chunk를 저장한다. `Δ`(`--delta-sec`)와 `T_a`(`--step-sec`)의 기본값은 둘 다 0.1 s다. |
| LeRobot v3 | 에피소드 시작과 첫 카메라 프레임 중 늦은 쪽 `t_0`에서 `--fps`로 정한 고정 격자 `t_i = t_0 + i/fps` (`grid_frames`) | 각 `t_i`에서 평가한 action 하나를 저장한다. action chunk는 로더가 구성한다. |

두 포맷 모두 원본 경유점에서 곧바로 레이블을 평가해 이중 보간을 피한다. `T_a`와 `fps`는 각 포맷의 export 단계에만 적용한다.

### 2.5 teleop 전용 export의 관절 순서 추론

현행 `dataset_arm_joints()`는 `joint_plan`에서 R1의 관절명만 참조한다. teleop 전용 데이터셋을 지원하기 위해 NPZ와 LeRobot v3의 공통 관절 순서 추론을 다음과 같이 확장한다.

1. **명시적 지정 우선 (NPZ 전용):** `--arm-joints`가 주어지면 그대로 사용한다. *(LeRobot v3 경로에는 해당 옵션이 없어 항상 자동 추론을 수행한다.)*
2. **자동 추론 폴백:** 선택한 에피소드 중 관절명이 있는 첫 R1을 우선 사용하고, 없으면 선택한 에피소드에 적재된 첫 `/servo_setpoints` 행의 관절 순서를 사용한다. `/joint_states`는 그리퍼 손가락 관절이 섞일 수 있으므로 팔 관절 순서 추론에 쓰지 않는다.
3. **정합성 검증 및 유효 연산 판정:** 각 입력의 관절명을 기준 순서에 맞춰 재배열하며, 이름 중복·필수 관절 누락·배열 길이 불일치를 진단한다. 두 입력 모두에서 관절명을 찾지 못하면 원인을 명시한 `ExportError`를 발생시킨다. 유효한 설정값으로 만든 `Operation`도 §4.2의 `usable_operations` 검사에 포함하며, `check_export` 역시 동일한 추론·판정 함수를 공유한다.

---

## 3. 기각한 대안: 녹화 시점에 분할한 조각 R1·R2

초안 1판에서는 **녹화 시점에 servo 출력을 고정 길이(예: 1초) 조각으로 잘라 R1·R2로 발행**하여 기존 채널과 적재 경로를 재사용하는 방안을 검토했으나, 아래 두 가지 구조적 결함으로 기각하였다.

### 3.1 두 가지 구조적 결함

```text
  [결함 1] 에피소드 경계에서 R1·R2 분리
  에피소드 창:              [────────────── 에피소드 N ──────────────)
  조각 A (시작 경계 걸침):  R1(t0) ──────▶ R2(end)   ← R1이 이전 창으로 빠져 초반 명령 손실
  조각 B (종료 경계 걸침):                 R1(t0) ──────▶ R2(end)
                                           └─ R2가 다음 창으로 빠져 assumed_full_duration 오판

  [결함 2] 조각 경계에서 _sample의 선행 점프 (PlanLabel 실재현)
  조각 1 마지막 점: 0.97 s  |  조각 2 시작(t0): 1.00 s, 첫 경유점: 1.03 s
  τ ∈ [0.97, 1.00): 조각 1 끝점(0.97 s 값) 유지
  τ ∈ [1.00, 1.03): _sample(rel <= w[0].t) 규칙에 의해 1.03 s 값이 1.00 s부터 앞당겨 적용됨 (점프 발생)
```

1. **에피소드 경계 분리:** 적재(`ingest/episode/dispatcher.py`)는 개별 메시지의 `header.stamp`로 `[start, stop)` 창에 배정하고, `load_operations()`는 동일 에피소드 내에서만 R1·R2를 `LEFT JOIN`한다. 세션을 모르는 노드가 임의로 조각을 자르면, 종료 경계를 넘는 조각은 R1만 남아 `assumed_full_duration`으로 오판되고 시작 경계를 넘는 조각은 R1이 이전 창으로 빠져 초반 명령이 유실된다.
2. **조각 경계 선행 점프:** `motion_label._sample()`은 상대 시간이 첫 경유점보다 이르면 첫 경유점 값을 그대로 반환한다(`if rel <= waypoints[0].t`). 이로 인해 인접 조각 사이에 미세한 간격이 생기면 다음 조각의 첫 경유점 자세가 조각 시작 timestamp로 앞당겨져 레이블이 불연속적으로 튄다.

### 3.2 대안 비교 및 트레이드오프

| 비교 항목 | 기각안: 녹화 시점 고정 길이 조각 R1·R2 | 채택안 (§2): 스트림 녹화 + export 변환 |
|---|---|---|
| 계층 경계 준수 (`test_layer_boundary`) | 에피소드 경계 정렬 불가 (세션 미구독) | **완전 준수** (기록 노드는 세션 불필요) |
| 에피소드 경계 무결성 | R1·R2 분리 위험 높음 | **안전** (메시지 단위 독립 배정) |
| 구간 경계 연속성 | 조각 경계에서 선행 점프 발생 | **연속 구간 무분할** (공백에서만 마감) |
| DB 단독 조회성 | `motion_trajectories`만 조회하면 전체 연산 파악 가능 | **대가(Trade-off):** 설정값 기반 연산은 export 시점에만 실체화됨 → `rdfp.dataset.inspect` 등 진단 도구도 **공통 변환 함수를 호출**해야 함 |

---

## 4. 추가 구현 및 선결 과제 (우선순위 순)

| 우선순위 | 항목 | 상태 | 적용 대상 | 관련 절 / 문서 |
|---|---|---|---|---|
| **P1a** | 기록 쪽 — Isaac servo 출력 채널 분리(relay), 설정값 기록 노드, launch 배선, `recording_topics.list` 등록 | ✅ **구현 완료** (2026-12-11) · Isaac 실기 검증 통과(조작감 · 혼입 포함, 2026-12-11) · **펑션베이 실기 검증 통과** (2026-12-12, `t1`) | Isaac(relay) · FunctionBay(탭 구독) (`servo_setpoint_recorder.py`, `panda_isaac` · `panda_functionbay` launch, Isaac 프로파일 `servo.command_out_topic`) | §2.3 |
| **P1b** | export 쪽 — 스트림 → `Operation`(공백 분할), 출처 표기, 출처 간 중첩 제외, 관절 순서 R1 → `/servo_setpoints` 폴백, `check_export` · LeRobot v3 | ✅ **구현 완료** (2026-12-11) · Isaac 실데이터 검증 통과(§4.1) · **펑션베이 실데이터 검증 통과** (2026-12-12, §4.1) | 공통 (`servo_stream.py`, `writer.py`, `lerobot_v3.py`, `preflight.py`) | §2.4 ~ §2.5, §4.1 |
| — | 에피소드별 유효 연산(`usable_operations`) 검사 | ✅ **구현 완료** (2026-12-10) | 공통 (`writer.py`, `lerobot_v3.py`) | §1.2, `--keep-untrustworthy` |
| **P2** | 펑션베이 `t1` 중력 보상 — **벤더 솔버 보상으로 해결하기로 결정** (2026-12-11) | 벤더 요청 (반영되면 `t1` 보상 블록을 `null` 로) | FunctionBay `t1` — `r2` 는 이미 벤더 보상 | §4.3, [펑션베이_요청_목록.md](../backends/functionbay/펑션베이_요청_목록.md) A-1, [열린_결정.md](열린_결정.md) R8.9 |
| **P3** | 시연 출처(`demonstration_source`) · metadata 배선 | ✅ **배선 완료** (2026-12-11) · 출처별 **비율 조정** ✅ **구현 완료** (2026-12-12) | 공통 (`episode_metadata.py`, 세션 노드, `rdfp_collect`, `teleop_keyboard`, 트윈, `export_cmd.py`) | §4.4, [열린_결정.md](열린_결정.md) R4 |
| **P4** | leader-follower 그리퍼 레이블링 | 안 A(별도 입력 장치) 권고 · leader 장치(OMY-L100)가 올 때까지 보류 (2026-12-12) | `teleop_mirror` | §4.5 선택지 2안 |
| **P5** | servo 상시 활성화 시 드리프트 재측정 | ✅ Isaac 재측정 통과 (2026-12-11, A~E 모두 출력 0 · 기록 0 · 0.00 mrad; 검증 절차 §3.5 · §6.1) · ✅ **펑션베이 `t1` 통과** (2026-12-12, A~E 모두 출력 0 · 기록 0 · 최대 0.13 mrad; 검증 절차 §3.5 · §6.2) | Isaac (래칫 수정 후 설정) | §4.6, [미구현_목록.md](미구현_목록.md) O3 |
| **P6** | 재생 GUI의 servo `Operation` 지원 (`plan` · `plan-exec`) | `plan` ✅ **구현 완료** (2026-12-11) · **Isaac 실기 대조 통과** (2026-12-12) · `plan-exec` ✅ **Isaac · FunctionBay `t1` 구현 · 실측 완료** (2026-12-12; 펑션베이 servo 연산은 무보상 순차 전송이라 `t1` 도 P2 를 기다리지 않는다) | 공통 (`plan_replayer.py`) | §4.7 |

### 4.1 [P1] 설정값 기록 노드 및 export 연산 생성

**P1b 구현 내용 (2026-12-11):** `export/servo_stream.py` 가 `/servo_setpoints`(`joint_states` 테이블, `topic_id` 구분)를 읽어 연속 구간별 `Operation(source='servo')` 을 만들고, `_build_label` 이 R1 · R2 연산과 합쳐 `PlanLabel` 에 넘긴다. `PlanLabel` 은 같은 출처끼리 겹침을 예전처럼 `overlapping`(이웃 연산만, 경고)으로, 출처가 다른 겹침을 `cross_source_overlap`(앞의 모든 연산과 대조)으로 센다. 제외 사유 우선순위는 `no_usable_operation` → `mixed_command_sources` → `assumed_full_duration` 이다. 시험은 순수 계산 14건(`test_servo_stream.py`)과 DB 경로 5건(`test_writer.py`) · LeRobot 1건 · `check_export` 1건이며, 기존 트윈 전용 시험은 그대로 통과한다. 재생 GUI(P6)는 아직 R1만 읽는다.

**P1a 구현 내용 (2026-12-11):** `robot_control/moveit/servo_setpoint_recorder.py`(실행 파일 `servo_setpoint_recorder`)가 두 입력을 받는다 — 파라미터 `input_type` 에 기본값이 없어 launch 가 반드시 고른다.

- **Isaac (`joint_trajectory`, relay 겸임):** 프로파일에 `servo.command_out_topic: /servo_node/joint_trajectory` 를 더하고, `panda_isaac.launch.py` 가 servo 와 같은 조건(`enable_servo`)으로 노드를 띄워 그 토픽을 JTC 입력으로 **원본 그대로** 넘긴다. relay 는 기록 판정보다 먼저 한다 — 다중점 · NaN 메시지도 전달하되 기록하지 않고 종류별로 세어 경고한다. `target_stamp = header.stamp + points[0].time_from_start` 이고, **Humble servo 는 stamp 를 0 으로 내므로**(JTC 의 "즉시 시작") 0 이면 수신 timestamp를 기준으로 쓴다 — 그대로 쓰면 1970 년 timestamp가 되어 적재가 전량 조용히 버린다. `use_sim_time` 은 launch 의 것을 넘긴다.
- **FunctionBay (`float64_multi_array`, 탭):** `panda_functionbay.launch.py` 가 `servo_command_bridge` 옆에 띄워 같은 `/servo_node/commands` 를 구독한다. 관절 순서는 브리지와 같은 `arm_command.joint_names` 이고, 브리지가 버리는 메시지(길이 불일치 · NaN/inf)는 기록하지 않는다(같은 입력에 같은 판정인지 시험이 본다). stamp 는 수신 timestamp, 시계는 프로파일대로 벽시계다.
- **공통:** 출력은 `/servo_setpoints`(`sensor_msgs/JointState`, `velocity` · `effort` 비움)이고 `config/recording_topics.list` 에 등록했다. 시험은 노드 콜백 11건(`test_servo_setpoint_recorder.py`)과 배선 5건(`test_servo_setpoint_wiring.py` — 프로파일 · launch 토픽 상수 · relay remap · `use_sim_time` · 브리지와의 관절 순서 · 녹화 목록)이다. 노드 단독 실행(한 프로세스 안의 발행 · 구독)으로 relay 5건 중 기록 4건(다중점 1건 제외), 탭 5건 중 기록 4건(길이 불일치 1건 제외)과 stamp = 수신 + 34 ms 를 확인했다.
- **수집 전 점검 (2026-12-11):** `run_collect_functionbay.sh`(= `rdfpctl collect start panda_functionbay`, `--check-only` 포함)가 `servo_setpoint_recorder` 가 `servo.command_out_topic` 의 구독자로 있는지 그래프에서 보고, 없으면 **경고**한다 — 탭이라 죽어도 증상이 없기 때문이다(§2.3.1). 막지 않는 것은 트윈 구동 에피소드가 R1 · R2 로 레이블이 서 이 노드와 무관하고, 스크립트는 teleop 을 섞을지 모르기 때문이다. teleop 을 안 하면 메시지가 안 흘러 표본으로는 못 보므로 구독 관계로 판정한다. Isaac 은 relay 가 없으면 teleop 자체가 멈추므로 따로 보지 않는다.
- **트윈 전용 회귀 (2-3) 통과 (2026-12-11):** P1b 이전 export `v1_lerobot`(Isaac 트윈 47 에피소드)과 지금 코드의 재export 가 `action` · `observation.state` · `timestamp` 13,695 행 비트 단위로 같고 제외 에피소드도 같다. manifest 에는 `selection` · `state_names` 키만 더해졌다. 백엔드와 무관한 코드 경로라 펑션베이 쪽 2-3 도 이것으로 닫는다.
- **Isaac 2단계 · 3단계 실측 (2026-12-11, 결과는 검증 절차 §6.1):** [B] · [C] 6/6 통과, [D] L3 가 레이블보다 +40 ~ +58 ms 늦다(L3 가 JTC 출력이라 — 절차 §4). 드러난 것 둘. ① **목표 timestamp 중복** — Isaac sim 시계가 60 Hz 라 servo 메시지 둘이 같은 timestamp를 받는다. export 가 같은 timestamp 의 마지막 값만 쓰도록 고쳤다(`servo_stream`). ② **`teleop_keyboard` 의 twist 가 벽시계 stamp 라 Isaac servo 가 유휴에서 발행을 멈추지 않는다** — 명령이 낡지 않아(`now − stamp` 가 음수) 쉬는 동안 같은 설정값을 29 Hz 로 계속 내고 전부 기록된다. 값은 그대로라 레이블은 맞지만 §2.4 규칙 2 의 공백 분할이 서지 않고, servo 의 명령 시간 초과 안전 정지도 듣지 않는다. sim 시계 stamp 로 넣으면 멈춘다(실측). → 같은 날 `teleop_keyboard` 가 백엔드 프로파일의 `use_sim_time` 을 따르도록 고쳤다(키보드 루프 타이머는 벽시계로 남긴다). 실제 `teleop_keyboard` 로 다시 재니 누름 3 → 발행 구간 3.
- **Isaac 1단계 나머지 (2026-12-11 2회차):** 조작감 — 0.25 · 0.5 는 기준 ±5 %, 1.0 은 −12 %(회차 흔들림 6 % · sim 배속 0.891, relay 는 균일 지연이라 원인이 못 된다), 비례 유지. 혼입 시험 — 실제 teleop 과 함께 servo 가 아닌 JTC 입력 1건이 보이고 혼입 0 · 누락 0.
- **펑션베이 1~3단계 실측 (2026-12-12, `MMR-Build_261209` · `t1` · 우리 보상, 결과는 검증 절차 §6.2):** 1-1 bridge · 탭 누락 0, bridge 지연 중앙 0.27 ms · 1-2 servo 주기 34.0 ms, 무입력에서 발행이 멈춘다(누름 = 구간) · 1-3 servo 가 아닌 입력 450건 중 혼입 0, 목표 − 수신 중앙 −0.03 ms · 1-4 에피소드 6개 창 밖 0, 시작 경계 첫 설정값 10 · 12 ms · 1-5 유휴 드리프트 A~E 통과(§4.6) · [B] · [C] 6/6 통과 · [D] 최적 이동 0 ms, 차이 중앙 0.02~0.05 mrad. 드러난 것 하나 — **[B] 점검 도구가 벽시계 timestamp에서 오판했다.** 목표 timestamp(약 1.8e9 s)를 float64 초로 바꾸면 2.4e-7 s 단위로 반올림되어, 움직이는 관절에서 1e-8 rad 급 차이가 허용치(1e-9)를 넘었다. 원점을 옮기면 1e-16 이하라 레이블 결함이 아니다 — `check_servo_labels.py` 가 정수 ns 에서 원점을 빼고 연산을 다시 만들도록 고쳤다. export 의 `servo_stream` 도 `t0` · `end` 를 절대 ns 에서 따로 float 로 바꾸므로 마지막 경유점과 `end` 가 같은 반올림만큼 어긋나지만, 영향은 1e-8 rad 급이라 그대로 둔다. 트윈 전용 회귀(2-3)는 Isaac 것으로 닫았다(위).
- **남은 것:** 펑션베이 `t1` 은 P2(벤더 보상) 반영 뒤 한 번 더(§2.1 — servo 속도 · 조작감이 바뀐다, 합격 기준은 같다). `r2` 는 돌리지 않았고, 따로 요청이 없으면 고려하지 않는다(2026-12-12). 실행 절차 · 합격 기준 · 결과 표는 [teleop_P1a_검증_절차.md](teleop_P1a_검증_절차.md) 이고, 라이브 측정은 `scripts/servo_setpoints_probe.py --backend <백엔드>`, 적재 · export 대조는 `scripts/check_servo_labels.py` 가 한다.

3단계(기록 · 적재 → 레이블 재구성 → L3 교차 비교)의 실행 절차 · 합격 기준 · 결과는 [teleop_P1a_검증_절차.md](teleop_P1a_검증_절차.md) 하나에 있다(Isaac · 펑션베이 공통, 2026-12-12 에 백엔드별 두 문서를 합쳤다).

### 4.2 [완료] 에피소드별 유효 연산 검사 (2026-12-10 구현)

§1.2의 조용한 실패를 차단하기 위해 다음을 구현했다.

- **핵심 기준:** R1 행 수가 아니라 `PlanLabel.usable_operations`(`failed`·빈 궤적을 제외하고 추후 설정값 기반 연산을 합산한 수)로 에피소드마다 판정한다.
- **제외 처리:** 유효 연산이 0건이면 `EpisodeExport.exclusion_reason`을 `no_usable_operation`(`assumed_full_duration`보다 우선)으로 기록하고 제외한다. NPZ·LeRobot v3 두 경로와 `check_export` 경고에 반영되었으며 `episodes.jsonl`에 `usable_operations`를 남긴다(`--keep-untrustworthy`로 해제 가능).
- **현행 관절 순서 추론:** `dataset_arm_joints()`가 관절명을 가진 첫 R1을 찾으며 없으면 `ExportError`를 발생시킨다. `/servo_setpoints` 폴백은 §2.5에서 추가한다.

### 4.3 [P2] 펑션베이 `t1` 중력 보상 — 벤더 보상으로 해결 (2026-12-11 결정)

이 항목은 **우리 쪽 중력 보상을 쓰는 씬에만 해당한다.** 백엔드 프로파일의 `sim_scenes.<씬>.motion.gravity_compensation`이 그 구분이며, 현재 기본 씬 `t1`은 우리 보상을 쓰고(`kp` 20000) `r2`는 벤더가 솔버에서 보상해 `null`이다. 우리 보상 씬에서는 이 항목이 해결되지 않으면 트윈과 teleop의 레이블 통일이 성립하지 않는다([열린_결정.md](열린_결정.md) R8.9).

벤더 보상 씬(`r2`, 또는 앞으로 `t1`에 벤더 보상이 들어오는 경우)에서는 트윈 경로(`TrajectoryStreamer`)도 servo 경로도 우리 쪽 오프셋을 더하지 않으므로 두 명령이 같은 의미를 가져 P2가 필요 없다. 이때도 `servo_command_bridge`는 남는다 — 보상이 아니라 타입 변환(`Float64MultiArray` → `JointState`) · 관절명 채움 · `velocity` 0 채움을 위한 노드이기 때문이다(§2.3.1).

- 트윈 경로의 R1은 "중력 보상 전의 의도 자세"를 기록하고 그 아래(`TrajectoryStreamer`)에서 보상을 더한다. 반면 현재 teleop 경로는 팔이 중력으로 처진 채 움직이므로 조작자가 눈으로 보정한 값이 명령에 섞인다.
- **결정 (2026-12-11): 우리 쪽 servo 경로에 보상을 넣지 않고, 벤더에게 `t1`(Crisp) 솔버에서도 중력 보상을 하도록 요청한다**([펑션베이_요청_목록.md](../backends/functionbay/펑션베이_요청_목록.md) A-1 의 `t1` 잔여). `r2` 가 2026-09-30 에 같은 방식으로 해결됐다(우리 보상 없이 정착 오차 0.0000 rad).
  1. 반영되면 두 씬이 같은 상태가 된다 — 트윈 경로도 servo 경로도 우리 오프셋이 없고, 팔이 처지지 않으므로 출처 간 명령의 의미가 같아진다.
  2. 우리 보상이 못 잡던 것(쥔 물체의 무게, 이동 중 `K_d` 몫, 씬마다 다른 `Kp`)도 함께 해결된다(A-1 §현황).
  3. servo 의 처짐 되읽기(래칫)도 함께 사라진다 — `r2` 에서는 같은 `scale.linear` 로 servo 가 1.55배 빨라졌다. `t1` 은 게인이 20000 이라 처짐이 1/10 이어서 변화가 작을 것으로 본다.
- **반영 전까지:** `t1` 에서 모은 teleop 에피소드는 명령에 오프셋이 없고 관측이 처짐을 담아, 같은 씬의 트윈 에피소드(보상됨)와 명령 − 관측 관계가 다르다. 에피소드 metadata 의 `gravity_compensation` 은 **프로파일 블록**을 싣는 것이라 teleop 에피소드에도 "있음"으로 남는다 — servo 경로에 그것이 걸렸다는 뜻이 아니다. 두 출처를 한 데이터셋에 섞을 때는 이 점을 알고 `--demonstration-source` 로 가른다.
- **반영 후 할 일:** 프로파일 `sim_scenes.t1.motion.gravity_compensation` 을 `null` 로 둔다(안 두면 트윈 경로가 이중 보정된다). 판정은 `r2` 때와 같다 — 우리 보상을 얹은 `fb_ready` 가 처짐과 부호가 반대인 오차를 내면 벤더 보상이 들어온 것이고, 블록을 지운 뒤 `fb_hold` 정착 오차가 0 이어야 한다.
- **(대안, 채택하지 않음)** `servo_command_bridge_node` 가 `/input/panda_joint` 로 발행할 때 `−τ_g / Kp` 를 더하고 servo 의 관절 상태 입력을 `commanded` 로 맞추는 방식. 벤더 보상이 오지 않거나 늦어지면 다시 연다. 그때도 기록 노드는 보상 전 값을 기록한다.

### 4.4 [P3] 시연 출처 키와 에피소드 metadata

**배선 구현 내용 (2026-12-11):**

- **세션 노드** — `session_control_node` 가 JSON object 문자열 파라미터 `default_metadata` 를 받아 에피소드 종료 메시지(`stop_episode` 와 `IN_EPISODE` 의 `stop_session`)에 `setdefault` 로 합친다(호출자 값이 이긴다). 합친 결과에 `backend` · `demonstration_source` 가 없으면 경고만 하고 종료는 성공한다. 파라미터 형식이 틀리면 기동을 멈춘다.
- **`rdfp_collect`** — 백엔드 프로파일에서 `backend` · `host` · (펑션베이) `publish_rate` · `sim_scene` · `gravity_compensation` 을 뽑고 인자 `demonstration_source:=` 를 더해 그 파라미터로 넘긴다(`rdfp/episode_metadata.py` 의 `profile_metadata`). 속도 배율과 계획 파이프라인은 싣지 않는다(R1 이 연산마다 갖거나 launch 가 모른다).
- **생산자가 출처를 스스로 싣는다** — 트윈 `_stop_episode` 가 `twin`, `teleop_keyboard` 가 `teleop_keyboard` 를 `setdefault` 로 넣는다. launch 기본값은 수집 스택에 하나뿐이라 트윈과 teleop 이 같은 스택에 붙으면 구분이 안 되기 때문이다. leader-follower(`teleop_mirror`)는 종료를 부르는 자기 노드가 없어 `rdfp_collect demonstration_source:=leader_follower` 로 준다.
- **성패 키** — `teleop_keyboard` 에 `S`(성공) · `F`(실패) 종료 키를 더했다. `]` 는 지금처럼 '판정 없음'이다. 대문자(Shift)로 둔 것은 소문자 `f` 가 roll 이고 실수로 에피소드가 끝나면 안 되기 때문이다.
- **export** — `--demonstration-source twin,teleop_keyboard,…` 로 고른다. 키가 없는 에피소드는 `unknown` 이며 그 이름을 함께 적어야만 들어간다. 고른 조건과 거르기 전 출처별 건수가 `manifest.json` 의 `selection` 에 남는다(두 형식 모두). `metadata.json` 이 아니라 manifest 에 둔 것은 LeRobot v3 에는 `metadata.json` 이 없어서다.
- **실 수집 확인 (2026-12-11, Isaac, 검증 전용 DB):** 실제 `teleop_keyboard` 의 `S` · `F` · `]` 가 `success` t · f · NULL 로, metadata 에 `backend` · `host` · `demonstration_source: teleop_keyboard` 가 실렸고, 호출자가 넘긴 `backend` 가 기본값을 이겼으며, export 의 `spec.backend` 가 서고 `backend is unknown` note 가 사라졌다(검증 절차 §6.1). ❗ **구멍 하나** — 에피소드 중에 `>` 로 세션을 닫으면 그 에피소드에 `demonstration_source` 가 없다(`stop_session` 은 `Trigger` 라 호출자 metadata 를 못 싣고, 이 경로는 빠진 키 경고도 안 낸다). → **2026-12-12 고쳤다**: ① `teleop_keyboard` 가 `/session` 을 구독해, `IN_EPISODE` 에서 `>` 를 받으면 자기 출처를 실은 `stop_episode`(판정 없음)를 먼저 보내고 그 응답 뒤 세션을 닫는다(에피소드 종료가 거부돼도 세션은 닫는다). ② 세션 노드가 에피소드 중의 `stop_session` 에서도 빠진 키를 경고한다(`closed by stop_session`). Isaac 실기로 둘 다 확인했다. 남는 틈: `[` 직후 `/session` 이 도착하기 전에 `>` 를 누르면 ① 이 서지 않는다 — 그때는 ② 의 경고가 남는다.
- **출처별 비율 조정 (2026-12-12):** export `--source-ratio twin=1,teleop_keyboard=1` 이 출처를 고르면서 비율을 맞춘다.
  1. 많은 쪽을 `--source-ratio-seed` 로 무작위로 덜어 내고 복제하지 않는다. 가장 모자란 출처가 배율을 정한다.
  2. 비율 · 시드 · 출처별 선택 건수가 `manifest.selection` 에 남는다.
  3. 고른 뒤 export 가 신뢰할 수 없는 에피소드를 빼서 비율이 틀어지면 경고한다.
  4. 복제(업샘플링)는 하지 않는다. 출처 가중은 학습 쪽 샘플러가 할 일이다.
  5. 시험 9건, 본 DB 실행 확인.

- **키 이름 충돌 주의:** ⚠️ `metadata.source`는 `robot-twin-client`의 `collect.py`가 이미 "쌓을 물체 이름"으로 사용 중이므로 쓸 수 없다. 시연 출처 키는 **`demonstration_source`**(`twin` · `teleop_keyboard` · `leader_follower`)로 신설한다.
- **누락 시 처리 원칙:** 키가 없는 에피소드는 `twin`으로 간주하지 않고 **"모름(unknown)"**으로 취급한다. 현재 `teleop_keyboard`가 metadata를 통째로 비워 보내므로([열린_결정.md](열린_결정.md) R4.2), teleop 데이터도 키 없이 유입될 수 있다. 출처 필터를 적용한 export는 "모름"을 기본 제외하고 명시적으로 허용한 경우에만 포함한다.
- **생산자 배선 선행:** `session_control_node`가 launch 파라미터로 받은 기본 metadata를 종료 메시지에 병합(merge)하도록 구현한다([열린_결정.md](열린_결정.md) R4 1단계). 이후 각 teleop launch에서 `demonstration_source`와 `backend`를 전달한다.
- **성공/실패(`outcome`) 입력:** 현재 `teleop_keyboard`는 `outcome`을 비워 두므로, 시연 종료 시 성공·실패를 표시할 키 바인딩이나 페달 입력이 필요하다.
- **export 옵션 확장:** §5의 출처별 필터링·비율 조정 옵션 및 `metadata.json` 기록을 이 항목의 범위에 포함한다.

### 4.5 [P4] 그리퍼 레이블링 (`teleop_mirror`)

`teleop_keyboard`는 키 입력으로 `/gripper_cmds` 심볼(`open` · `close` · `grasp`)을 직접 발행하므로 현행 export 규약과 그대로 호환된다.

⚠️ 반면 **`teleop_mirror`(leader-follower)에는 그리퍼 배선이 전혀 없다.** 이 상태로 데이터를 수집하면 `/gripper_cmds`가 0건이 되어 export(`observation.py`)가 **전 구간을 `GRIPPER_PRIOR`인 `open`으로 채운다.** 오류 없이 "그리퍼를 쓰지 않는다"를 학습하게 되므로 사전 방침 결정이 필수다.

leader 개도(연속값)에 임계값·히스테리시스를 적용해 열림/닫힘 전환을 추정할 수는 있으나, **개도만으로는 `close`(목표 위치 도달이 성공)와 `grasp`(물체 접촉 정지가 성공)의 의도를 구분할 수 없다.**

| 대안 | 내용 | 장점 | 제약 |
|---|---|---|---|
| **안 A: 별도 입력 장치** | leader 측에 `grasp` 의도 입력용 버튼·풋페달을 추가하고 `/gripper_cmds`로 기록 | 트윈·키보드 teleop과 완전히 동일한 3-심볼 그리퍼 레이블 확보 | 하드웨어/어댑터 배선 작업 필요 |
| **안 B: 팔 동작 한정 수집** | 1차 leader-follower 수집을 팔 동작만으로 한정하고 그리퍼 레이블 부재를 metadata에 명시 | 추가 장치 없이 즉시 수집 착수 가능 | 파지 작업 제외, 학습 로더에서 그리퍼 loss 마스킹 등 처리 필요 |

### 4.6 [P5] servo 상시 활성화 시 드리프트 부작용 재측정

트윈 데이터 수집 중 servo를 꺼 두라는 기존 규칙([미구현_목록.md](미구현_목록.md) O3)과 달리, teleop 수집에서는 servo가 상시 활성화된다. 과거 Isaac에서 확인된 무입력 드리프트(10초당 32 mrad 이동)는 래칫 수정(2026-09-07, `servo_joint_source:=commanded` + `open_loop_control: true`) **이전**의 측정값이다. 현행 설정에서 드리프트가 남아 있는지 재측정해야 하며, 잔존 시 `/servo_setpoints` 스트림에 의도치 않은 움직임으로 그대로 기록된다. 다만 2026-09-07 재현 시도에서는 같은 조건이 0 건 / 0 mrad 였고, 원인은 당시 `teleop_keyboard` 가 매 틱 0 twist 를 보낸 것으로 추정됐다([servo_vs_planned_motion.md](../teleop/servo_vs_planned_motion.md) §6).

**재측정 절차 (2026-12-11):** [teleop_P1a_검증_절차.md](teleop_P1a_검증_절차.md) §3.5 — `start_servo` 만 / 0 twist 한 번 / 키를 눌렀다 뗀 뒤 / teleop 을 띄운 채 / 블록을 쥔 채, 다섯 경우의 유휴 구간에서 servo 출력 · `/servo_setpoints` 건수와 관절 변화를 잰다. `scripts/isaac/is_servo_idle.py` 가 P1a 이후 토픽 셋(servo 출력 · JTC 입력 · 기록)을 따로 세고, teleop 을 띄운 채 지켜보는 `--observe-only` 와 판정(0 건 · ≤ 0.5 mrad)을 갖는다.

**재측정 결과 (2026-12-11, Isaac):** 다섯 경우 모두 servo 출력 0 · `/servo_setpoints` 0 건 · 관절 변화 0.00 mrad 로 통과했다 — 블록을 쥐고 10 cm 들어 올린 부하 정지(E)도 같다. 현행 설정에서 **유휴 드리프트는 없다.** 단 조건이 하나 있다: twist 의 `header.stamp` 가 servo 와 같은 시계여야 한다. 벽시계 stamp 로 같은 측정을 하면 팔은 서 있지만 servo 가 같은 설정값을 29 Hz 로 계속 내고 그것이 전부 기록된다(8 s 에 235건) — 그래서 `teleop_keyboard` 가 프로파일 `use_sim_time` 을 따르게 고쳤다(§4.1). 2026-09-06 의 "명령 0 건에 293 건"도 이 시계 불일치였을 가능성이 크다. [미구현_목록.md](미구현_목록.md) O3(트윈 수집 중 servo 끄기)는 그대로 둔다 — 유휴 발행이 없어도 teleop 이 키를 받으면 트윈과 같은 JTC 를 두고 싸운다. **펑션베이 `t1` 도 통과했다 (2026-12-12, `MMR-Build_261209`, 우리 보상)** — A~E 모두 servo 출력 0 · 기록 0 건, 최대 관절 변화 0.00 / 0.02 / 0.13 / 0.00 / 0.00 mrad, `stop_servo` 뒤 기준선 0.0 mrad. 가장 나쁠 것으로 본 E 는 꽂힌 peg 를 `fb_grasp_hold.py` 로 쥐어 10 mm 들고(|effort| 13.7 N·m) teleop 키로 servo 를 깨운 뒤 쟀다 — 펑션베이 servo 는 벽시계라 Isaac 의 시계 문제가 없고, 쉬는 동안 한 건도 내지 않아 처짐 되읽기도 일어나지 않았다. `r2` 와 P2 반영 뒤 `t1` 은 미측정이다. 절차는 [teleop_P1a_검증_절차.md](teleop_P1a_검증_절차.md) §3.5 이고 측정 스크립트는 `scripts/functionbay/fb_servo_idle.py` 다(2026-12-12 — Isaac 판과 인자 · 판정이 같고 토픽만 다르다; 시뮬레이터 없이 가짜 스택으로 통과 · 위반 판정만 확인했다). 펑션베이 servo 는 관측 관절값(`/joint_states`)을 보므로, 쉬는 동안 한 건이라도 내면 처짐을 되읽는다 — 부하가 걸린 E 와 servo 경로에 보상이 없는 `t1` 이 가장 나쁜 경우다.

### 4.7 [P6] 재생 GUI의 servo `Operation` 지원 (`plan_replayer.py`)

**`plan` 구현 내용 (2026-12-11):** `_PlanReplayerBase`가 export와 같은 `load_operations` + `load_servo_operations`로 연산을 합쳐 `PlanLabel`을 만든다. `plan_arm_joints()`는 R1 → `/servo_setpoints` 순으로 관절 순서를 찾고 둘 다 없을 때만 거부한다. 출처 간 겹침(`cross_source_overlap > 0`)은 생성 시 거부하고, 점프 검사(`max_jump_rad`)는 servo 연산 시작에도 그대로 적용된다. `PlanExecReplayer`는 servo 연산이 하나라도 있으면 `plan`을 쓰라는 메시지와 함께 거부한다. GUI 로그에 출처별 연산 수가 찍힌다. 시험 6건(`test_plan_replayer.py`).

현재 재생 GUI의 `plan` · `plan-exec`는 R1만 읽으며, `plan_arm_joints()`가 `motion_trajectories`에서 관절 순서를 찾지 못하면 *"teleop only? … replay it with measured joints instead"*로 **생성 시점에 거부**한다. P1 이후 `plan`이 "정책이 학습하는 행동 그 자체"라는 전제를 유지하려면 재생기도 servo `Operation`을 지원해야 한다.

- **공통 로더 공유:** export가 쓰는 통합 연산 생성 함수(R1·R2 + `stream_to_operations()`, 출처 표기 포함)를 재생기와 공유한다. 별도 구현 시 재생 레이블과 학습 레이블이 조용히 어긋날 수 있다.
- **관절 순서 및 거부 조건 일치:** `plan_arm_joints()`를 §2.5와 같이 R1 → `/servo_setpoints` 폴백으로 확장하고(둘 다 없을 때만 거부), 기존 계획 점프 검사(`max_jump_rad`)를 servo 연산에도 적용한다. export가 `mixed_command_sources`로 제외하는 에피소드는 재생도 거부하거나 경고한다.

| 재생 모드 | 백엔드 | 변경 범위 및 설계 과제 |
|---|---|---|
| **`plan`** | 공통 | 50 Hz로 `PlanLabel`을 평가해 발행하는 구조이므로 **공통 연산 목록 교체만으로 지원 가능** (변경 최소) |
| **`plan-exec`** | Isaac | ✅ **구현 (2026-12-12)** — 연산 전체를 다중점 궤적 하나로 넘기지 않고, 수집 때 relay 가 넘긴 모양을 재현한다. 설정값마다 `목표 timestamp − 34 ms` 에 단일점을 `time_from_start = 34 ms` 로 보낸다(`JointTrajectoryRunner.run_setpoints`). 정지 동작도 실측했다(아래 결과) |
| **`plan-exec`** | FunctionBay | ✅ **구현 (2026-12-12)** — 설계와 실측은 이 절 끝. servo 연산을 `TrajectoryStreamer` 로 보내면 50 Hz 보간과 중력 보상이 끼어 수집 때 servo 경로(34 ms 계단 · 무보상)와 명령이 달라진다. 그래서 설정값을 수집 때 bridge 가 낸 모양 그대로 목표 timestamp에 하나씩 보낸다(`run_setpoints` 의 JGPC 갈래, 앞당김 0). 그러면 `t1` 도 P2 를 기다릴 필요가 없다 |

- **검증:** 동일 teleop 에피소드를 `measured`와 `plan`으로 각각 재생해 관절 궤적을 대조한다(차이에는 컨트롤러 추종 오차가 포함되므로 레이블 오류로 단정하지 않음). 기존 트윈 전용 에피소드의 재생 결과에 회귀가 없는지도 함께 확인한다.

**`plan` 실기 대조 결과 (2026-12-12, Isaac):** 재생 GUI 의 노드(`ReplayControlNode`)를 Tk 없이 띄워 같은 에피소드를 `measured` → `plan` → `measured` → `plan` 으로 재생하고, 재생 중 실제 `/joint_states` · `/ee_pose` 를 녹화 시간축으로 되돌려 녹화 실측 · 레이블과 비교했다. 원자료(회차별 CSV)는 검증 뒤 지웠다.

| 에피소드 | 모드 | 녹화 실측과의 차 (최대 / RMS) | 시간차 (+ = 재생이 늦다) | 시간 맞춘 뒤 RMS | 끝 자세 |
|---|---|---|---|---|---|
| teleop (servo 연산 7 · 설정값 280, 16.7 s) | `plan` | 3.80 / 0.75 mrad | −25 ms | 0.22 mrad | 0.00 mrad |
| | `measured` | 13.70 / 3.53 mrad | +115 ms | 0.17 mrad | 0.30 mrad |
| 트윈 집기 (트윈 연산 7, 33.5 s) | `plan` | 52.0 / 6.6 mrad | +5 ms | 6.57 mrad | 0.00 mrad |
| | `measured` | 90.9 / 10.6 mrad | +115 ms | 0.68 mrad | 0.30 mrad |

1. **teleop 에피소드는 `plan` 이 `measured` 보다 원래 움직임에 가깝다.** `plan` 은 시간축까지 녹화와 거의 겹친다(−25 ms). `measured` 는 모양은 같지만 115 ms 늦다 — 녹화 실측에 이미 들어 있는 추종 지연 위에 재생 때의 추종 지연이 한 번 더 얹히기 때문이다. EE 경로로는 두 모드가 RMS 3.1 mm 다르고, 140 ms 를 맞추면 0.14 mm 로 준다.
2. **`plan` 이 약간 앞서는 것(−25 ms)은 명령 방식의 차이다.** 수집 때 servo 는 목표를 34 ms 뒤(`time_from_start`)에 닿도록 냈고, 재생 sink 는 같은 목표를 `time_from_start = 0` 으로 낸다.
3. **녹화 실측은 레이블보다 늦다** — teleop 145 ms, 트윈 115 ms(Isaac). 학습 레이블이 관측보다 이만큼 앞선 값이라는 뜻이며, 결정된 정의(§2.1)대로다.
4. **트윈 에피소드에서 남는 6.6 mrad 는 회귀가 아니다.** 블록을 쥐고 있던 12~27 초에만 joint5 −16 ~ −37 mrad, joint6 −5 ~ −10 mrad 가 몰려 있고, 그 밖은 0.25 mrad 아래다. 원래 수집의 부하 처짐이 녹화 실측에만 있고, 레이블과 `plan` 재생에는 없다(재생은 장면을 복원하지 않아 블록이 없다). 같은 잔차가 녹화 실측과 레이블 사이에도 그대로 있다(시간 맞춘 뒤 6.58 mrad). servo 연산이 없는 에피소드는 P6 전과 같은 계획을 만든다.
5. **반복 재현성** — 같은 모드끼리 EE 경로 차가 RMS 0.03 ~ 0.11 mm 다.
6. **`plan-exec`(Isaac) 설계에 주는 시사점** — servo 연산은 `plan`(50 Hz 단일점)만으로 이미 녹화와 0.75 mrad RMS · −25 ms 안에 겹친다. 그래서 `plan-exec` 가 servo 연산에서 더 얻을 것은 이 25 ms 정도다.

**`plan-exec` servo 연산 구현 · 실측 (2026-12-12, Isaac):** 설계 선택지는 둘이었다.

1. **설정값 순차 전송(채택)** — 수집 때 JTC 가 받은 것이 "34 ms 뒤에 닿는 단일점"의 연속이었으므로 그대로 낸다. `/servo_setpoints` 는 목표 timestamp만 남기므로 servo `publish_period`(0.034 s, 실측 105건 전부 34.0 ms)만큼 먼저 보낸다(`plan_replayer.SERVO_LEAD_SEC`).
2. **다중점 궤적 하나(기각)** — JTC 스플라인이 끼어 수집 때와 보간이 달라진다. 수천 점짜리 궤적이면 정지할 때까지 끝까지 따른다는 문제도 있다.

같은 teleop 에피소드를 `plan-exec` · `plan` 으로 두 번씩 재생한 결과:

| 모드 | 녹화 실측과의 차 (최대 / RMS) | 시간차 | 반복 간 EE 차 (RMS) |
|---|---|---|---|
| `plan-exec` | 3.8 ~ 4.4 / 0.26 ~ 0.39 mrad | −5 ~ −10 ms | 0.29 mm |
| `plan` | 3.8 / 0.75 mrad | −25 ms | 0.01 mm |

1. **`plan-exec` 가 녹화에 더 가깝다** — RMS 가 절반이 되고 시간차가 −25 ms 에서 −5 ~ −10 ms 로 준다. 남는 차는 설정값 대신 sim 시계(60 Hz)에 맞춰 보내는 데서 오는 한 tick 안팎의 지터다.
2. **반복 재현성은 `plan` 이 더 높다**(0.01 대 0.29 mm). `plan-exec` 의 전송 시점이 sim 시계 tick(16.7 ms)에 걸리기 때문이다.
3. **정지(Stop)** — servo 연산 도중 멈추면 팔은 0.2 초 안에 그 순간의 계획 자세(실측보다 약 145 ms 앞선 자리, 이 시험에서 11.3 mrad 앞)로 가서 선다. 그 뒤 3 초 동안 움직임은 0 이다. 설정값을 하나씩 보내므로 정지는 다음 설정값 전에 듣는다(시계 폴링 2 ms).
4. **트윈 에피소드 회귀 없음** — 트윈 연산은 예전처럼 다중점 궤적 한 건이다. `plan` 과의 EE 차는 RMS 0.47 mm 다.
5. **펑션베이** — 이 실측 때는 실행기가 JTC 가 아니면 거부했다. 같은 날 아래 설계대로 구현 · 실측했다.

**펑션베이 `plan-exec` servo 연산 설계 (2026-12-12, 같은 날 구현 · 실측 — 결과는 이 목록 뒤):** Isaac 과 같은 원칙이다. **수집 때 실행기가 받은 명령을 같은 모양으로 다시 낸다.**

수집 때 펑션베이 servo 경로는 이랬다. servo 가 34 ms 마다 `/servo_node/commands`(`Float64MultiArray`)를 내고, `servo_command_bridge` 가 그것을 **그대로** `/input/panda_joint`(`JointState`, 이름은 프로파일 `arm_command.joint_names`, `velocity` 0)로 옮긴다. 보간도 중력 보상도 없다. 기록 노드는 bridge 와 같은 메시지를 탭으로 받아, **받은 timestamp를 목표 timestamp로** 남긴다(목표 − 수신 ≈ 0).

1. **설정값 i 를 그 목표 timestamp에 `/input/panda_joint` 로 하나씩 낸다.** 앞당김(lead)은 0 이다 — 기록 노드와 bridge 가 같은 메시지를 거의 같은 순간에 받았고, bridge 한 단계는 1 ms 안팎이다. Isaac 의 34 ms 앞당김은 servo 가 `time_from_start` 로 미래 목표를 낸 데서 온 것이라 여기에는 없다. 그래서 `PlanExecReplayer` 의 `servo_lead_sec` 은 백엔드별 값이 된다(Isaac `SERVO_LEAD_SEC` 0.034, 펑션베이 0).
2. **메시지는 bridge 출력과 같게 만든다** — 이름 · `position` · `velocity` 0(비우면 시뮬레이터가 통째로 버린다, 루트 CLAUDE.md), `effort` 비움.
3. **중력 보상을 얹지 않는다.** 수집 때 servo 경로에 우리 보상이 없었으므로, 같은 명령을 내야 같은 자리에 선다. 트윈 연산은 지금처럼 `TrajectoryStreamer`(보상 포함)로 보낸다 — 그것도 수집 때와 같다. 각 출처가 수집 때 자기 경로를 그대로 재현하므로, **`t1` 도 P2(벤더 보상)를 기다릴 이유가 없다.** 그 전 설계가 "`t1` 은 P2 뒤"였던 것은 servo 연산도 스트리머로 보내는 것을 전제했기 때문이다.
4. **조건: 수집 때와 같은 씬 · 보상 상태에서 재생한다.** P2 반영 전에 `t1` 에서 모은 servo 설정값에는 처짐 되읽기가 들어 있다(펑션베이 servo 는 관측 관절값을 본다). 벤더 보상이 들어간 솔버에서 그것을 다시 내면 수집 때와 다른 자리에 선다. 에피소드 metadata 에는 `backend` 만 있고 `sim_scene` · 보상 상태는 없으므로, 지금은 재생하는 사람이 맞춰야 한다. 거부하려면 R4 metadata 에 `sim_scene` 을 더하는 것이 먼저다.
5. **구현 자리.** `JointTrajectoryRunner.run_setpoints` 에 JGPC 갈래를 더한다 — 스트리머를 거치지 않고, 프로파일의 `arm_command_format` 으로 메시지를 만드는 발행자 하나로 낸다(펑션베이는 `JointState`). `PlanExecReplayer` 의 거부 조건(`mode != 'jtc'`)을 푼다. 시계는 Isaac 과 같이 노드의 ROS 시계다(펑션베이는 벽시계).
6. **WSL 정지 뒤 밀린 설정값(열린 점).** 약 34 초마다 약 1 초 시스템이 멈춘다. Isaac 판은 밀린 점을 몰아 보낸다(JTC 는 마지막 점이 이긴다). 시뮬레이터는 받은 명령을 보간하지 않으므로, 몰아 보낸 30건 가까운 설정값 중 의미 있는 것은 마지막 하나다. **이미 지난 설정값은 건너뛰고 지금 시점의 최신 하나만 보내는 것을 권한다.** 수집 때도 그 1 초 동안 servo 와 bridge 가 함께 멈춰 명령이 없었으므로, 어느 쪽도 수집 때를 정확히 재현하지는 않는다. 실측으로 정한다.
7. **정지(Stop).** 펑션베이 팔은 마지막 명령에 선다. 다음 설정값을 보내지 않으면 그 자리에 서므로 `hold` 는 할 일이 없다(지금도 JGPC 에서는 아무것도 안 한다).
8. **`plan` 과의 차이를 알고 본다.** `plan` 은 `JointCommandSink` 가 펑션베이에서 **모든 레이블에 보상을 얹는다**. 그래서 `t1` 의 servo 연산을 `plan` 으로 재생하면 팔이 수집 때 처진 자리가 아니라 레이블 자리에 선다. `plan-exec` 는 수집 때 처진 자리를 재현한다. 두 모드의 차이가 `t1` 에서 처짐 크기만큼 나는 것은 정상이다. `r2`(벤더 보상)에서는 둘 다 보상이 없으므로 그 차가 없어야 한다.
9. **검증.** Isaac 과 같은 대조다(위 표). 같은 teleop 에피소드를 `measured` · `plan` · `plan-exec` 로 두 번씩 재생하고, 재생 중 `/joint_states` 를 녹화 실측과 비교한다. 예상은 `plan-exec` 가 녹화와 시간차 0 근처, RMS 는 시뮬레이터의 반복 잡음 수준이다. 반복 재현성은 WSL 정지가 끼는 회차와 안 끼는 회차를 나눠 본다. 트윈 에피소드 회귀(트윈 연산은 예전처럼 스트리머)도 함께 본다.

**펑션베이 `plan-exec` 구현 · 실측 (2026-12-12, `MMR-Build_261209` `t1`):** 위 설계 1~7 그대로다. `JointTrajectoryRunner.run_setpoints` 가 JGPC 이면 스트리머를 거치지 않고 프로파일 형식(`JointState`, `velocity` 0, `effort` 비움, 보상 없음)으로 설정값을 목표 timestamp에 하나씩 낸다. 다음 설정값의 timestamp도 이미 지났으면 건너뛴다(`last_skipped_setpoints`, 건너뛴 수를 로그로 남긴다). `PlanExecReplayer` 의 앞당김은 실행기 모드에서 정한다(`default_servo_lead_sec`: JTC 0.034 s, 그 밖 0). 재생 GUI 의 노드를 Tk 없이 띄워 P1a 보통 에피소드 둘(servo 연산 2 · 설정값 126, 5.1 s, 움직임 최대 217 · 246 mrad)를 세 모드로 두 번씩 재생했다. 원자료 · 에피소드는 확인 뒤 삭제했다.

| 모드 | 녹화 실측과의 차 (최대 / RMS) | 시간차 (+ = 재생이 늦다) | 시간 맞춘 뒤 RMS | 끝 자세 |
|---|---|---|---|---|
| `plan-exec` | 3.9 ~ 4.9 / 1.19 ~ 1.42 mrad | 0 ~ +5 ms | 1.19 ~ 1.29 mrad | 0.00 mrad |
| `plan` | 4.2 ~ 4.9 / 1.49 ~ 1.59 mrad | −5 ~ +5 ms | 1.42 ~ 1.57 mrad | 1.00 mrad |
| `measured` | 23.4 ~ 27.2 / 15.3 ~ 17.5 mrad | +155 ms | 1.46 ~ 1.56 mrad | 0.02 ~ 0.03 mrad |

1. **`plan-exec` 는 예상대로 녹화와 시간차 0 근처다.** 보낸 명령은 4회 모두 126/126 건이 녹화 설정값과 같은 값이고, 보낸 timestamp − 목표 timestamp가 중앙값 +0.7 ~ +0.8 ms 다. 명령→실측 지연이 녹화 130 ~ 140 ms, 재생 140 ms 로 같다 — 시뮬레이터가 같은 명령에 같게 응답한다.
2. **`plan` 은 끝 자세가 1.00 mrad 어긋난다** — 설계 8 대로다. `plan` 은 레이블에 중력 보상을 얹으므로 수집 때 처진 자리가 아니라 레이블 자리에 선다. 이 에피소드에서 그 차가 1 mrad 이고, 움직이는 동안의 RMS 차(1.5 대 1.2 mrad)도 이것이다. Isaac 과 달리 `plan` 이 앞서지 않는 것은 펑션베이 servo 경로에 `time_from_start` 앞당김이 없어서다.
3. **`measured` 는 155 ms 늦다** — 녹화 실측의 추종 지연 위에 재생의 추종 지연이 한 번 더 얹힌다(Isaac 115 ms). 시간을 맞추면 모양은 같다.
4. **반복 재현성** — 같은 모드끼리 시간차는 5 ms 안, RMS 는 0.2 mrad 안에서 같았다. 이 짧은 에피소드들에는 WSL 정지가 끼지 않았다.
5. **밀린 설정값 건너뛰기(설계 6)** — 재생 프로세스를 첫 연산 도중 1 s 멈춰(SIGSTOP) 정지를 흉내 냈다. 풀린 뒤 이미 지난 28/63 건을 건너뛰고 그 순간의 최신 설정값(#58)을 바로 보낸 다음, 6 ms 뒤 다음 설정값부터 원래 일정으로 돌아갔다. 끝 자세는 0.00 mrad 다. 정지 동안 팔은 마지막 명령에 서 있다가 최신 자리로 한 번에 간다 — 수집 때도 그 구간에는 명령이 없었으므로 어느 쪽도 정확한 재현은 아니다. 시뮬레이터 자체가 멈추는 실제 WSL 정지는 이 회차들에 끼지 않아 보지 못했다. 같은 날 저녁 66 s 짜리 연속 teleop 에피소드(servo 연산 하나 · 설정값 1952)를 모아 `plan-exec` 로 세 번 재생했지만, 수집 79 s · 재생 약 80 s × 3 · 따로 지켜본 3 분 동안 정지가 한 번도 없었다(관절 보고 수신 간격 최대 60 ms). 12-09 무렵의 '약 34 s 마다 약 1 s' 정지가 지금 이 기계에는 없다. 세 재생은 1952/1952 건을 모두 보냈고(최대 전송 간격 38 ms), 녹화와 RMS 1.43 ~ 1.44 mrad 였다. 원자료 · 에피소드는 확인 뒤 삭제했다.
6. **트윈 에피소드 회귀 없음** — 트윈 연산은 예전처럼 스트리머(보상 포함)로 간다. 12-06 에피소드 16(트윈 연산 6, 67 s)을 `plan-exec` · `plan` 으로 재생해 두 모드 차가 RMS 1.91 mrad(최대 7.8)였다. 지금 고정물 배치가 녹화 때와 달라 손끝이 지금 고정물 근처로 내려가지 않는 에피소드를 골랐다. 두 모드 모두 녹화 실측과는 5 ~ 10 s 구간에서 최대 0.7 rad 어긋나는데, 그 구간의 움직임에 실행 궤적(R1)이 없어 레이블 자체에 빠져 있는 것이다(P6 와 무관한 12-06 데이터의 성질).
7. **측정 조건 함정** — 측정 도중 시뮬레이터가 실시간의 0.35 배로 느려진 적이 있다. 관절 보고 17 Hz · 카메라 3.5 Hz 로 함께 떨어지고, 같은 명령에 대한 응답이 달라져 모든 모드가 녹화와 4 ~ 5 mrad 어긋났다. 같은 PC 에서 다른 동영상을 보고 있었고, 그것을 그만두고 시뮬레이터 창을 앞으로 가져오자 50 Hz · 1.0 배로 돌아왔다. 둘 중 무엇이 원인인지 가르지는 않았지만 사용자는 동영상 재생(GPU · CPU 경합)으로 본다. 측정 중에는 같은 PC 에서 다른 부하를 돌리지 않고, 대조 전에 `/output/panda_joint` 의 주기와 raw stamp 진행 비율을 본다.
8. **따로 본 것 — 시작 자세 이동의 `get_parameters` 시간 초과(고쳤다)** — 약 30 회 중 몇 번, 에피소드 시작 자세로 옮길 때 `/move_group/get_parameters`(SRDF 조회) 응답을 30 s 기다리다 실패했다. 원인은 DDS 발견 경합이다. `wait_for_service` 는 클라이언트가 서버를 찾았는지만 보고, Humble FastDDS 서버는 클라이언트의 응답 수신자와 연결되기를 100 ms 만 기다린 뒤 응답을 보내 버려, 발견이 느린 이 호스트에서는 새 클라이언트의 첫 응답이 가끔 사라진다(mock 스택에서 새 프로세스의 첫 요청 3 ~ 7 %). 측정 드라이버가 회차마다 새 프로세스였으므로 매번 첫 조회였다. 상태를 바꾸지 않는 조회에 `ros2_utils.call_query_with_resend` · `_async` 를 두어 응답이 없으면 2 s 마다 같은 클라이언트로 다시 보낸다(SRDF 조회 둘 · 스트리머의 컨트롤러 관절 조회). 고친 뒤 mock 스택에서 새 프로세스의 첫 SRDF 조회를 동기 · 비동기 경로로 40 회씩 돌려 모두 성공했다(동기 최대 1.65 s; 비동기는 서비스 발견 전에 첫 요청을 보내므로 9 회가 다시 보내기로 살아났고 가장 늦은 것이 18.1 s). 펑션베이 스택(같은 날 저녁)에서도 동기 · 비동기 20 회씩 모두 성공했지만, **응답을 잃는 일이 mock 보다 훨씬 잦고 길었다** — 동기 6 회 · 비동기 9 회가 다시 보내기로 살아났고, 9 ~ 11 번째 요청에서야 응답이 온 경우가 있었다(16 ~ 20 s). 서버가 새 클라이언트의 응답 수신자를 찾는 데 그만큼 걸린 것이다. 한도 30 s(`READY_TIMEOUT_SEC`)에 가깝다. 그래서 조회 클라이언트를 `MoveGroupClient` · `TrajectoryStreamer` 생성자에서 한 번 만들어 되쓰게 했다 — 첫 조회 전에 발견이 진행된다. 같은 스택에서 생성 직후 조회는 첫 요청 응답 3/10(최악 5번째 요청 · 9.0 s), 10 s 뒤 9/10(최악 5.7 s), 20 s 뒤 8/8 이었다. 생성 직후 조회하는 경로를 위해 다시 보내기는 그대로 둔다. 이 기간 재생 GUI 경로(재생 세 번)에서는 다시 보내기가 필요 없었다.

---

## 5. 레이블 통일 후에도 남는 데이터 분포 차이

레이블의 형식과 물리적 의미는 통일되지만, 시연 출처에 따른 데이터 분포 차이는 그대로 남는다.

| 특성 | 트윈 연산 (`twin`) | teleop · leader-follower |
|---|---|---|
| **궤적 매끄러움** | 매끄럽고 결정적, 연산 간 명확한 정지 구간 존재 | 속도 변동이 크고 망설임 · 미세 수정 빈번 |
| **경유점 밀도** | 데카르트 연산은 TOTG 재샘플로 최대 약 10 Hz (100 ms; 속도 배율이 낮으면 더 성기다) | servo 주기 약 34 ms 간격 (`publish_period`) |
| **보간 방식** | 3차 Hermite (속도 포함) | 선형 보간 (속도 미포함) |

동일한 export 포맷 안에서 두 출처는 같은 action 형식과 평가 timestamp 규칙을 사용한다(§2.4.1).

ACT 정책은 이러한 다중 모드(multimodal) 분포를 비교적 잘 수용하는 편이지만, 두 출처를 혼합하여 학습 데이터셋을 구성할 때는 다음을 권장한다.

- `export` 단계에서 `demonstration_source` 기준으로 출처를 선택하거나(`--demonstration-source`) 혼합 비율을 조정할 수 있도록 지원한다(`--source-ratio`, 2026-12-12 구현, §4.4).
- 혼합 데이터셋을 생성하기 전에 출처별 정규화 통계(평균·표준편차)를 먼저 비교하여 분포 편향 여부를 점검한다.

---

## 6. 향후 실행 계획 (제안)

1. **[실측 — 최우선]** Isaac에서 `moveit_servo`의 `header.stamp` · `time_from_start`와 JTC의 보간 동작을 대조해 §2.3.3의 `target_stamp` 산정 규칙을 검증한다. 함께 실측할 항목: **무입력 시 servo 발행 중단 여부**(§2.4 규칙 2), 에피소드 시작·종료 경계 명령, §4.6의 무입력 드리프트.
2. ~~**[결정]** `/servo_setpoints` DB 적재 경로 확정(§2.3.2)~~ — 2026-12-11 C(`JointState` 재사용, `header.stamp` = 목표 timestamp)로 확정. 1단계 실측에서 수신 timestamp가 진단에 계속 필요하다고 판단되면 A(전용 메시지 · 테이블)로 다시 연다.
3. ~~**[완료]** 에피소드별 유효 연산 검사(§4.2) 구현~~ — 2026-12-10 완료.
4. **[검증]** export 쪽(P1b)과 기록 쪽(P1a — servo 출력 채널 분리 · 설정값 기록 노드 · launch 배선)은 2026-12-11 구현 완료. Isaac 검증은 2026-12-11 에 마쳤고(§4.1), 남은 것은 펑션베이 검증이다.
4a. ~~**[구현]** 시연 출처 · metadata 배선(P3, §4.4)~~ — 2026-12-11 완료. 출처별 비율 조정도 2026-12-12 완료.
5. **[범위 결정 후 착수]** FunctionBay teleop 수집 여부와 leader-follower 그리퍼 방침(§4.3 · §4.5)을 확정한 뒤 해당 항목을 진행한다.
6. **[구현 · 검증]** 재생 GUI `plan`의 servo `Operation` 지원은 2026-12-11 완료(§4.7)했고, Isaac 실기 대조는 2026-12-12 통과(§4.7 결과 표)했다. `plan-exec` 의 servo 연산은 Isaac 에서 2026-12-12 구현 · 실측했고, 펑션베이는 남았다. FunctionBay `plan-exec`는 §4.7 끝의 설계 초안(무보상 설정값 순차 전송)을 따르며, 그 방식이면 `t1`도 P2를 기다리지 않는다. 다만 재생은 수집 때와 같은 씬 · 보상 상태에서 한다.
7. **[문서 이관]** 본 방안이 최종 채택되면 [결정_기록.md](결정_기록.md)의 결정 3("데이터 출처는 당분간 트윈 연산만")을 갱신하는 항목을 추가하고, [미구현_목록.md](미구현_목록.md)로 작업 항목을 이관한다.

---

## 부록 A. 검토 이력

*아래 내용은 모두 본문에 반영되어 있으며, 변경 경위를 추적하기 위한 이력으로 남긴다.*

### A.1 1차 검토 (2026-12-10)
- **설계 전환:** 녹화 시점 고정 길이 조각 R1·R2 방안 기각 → 스트림 녹화 + export 변환 방안 채택(§3).
- **사실 정정:** R1 0건 시 export 동작을 조건별 표로 정정(§1.2), `metadata.source` 키 충돌에 따라 `demonstration_source` 신설(§4.4), `teleop_mirror` 그리퍼 미배선 시 전 구간 `open` 동작 정정(§4.5), L2 vs. L3 비교 시 DDS 수신 timestamp 지연 포함 명시(§4.1).

### A.2 2차 검토 (2026-12-10)
- **Isaac 출력 채널 분리:** JTC 입력 토픽 공유로 인한 오기록 방지를 위해 servo 전용 토픽(`/servo_node/joint_trajectory`) + 기록 노드 relay 구조로 변경(§2.3.1), 제어 스택 launch에서 기동.
- **중첩 제외 규칙 분리:** 기존 `overlapping`(트윈끼리, 경고만)과 분리하여 출처 간 중첩(`cross_source_overlap` / `mixed_command_sources`)만 기본 제외(§2.4 규칙 5).
- **공백 분할 전제 보완:** 무입력 시 servo 발행 중단을 실측 확인 필요 가정으로 명시(§2.4 규칙 2).
- **세부 규약 보강:** DB 적재 경로 A/B, `use_sim_time` 전달, 시작·종료 경계 비대칭성, LeRobot v3의 관절 순서 자동 추론, 재생 GUI `plan`/`plan-exec` 지원(P6) 추가(§2.3, §2.5, §4.7).

### A.3 사실 대조 보정 (2026-12-11)
- **R1 발행 지점 정정:** JTC는 결과 콜백이 아니라 goal 전송 직전(`_begin_motion`)에 발행한다(§1.1).
- **공백 분할 전제 보강:** 두 백엔드가 같은 servo 설정을 쓰고 293건 실측은 Isaac 한정임을 명시, FunctionBay WSL 주기 정지(약 34초마다 약 1초)가 공백 분할을 일으킬 수 있음을 추가(§2.4 규칙 2).
- **포맷별 평가 규칙 정정:** LeRobot v3 격자 시작점(에피소드 시작과 첫 프레임 중 늦은 쪽)과 NPZ `Δ` 기본값을 코드에 맞춤(§2.4.1), TOTG 경유점 간격을 '최대 약 10 Hz'로 정정(§5).
- **용어:** timestamp를 뜻하는 '시각'을 'timestamp'로 통일.
- **FunctionBay 채널 구조 추가:** servo 전용 토픽(`/servo_node/commands`)이 이미 있어 relay 없이 탭 구독으로 기록함을 다이어그램과 함께 명시(§2.3.1).
- **P2 적용 범위 한정:** 중력 보상 P2는 우리 보상 씬(`t1`)에만 필요하고 벤더 보상 씬(`r2`)에서는 불필요하며, 어느 경우든 `servo_command_bridge`는 타입 변환을 위해 남음을 명시(§2.3.1 · §4 표 · §4.3 · §4.7 · §6).
- **적재 경로 선택지 C 추가 · 권장:** `/servo_setpoints`를 `sensor_msgs/JointState`로 내고 `header.stamp`에 목표 timestamp를 실어 기존 `joint_states` 적재 · `load_joint_series` 경로를 재사용. 배정과 평가가 같은 timestamp가 되어 경계 비대칭 · 창 필터 · 창 밖 진단이 사라짐(§2.2 · §2.3 · §2.3.2 ~ §2.3.4 · §2.4 · §2.5 · §4.1 · §6).
- **적재 경로 C 확정 · P1b 구현 (2026-12-11):** §2.3.2를 확정으로 바꾸고, §4 표의 P1을 기록 쪽(P1a, 미구현)과 export 쪽(P1b, 구현 완료)으로 나눔. 진단 통계의 실제 기록 위치(필드 / `notes`)를 §2.4 규칙 6에 맞춤(§4.1 · §6).
- **P6 `plan` 구현 (2026-12-11):** 재생 GUI `plan`이 export와 같은 로더로 servo 연산을 합치고, 출처 간 겹침과 `plan-exec`의 servo 연산을 거부(§4 표 · §4.7 · §6).
- **P3 배선 구현 (2026-12-11):** 세션 노드 기본 metadata 병합, `rdfp_collect` 프로파일 값 · 출처 인자, 트윈 · `teleop_keyboard` 의 자기 출처, `teleop_keyboard` 성패 키 `S` · `F`, export `--demonstration-source` 와 `manifest.selection`(§4 표 · §4.4 · §6).
- **P1a 구현 (2026-12-11):** 설정값 기록 노드 `servo_setpoint_recorder`(Isaac relay · FunctionBay 탭), Isaac 프로파일 `servo.command_out_topic`, 두 launch 배선, `recording_topics.list` 등록. Humble servo 의 stamp 0 을 수신 timestamp로 대체하는 규칙을 명시(§4 표 · §4.1 · §6).
- **P2 방향 결정 (2026-12-11):** 펑션베이 `t1` 의 중력 보상은 우리 servo 경로에 넣지 않고 벤더 솔버 보상(요청 목록 A-1 `t1` 잔여)으로 해결하기로 함. 브리지 보상안은 대안으로 남김(§1 · §2.3.1 · §2.3.2 · §4 표 · §4.3 · §4.7 · §6).
- **FunctionBay 기록 노드 수집 전 점검 (2026-12-11):** `run_collect_functionbay.sh` 가 `servo_setpoint_recorder` 의 servo 출력 구독을 확인하고 없으면 경고(트윈 수집은 막지 않음, §4.1).
- **P5 Isaac 재측정 (2026-12-11):** 유휴 드리프트 A~E 다섯 경우 모두 출력 · 기록 0 건, 0.00 mrad. 조건은 twist stamp 가 servo 와 같은 시계일 것(§4 표 · §4.6).
- **Isaac 1단계 나머지 · 실 teleop 수집 (2026-12-11):** 조작감 · 혼입 시험 통과, 실제 `teleop_keyboard` 수집에서 R4.8 확인. `>` 로 닫힌 에피소드의 출처 누락을 발견(§4.1 · §4.4).
- **`>` 출처 누락 수정 (2026-12-12):** teleop 이 에피소드 중 세션 종료 전에 출처를 실어 에피소드를 닫고, 세션 노드가 그 경로에서도 빠진 키를 경고(§4.4).
- **P6 `plan` 실기 대조 (2026-12-12, Isaac):** teleop 에피소드에서 `plan` 재생이 녹화와 0.75 mrad RMS · −25 ms 로 겹치고 `measured` 는 115 ms 늦다. 트윈 에피소드는 회귀 없음(남는 차는 파지 중 부하 처짐)(§4 표 · §4.7 · §6).
- **P6 `plan-exec` Isaac 구현 (2026-12-12):** servo 연산을 설정값 순차 전송으로 재현. 녹화와 0.26 ~ 0.39 mrad RMS · −5 ~ −10 ms, 정지 실측, 트윈 회귀 없음. 펑션베이는 계속 거부(§2.3.1 · §4 표 · §4.7 · §6).
- **P6 `plan-exec` 펑션베이 구현 (2026-12-12):** servo 연산을 bridge 출력 모양(무보상, 앞당김 0)으로 목표 timestamp에 순차 전송, 밀린 설정값은 건너뜀. `t1` 실측에서 녹화와 1.19 ~ 1.42 mrad RMS · 0 ~ +5 ms, 정지 흉내 시험 · 트윈 회귀 없음(§4 표 · §4.7).
- **P3 출처 비율 조정 (2026-12-12):** export `--source-ratio` · `--source-ratio-seed`. 많은 쪽을 무작위로 덜어 내고, `manifest.selection` 에 비율 · 시드 · 선택 건수를 남기며, export 제외로 비율이 틀어지면 경고(§4 표 · §4.4 · §5 · §6).
- **펑션베이 인계 준비 (2026-12-12):** P5 펑션베이 측정 스크립트 `fb_servo_idle.py` 와 절차(당시 펑션베이 검증 절차 §3.5 — 지금은 [teleop_P1a_검증_절차.md](teleop_P1a_검증_절차.md) §3.5)를 더함. 펑션베이 `plan-exec` servo 연산 설계 초안을 씀 — 무보상 설정값 순차 전송(앞당김 0)이라 `t1` 도 P2 를 기다리지 않는다(§4 표 · §4.6 · §4.7 · §6).
