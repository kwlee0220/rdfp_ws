# rdfpctl 사용자 가이드

> **종류** — 사용자 가이드 (구현 반영). 코드는 `src/rdfpctl/` · `scripts/rdfpctl` 이다.
>
> **요약** — `rdfpctl` 은 학습 데이터 생성 과정에서 사용하는 시뮬레이터 기동, 데이터 수집, rosbag 관리, DB 적재, 학습 샘플 내보내기, 재생 명령을 `rdfpctl <대상> <동작>` 이라는 공통 형식으로 제공하는 명령줄 도구다. 기능을 새로 구현하지 않으며, 실행 환경을 설정한 뒤 기존 스크립트 · `ros2 run` · `ros2 launch` 를 실행한다.

## 목차

1. [개요](#1-개요)
2. [시작하기](#2-시작하기)
3. [명령 체계 한눈에 보기](#3-명령-체계-한눈에-보기)
4. [작업 흐름별 사용 예](#4-작업-흐름별-사용-예)
5. [명령 레퍼런스](#5-명령-레퍼런스)
6. [실행 시 알아 둘 사항](#6-실행-시-알아-둘-사항)
7. [문제 해결](#7-문제-해결)
8. [동작 방식](#8-동작-방식) — 이하 개발자용
9. [설계 결정](#9-설계-결정)
10. [명령 추가와 변경](#10-명령-추가와-변경)
11. [관련 파일](#11-관련-파일)

1~7장은 사용자를 위한 안내이고, 8~10장은 `rdfpctl` 을 유지보수하거나 새 명령을 추가하는 개발자를 위한 안내다.

---

## 1. 개요

### 1.1 rdfpctl 이 하는 일

`rdfpctl` 은 **디스패처**다. 사용자가 입력한 명령에 대응하는 하위 명령을 명령 표에서 조회하고, 필요한 실행 환경(`.rdfprc`)을 적용한 뒤 해당 명령을 실행한다. 따라서 사용자는 셸마다 어떤 설정 파일을 source 했는지 신경 쓰지 않아도 된다.

```mermaid
flowchart LR
    U["사용자<br/>rdfpctl bag record"] --> R["rdfpctl<br/>명령 표 조회"]
    R --> E["bash<br/>.rdfprc 적용"]
    E --> S["하위 명령<br/>scripts/rosbag.sh record"]
    S --> F["최종 프로세스<br/>ros2 bag record"]
```

각 단계는 새 자식 프로세스를 생성하지 않고 **현재 프로세스를 다음 프로그램으로 교체(`exec`)** 한다. 따라서 `rdfpctl` 을 실행한 프로세스의 PID 가 최종 프로세스인 `ros2 bag record` 까지 유지되고, 최종 프로세스의 종료 코드가 그대로 반환된다(8.2절).

### 1.2 다루는 범위

| 지원 범위 | 제외 범위 |
|---|---|
| Isaac 시뮬레이터 기동, 로봇 스택 · 트윈의 시작과 종료 | `robot-twin-client` 의 명령(`robot-twin-*`) — 별도 저장소이며, ROS 환경을 적용하지 않은 가상환경에서 실행된다 |
| 수집(수집 계층 · rosbag 녹화), 텔레오퍼레이션 | `rdfp-train` — 별도 저장소이며, 학습용 가상환경에서 실행된다 |
| rosbag 조회 · 정리, DB 적재 · 점검 · 관리 | launch 가 시작하는 **노드**(`rdfp_camera_node` · `rdfp_image_recorder` · `session_control_node` · `teleop_retarget` · `clutch_pedal` 등) |
| 학습 샘플 내보내기, 재생, GUI | 백엔드 진단 스크립트(`scripts/functionbay/fb_*.py` · `scripts/isaac/is_*.py`)와 개발 도구(`check_doc_links.sh` 등) |
| — | 재생 전용 스택 (`./scripts/run_replay_mock.sh`) |

제외 범위의 명령은 기존 이름으로 실행한다. 제외한 이유는 9.3절에 정리했다.

### 1.3 만든 배경

`rdfpctl` 이 생기기 전에는 다음 네 가지가 불편했다.

1. **명령 이름 체계가 세 가지였다.** `./scripts/*.sh`, `ros2 run rdfp <명령>`, `ros2 launch rdfp <launch>` 가 섞여 있어, 각 작업에 사용할 명령 형식을 매번 문서에서 확인해야 했다.
2. **환경 설정을 사용자가 직접 관리해야 했다.** 대부분의 스크립트가 `.rdfprc` 를 적용한 셸을 전제로 하며, 적용하지 않으면 `ros2: command not found` · `RDFP_ROSBAG_DIR is not set` 같은 오류로 중단됐다. 셸마다 적용한 설정이 다르면 데이터 루트가 서로 어긋날 수도 있었다.
3. **같은 패키지 안에서도 이름 규칙이 달랐다.** `init-db` · `episode-delete` 는 하이픈을, `replay_gui` 는 밑줄을 썼고, 사용자가 직접 실행하는 명령과 노드가 한 목록에 섞여 있었다.
4. **같은 이름이 다른 작업을 수행했다.** `ros2 run rdfp export` 는 DB 에서 학습 샘플을 만들고, `./scripts/rosbag.sh export` 는 bag 에서 선택한 에피소드를 DB 에 적재했다.

---

## 2. 시작하기

### 2.1 최초 설정 — 빌드와 PATH

`rdfpctl` 자체는 Python 표준 라이브러리만 사용하므로, 패키지를 빌드하거나 ROS 환경을 적용하기 전에도 실행할 수 있다. 다만 시험을 `colcon test` 로 실행하고 설치본으로도 사용할 수 있도록 패키지로 구성했으므로, 워크스페이스를 빌드할 때 함께 빌드한다.

```bash
cd ~/development/ros/rdfp_ws
colcon build --packages-select rdfpctl    # 다른 패키지와 함께 빌드해도 된다
```

이름만으로 실행하려면 `scripts/` 가 `PATH` 에 있어야 한다. `.rdfprc` 가 `PATH` 를 설정하므로 `rdfp_env`(또는 `source .rdfprc`)를 한 번 실행하면 된다. 셸 프로필(`~/.bashrc`)은 수정하지 않는다.

| 셸의 상태 | 실행 방법 |
|---|---|
| `rdfp_env` 를 실행한 셸 | `rdfpctl …` |
| `rdfp_env` 를 실행하지 않은 셸 | `~/development/ros/rdfp_ws/scripts/rdfpctl …` |
| 워크스페이스 루트에 있는 셸 | `./scripts/rdfpctl …` |

> **참고** — 이미 열려 있던 셸에서는 `rdfp_env` 를 다시 실행해야 `PATH` 와 자동 완성이 반영된다.

### 2.2 환경 점검 — doctor

최초 사용 시 또는 실행 문제가 발생했을 때는 `rdfpctl doctor` 로 환경을 점검한다. 빌드 상태, 오래된 빌드 산출물, 데이터 경로, DB 설정, 필요한 도구를 한 번에 점검한다.

```bash
rdfpctl doctor          # 환경 점검
rdfpctl doctor --db     # DB 접속까지 점검한다
```

```text
[OK  ] workspace — /home/kwlee/development/ros/rdfp_ws
[OK  ] install — 7 packages built
[OK  ] stale build dirs — none under src/
[OK  ] RDFP_DATA_ROOT — /data/rdfp
[OK  ] RDFP_DB_DSN — set (value hidden)
[OK  ] DB — connected
...
0 failed, 0 warning(s)
```

각 항목은 `OK` · `WARN` · `FAIL` · `INFO` 중 하나로 표시되고, 문제가 있으면 해결 방법이 바로 아래 줄에 출력된다. `FAIL` 이 하나라도 있으면 종료 코드가 1 이다. 점검 항목 전체는 5.6.1절에 있다. 명령을 실행할 때마다 `rdfpctl` 이 자동으로 확인하는 것과, `doctor` 로도 드러나지 않는 것은 6.8절에 있다.

### 2.3 첫 명령 실행

명령 목록은 `help` 로 확인하고, 실행할 하위 명령과 환경 설정은 `--dry-run` 으로 확인한다.

```bash
rdfpctl help                                  # 대상 목록
rdfpctl bag --help                            # bag 아래 동작과 각 동작이 실행하는 하위 명령
rdfpctl --dry-run collect start panda_isaac   # 실행하지 않고 실행할 명령만 출력한다
```

`--dry-run` 은 실행할 명령(`command`), 추가하는 환경 변수(`environ`), 환경 설정 방식(`env`), 작업 디렉터리(`cwd`)를 출력한다.

```text
command : /home/kwlee/development/ros/rdfp_ws/scripts/run_collect_isaac.sh
env     : ws (source /home/kwlee/development/ros/rdfp_ws/.rdfprc)
cwd     : /home/kwlee/development/ros/rdfp_ws
```

### 2.4 자동 완성

`rdfp_env` 를 실행한 대화형 bash 에서는 Tab 으로 대상 · 동작 · 백엔드 이름 · 트윈 id 가 완성된다.

```text
$ rdfpctl stack up <Tab>
panda_functionbay  panda_isaac
```

위치 인자 뒤의 옵션은 하위 명령이 정의한 것이라 `rdfpctl` 이 알지 못한다. 그 위치에서는 파일 이름 완성이 동작한다.

---

## 3. 명령 체계 한눈에 보기

### 3.1 명령의 형식

```text
rdfpctl [--dry-run]  <대상>  [<동작>]  [<위치 인자>…]  [하위 명령 인자…]
        └─ 전역 옵션  └─ 명사   └─ 동사     └─ <backend> ·    └─ 해석하지 않고
                                            <id> 등         그대로 전달한다
```

| 부분 | 예 | 설명 |
|---|---|---|
| 전역 옵션 | `--dry-run` | `rdfpctl` 바로 뒤에만 쓴다(6.5절) |
| 대상 | `stack` · `bag` · `db` · `import` | 무엇을 다루는지 나타내는 명사 |
| 동작 | `up` · `record` · `episodes` | 무엇을 할지 나타내는 동사나 짧은 명사. 기본 동작이 있는 대상은 생략할 수 있다(6.3절) |
| 위치 인자 | `panda_isaac` · `rdfp01` · `42` | 실행할 하위 명령을 정하는 데 쓰인다. 허용 값이 정해진 인자는 그 밖의 값을 거부한다 |
| 하위 명령 인자 | `--config "$CFG" --episodes 1-3` | 변경하지 않고 하위 명령에 전달한다 |

### 3.2 작업 흐름과 명령

학습 데이터 생성 흐름에 따라 명령을 배치하면 다음과 같다.

```mermaid
flowchart TD
    subgraph G["① 생성 · ② 수집"]
        A["rdfpctl sim isaac"] --> B["rdfpctl stack up &lt;backend&gt;"]
        B --> C["rdfpctl twin up &lt;id&gt;"]
        C --> D["rdfpctl collect start &lt;backend&gt;<br/>(--with-stack 이면 스택 · 트윈까지)"]
        B --> T["rdfpctl teleop keyboard &lt;backend&gt;"]
    end
    subgraph L["③ 적재"]
        E["rdfpctl bag episodes"] --> H["rdfpctl import [--check]<br/>또는 rdfpctl bag import<br/>(--check 면 적재 뒤 점검까지)"]
    end
    subgraph X["④ 내보내기 · 확인"]
        I["rdfpctl export"]
        J["rdfpctl replay &lt;id&gt; · gui replay"]
    end
    D --> E
    H --> I
    H --> J
```

### 3.3 대상 목록

| 대상 | 범위 | 동작 |
|---|---|---|
| `sim` | 시뮬레이터 | `isaac` |
| `stack` | 로봇 제어 스택 | `up` · `down` · `nodes` · `topics` |
| `twin` | 로봇 트윈(REST 게이트웨이) | `up` |
| `collect` | 수집 | `start` · `layer` |
| `teleop` | 텔레오퍼레이션 | `keyboard` · `mirror` |
| `bag` | rosbag | `record` · `episodes` · `import` · `topics` · `delete` · `clear` |
| `import` | 적재(bag → DB) | (기본) · `check` |
| `db` | 데이터셋 DB | `init` · `stats` · `episodes` · `delete` · `mapping` · `clear` |
| `recordings` | 레코더 영상 | `prune` |
| `data` | 수집 데이터 전체 | `reset` |
| `export` | 학습 샘플 내보내기 | (기본) |
| `replay` | 에피소드 재생 | (기본) |
| `gui` | GUI | `dataset` · `replay` |
| `doctor` · `completion` · `help` | `rdfpctl` 내장 명령 | — |

---

## 4. 작업 흐름별 사용 예

아래 예는 각 터미널에서 `rdfp_env` 를 실행했다고 가정한다. 각 명령은 주석에 적은 터미널에서 실행한다. 백엔드별 사전 준비(시뮬레이터 설정, 펑션베이 기동 순서 등)는 [isaac_bringup_runbook.md](backends/isaac/isaac_bringup_runbook.md) 와 [펑션베이_시뮬레이터_사용법.md](backends/functionbay/펑션베이_시뮬레이터_사용법.md) 를 따른다.

### 4.1 Isaac 수집 한 회차

```bash
# 터미널 1 — 시뮬레이터 (시작까지 약 2분)
rdfpctl sim isaac --gui

# 터미널 2 — 스택 · 트윈 · 수집 계층 · rosbag 을 한 번에
rdfpctl collect start panda_isaac --with-stack --shutdown rdfp

# 터미널 3 — 작업 구동 ("[collect] 준비됐다" 메시지를 확인한 뒤)
cd ~/development/mdtpy/robot-twin-client && .venv/bin/robot-twin-collect --repeat 20
```

스택과 트윈을 따로 시작하려면 다음과 같이 나눈다. 수집 스크립트는 제어 스택과 트윈이 응답하는지 확인하고, 응답이 없으면 종료한다.

```bash
rdfpctl stack up panda_isaac          # 터미널 2 — 제어 스택
rdfpctl twin up panda01               # 터미널 3 — 수집에 필요한 REST 트윈
rdfpctl collect start panda_isaac     # 터미널 4 — 수집 계층과 rosbag 녹화 (--with-stack 없이)
```

### 4.2 펑션베이 수집

펑션베이 시뮬레이터는 Windows 에서 따로 시작하고, 시작 차트가 끝난 뒤 로봇 스택을 시작한다(솔버 · 시뮬레이터 · `ros_tcp_endpoint` · `/scene/start` 는 `rdfpctl` 이 띄우지 않는다 — [펑션베이 사용법](backends/functionbay/펑션베이_시뮬레이터_사용법.md) §2). Isaac 과 마찬가지로 `collect start` 는 트윈이 실행 중이어야 진행된다.

```bash
# 터미널 1 — 스택 · 트윈 · 수집 계층 · rosbag 을 한 번에
rdfpctl collect start panda_functionbay --with-stack --shutdown rdfp

# 터미널 2 — 작업 구동 ("[collect] 준비됐다" 메시지를 확인한 뒤)
cd ~/development/mdtpy/robot-twin-client && .venv/bin/robot-twin-collect-peg --repeat 20
```

구동기 `robot-twin-collect-peg` 는 회차마다 `reset_scene peg_layout` 으로 구멍 · 트레이 자리와 peg 의 시작 고정물을 바꾸고(에피소드 밖, 약 10 초 — 씬을 다시 시작해 팔이 `ready` 로 돌아간다), 에피소드를 열어 peg 를 반대쪽 고정물로 옮겨 꽂은 뒤 닫는다. 실패한 회차는 peg 를 쥔 채 두고 다음 회차의 리셋이 복구한다. `--seed 100` 을 주면 실행 전체가 재현되고, `-v` 는 단계별 진행을 보여 준다. `rdfpctl` 의 대상이 아니므로(§9.3) 그 저장소의 가상환경에서 실행한다.

⚠️ **`--shutdown rdfp` 는 세션이 닫히면 수집 계층만이 아니라 로봇 스택과 트윈까지 내린다**(시뮬레이터 · endpoint 는 남긴다). 스택 · 트윈을 따로 띄워 두고 수집을 여러 번 나눠 돌릴 때는 빼고, 끝낼 때 터미널 1 에서 Ctrl-C 한다.

스택과 트윈을 따로 시작하려면 다음과 같이 나눈다.

```bash
rdfpctl stack up panda_functionbay        # 터미널 1 — 제어 스택
rdfpctl twin up rdfp01                    # 터미널 2 — 수집에 필요한 REST 트윈
rdfpctl collect start panda_functionbay   # 터미널 3 — 수집 계층과 rosbag 녹화 (--with-stack 없이)
```

### 4.3 적재 확인과 학습 샘플 내보내기

```bash
CFG="$RDFP_DATA_ROOT/dataset.yaml"
rdfpctl db init --config "$CFG"           # 새 DB 에서 한 번. 이미 있으면 기존 행은 보존한다
rdfpctl bag episodes --config "$CFG"      # 적재할 에피소드 확인

rdfpctl import --config "$CFG" --check     # 적재한 뒤 이어서 결과를 점검한다

rdfpctl export --config "$CFG" --out "$RDFP_DATA_ROOT/datasets/v2"
```

`$CFG` · `$RDFP_DATA_ROOT` 같은 변수는 `rdfpctl` 이 아니라 **명령을 입력한 셸이 값으로 치환한다.** 따라서 이 셸에도 `.rdfprc` 가 적용되어 있어야 한다(6.6절). 적재가 끝난 bag 은 `rosbag_dir` 밖으로 옮긴다. 시뮬레이터를 다시 시작한 뒤의 bag 과 함께 적재하면 관절 데이터가 오류 메시지 없이 0 건으로 적재된다([데이터셋_적재_운영_가이드.md](collect/데이터셋_적재_운영_가이드.md) §3).

### 4.4 일부만 다시 적재하기

```bash
rdfpctl bag episodes --config "$CFG" --task peg_in_hole              # 범위 확인
rdfpctl bag import   --config "$CFG" --task peg_in_hole --dry-run    # 적재 대상만 출력한다
rdfpctl bag import   --config "$CFG" --task peg_in_hole --only-new   # 새 에피소드만 적재
```

### 4.5 학습 샘플 내보내기

`rdfpctl export` 는 DB 에 적재된 에피소드를 학습 샘플 트리로 만든다. 출력 경로(`--out`)는 없거나 비어 있어야 하며, 옆의 임시 디렉터리에 다 쓴 뒤 이름을 바꿔 게시하므로 중간에 실패해도 불완전한 출력 디렉터리가 남지 않는다. 아래 예는 다음 두 변수를 쓴다.

```bash
CFG="$RDFP_DATA_ROOT/dataset.yaml"
OUT="$RDFP_DATA_ROOT/datasets"
```

| 목적 | 명령 |
|---|---|
| 영상이 있는 에피소드 전부 | `rdfpctl export --config "$CFG" --out "$OUT/v1"` |
| 성공한 에피소드만 | `rdfpctl export --config "$CFG" --out "$OUT/v1_ok" --result success` |
| 지정한 에피소드만 | `rdfpctl export --config "$CFG" --out "$OUT/v1_sub" --episodes 1-30,42` |
| 시연 출처로 | `rdfpctl export --config "$CFG" --out "$OUT/v1_teleop" --demonstration-source teleop_keyboard` |
| 출처 비율을 맞춰서 | `rdfpctl export --config "$CFG" --out "$OUT/v1_mix" --source-ratio twin=1,teleop_keyboard=1` |
| 다른 기계로 옮길 데이터셋 | `rdfpctl export --config "$CFG" --out "$OUT/v1_portable" --copy-media` |
| 행동 chunk 길이 바꾸기 | `rdfpctl export --config "$CFG" --out "$OUT/v1_k50" --chunk-len 50` |
| 비교용 관절-명령 레이블 | `rdfpctl export --config "$CFG" --out "$OUT/v1_cmd" --label joint_command` |
| LeRobot v3 형식 | `rdfpctl export --config "$CFG" --out "$OUT/v1_lerobot" --format lerobot_v3 --fps 10` (`RDFP_LEROBOT_PYTHON` 필요 — 아래) |
| 카메라가 여럿일 때 | `rdfpctl export --config "$CFG" --out "$OUT/v1" --camera-topic /isaac/camera/image_raw` |

- **기본 결과물** — `metadata.json` · `episodes.jsonl` · 에피소드별 `.npz` · `manifest.json`(파일별 sha256)이다. 행동 레이블은 관절-계획(`joint_plan`), chunk 길이 20, 첫 스텝 오프셋 Δ 와 스텝 T_a 는 0.1 s 다(`--delta-sec` · `--step-sec`).
- **`--result success|failure|none`** — 작업 판정(`sessions.success`)으로 선택한다. 기본 선택과 `--episodes` 둘 다에 걸리며, 몇 건이 남았는지 출력한다. 기본은 거르지 않는다 — 실패 에피소드도 유효한 학습 데이터다. `none` 은 판정이 없다는 뜻이며 실패가 아니다(텔레오퍼레이션 수집 등).
- **`--demonstration-source twin|teleop_keyboard|leader_follower|unknown[,…]`** — 시연 출처(`sessions.metadata` 의 `demonstration_source`)로 선택한다. 쉼표로 여럿을 준다. **키가 없는 에피소드는 `unknown`** 이며(출처 규약 이전에 모은 것 · 출처를 남기지 않은 생산자), `unknown` 을 함께 적어야만 들어간다 — `twin` 으로 짐작하지 않는다. 출처별 건수를 출력하고, 고른 조건과 거르기 전 건수가 `manifest.json` 의 `selection` 에 남는다. 기본은 거르지 않는다.
- **`--source-ratio SRC=W[,SRC=W…]`** — 출처를 고르면서 비율을 맞춘다(예: `twin=2,teleop_keyboard=1`). 적지 않은 출처는 빠지므로 `--demonstration-source` 와 함께 주지 않는다. 동작은 다음과 같다.
  1. **많은 쪽을 덜어 내고 복제하지 않는다.** 가장 모자란 출처가 배율을 정하고, 비율을 지키는 범위에서 가장 많이 남긴다. 예: twin 10 · teleop 3 에 1:1 이면 3 · 3, 2:1 이면 6 · 3 이다.
  2. **덜어 낼 에피소드는 `--source-ratio-seed`(기본 0)로 무작위 추출한다.** 같은 시드면 같은 선택이다. 출처마다 따로 섞으므로, 한 출처에 에피소드가 늘어도 다른 출처의 선택은 바뀌지 않는다.
  3. **적은 출처에 에피소드가 하나도 없으면 멈춘다** — 그 비율은 맞출 수 없다.
  4. **고른 뒤 export 가 에피소드를 빼면 비율이 틀어진다.** 신뢰할 수 없는 에피소드(`assumed_full_duration` 등)나 영상 시차가 큰 에피소드가 그렇다. 끝난 뒤 실제 출처별 건수를 다시 세어 어긋나면 경고한다. 비율, 시드, 출처별 선택 건수는 `manifest.json` 의 `selection` 에 남는다.
- **`--episodes` 는 DB 의 에피소드 ID 다** — `rdfpctl db episodes` 의 ID 열이고, `bag episodes` 의 순번과 다르다.
- **`--copy-media`** — mp4 를 트리 안 `videos/` 로 복사한다(`manifest.media_root = "dataset"`). 학습 기계로 옮길 때 `recordings/` 디렉터리를 별도로 복사하지 않아도 된다.
- **`--chunk-len` 은 고려 중인 최댓값으로 둔다** — chunk 를 저장할 때 미리 계산하는데, 스텝 timestamp가 k 와 무관해 k=50 으로 저장한 것의 앞 20개는 k=20 으로 뽑은 것과 같다. 짧은 k 는 잘라 쓰면 되고 다시 내보낼 필요가 없다.
- **`--label joint_command`** — `/target_joint_cmds` 를 보간한 레이블이다. 백엔드마다 보간 방식이 달라 한 백엔드의 데이터에만 쓴다.
- **`--format lerobot_v3`** — 외부 프레임워크와 교환하기 위한 파생 형식이다. ROS 파이썬에는 lerobot 이 없으므로 `export` 가 `RDFP_LEROBOT_PYTHON` 의 파이썬으로 자신을 다시 실행한다. `.rdfprc` 가 이 변수를 학습 venv(`rdfp-train`)로 설정하며, 그 venv 의 준비, `--fps` · `--max-skew-sec` 의 의미와 품질 검사는 [LeRobot_형식_데이터셋_만들기.md](learning/LeRobot_형식_데이터셋_만들기.md) 에 있다 — 품질 검사는 §4.6, 환경 준비와 옵션 사용법은 §6 이다.
- **`--camera-topic`** — 프레임 timestamp를 가져올 카메라다. 카메라가 여럿인데 지정하지 않으면 거부한다(임의로 선택하면 영상과 레이블의 위상이 오류 없이 어긋난다).
- **레이블을 믿을 수 없는 에피소드는 기본으로 제외한다** — 연산 이벤트가 없어 정상 종료로 가정한 에피소드(`assumed_full_duration`)와, 관절-계획 레이블이 쓸 연산이 하나도 없어 레이블이 내내 시작 자세가 되는 에피소드(`no_usable_operation` — 실행 궤적을 남기지 않는 servo · teleop 에피소드는 servo 설정값 스트림이 녹화되지 않았으면 그렇다), 트윈 연산과 servo 가 같은 시간에 팔을 몬 에피소드(`mixed_command_sources`)는 통계에서 제외되고 `.npz` 는 남는다. 포함하려면 `--keep-untrustworthy` 를 지정한다.

### 4.6 정리와 종료

```bash
rdfpctl stack down --dry-run     # 종료할 프로세스를 먼저 확인한다
rdfpctl stack down --ros         # 시뮬레이터는 두고 ROS 스택만 종료
rdfpctl stack down               # Isaac 까지 전부 종료
```

학습 단계처럼 일부러 `.rdfprc` 를 적용하지 않은 셸에서는 절대 경로로 실행한다. `stack down` 은 환경을 설정하지 않는 명령이므로 그 셸에서도 그대로 동작한다.

```bash
~/development/ros/rdfp_ws/scripts/rdfpctl stack down --isaac
```

---

## 5. 명령 레퍼런스

각 표의 **하위 명령** 열이 실제로 실행되는 명령이다. 표에 적지 않은 인자는 모두 하위 명령에 그대로 전달된다. **환경** 열의 `ws` 는 `.rdfprc` 를 적용한 뒤 실행한다는 뜻이고, `-` 는 환경을 설정하지 않는다는 뜻이다(8.1절). 하위 명령의 옵션을 확인하는 방법은 6.2절에 있다.

### 5.1 시뮬레이터 · 스택 · 트윈

| 명령 | 하위 명령 | 환경 | 설명 |
|---|---|:-:|---|
| `rdfpctl sim isaac [--gui\|--headless]` | `scripts/run_isaac_sim.sh` | ws | Isaac Sim 을 시작한다. `--gui`(창 있음)와 `--headless`(창 없음)는 로봇 적재부터 Play 까지 자동으로 진행한다. **옵션 없이 실행하면 빈 스테이지의 전체 편집기가 열리고**, 로봇과 테이블은 터미널에 출력되는 스크립트를 Script Editor 에서 실행해야 나타난다. 펑션베이 시뮬레이터는 Windows 앱이라 대응하는 명령이 없다 |
| `rdfpctl stack up <backend>` | `scripts/run_<backend>.sh` | ws | 로봇 스택을 시작한다. `<backend>` 는 `panda_isaac` · `panda_functionbay` |
| `rdfpctl stack down [--dry-run\|--isaac\|--ros]` | `scripts/kill_stack.sh` | - | 스택을 종료한다. 여기의 `--dry-run` 은 `kill_stack.sh` 의 옵션이다(6.5절) |
| `rdfpctl stack nodes` | `scripts/list_rdfp_nodes.sh` | ws | 실행 중인 rdfp 노드 목록 |
| `rdfpctl stack topics` | `scripts/list_rdfp_topics.sh` | ws | 실행 중인 rdfp 토픽 목록 |
| `rdfpctl twin up <id> […]` | `scripts/run_robot_twin.sh --twin <id> …` | ws | 트윈을 시작한다. `<id>` 는 `panda01`(Isaac) · `rdfp01`(펑션베이) |

### 5.2 수집 · 텔레오퍼레이션

| 명령 | 하위 명령 | 환경 | 설명 |
|---|---|:-:|---|
| `rdfpctl collect start <backend> […]` | `scripts/run_collect_isaac.sh` · `scripts/run_collect_functionbay.sh` | ws | 수집 계층과 rosbag 녹화를 함께 시작한다. 제어 스택과 트윈이 실행 중이어야 하며, `--with-stack` 을 지정하면 둘을 직접 시작한다 |
| `rdfpctl collect layer <backend> […]` | `ros2 launch rdfp rdfp_collect.launch.py backend:=<backend> …` | ws | 수집 계층만 시작한다(rosbag 없음). 뒤에 launch 인자를 붙일 수 있다 |
| `rdfpctl teleop keyboard <backend>` | `scripts/run_teleop_keyboard.sh` (`TELEOP_BACKEND=<backend>`) | ws | 키보드 텔레오퍼레이션 |
| `rdfpctl teleop mirror […]` | `ros2 launch rdfp teleop_mirror.launch.py …` | ws | 리더–팔로워 미러링 |

`collect start` 와 `collect layer` 의 차이는 다음과 같다.

| | `collect start` | `collect layer` |
|---|---|---|
| 수집 계층(세션 · 레코더 · `/target_joint_cmds`) | 시작한다 | 시작한다 |
| rosbag 녹화 | 함께 시작하고, 끝날 때 SIGINT 로 정상 종료한다 | 시작하지 않는다 |
| 사전 점검(제어 스택 · 트윈 · 녹화 목록 · 레코더 출력 위치 · 백엔드 확인) | 한다 | 하지 않는다 |
| 사용 시점 | 실제 학습 데이터 수집 | 개발 · 디버깅, 녹화를 따로 할 때 |

### 5.3 rosbag

| 명령 | 하위 명령 | 환경 | 설명 |
|---|---|:-:|---|
| `rdfpctl bag record […]` | `scripts/rosbag.sh record …` | ws | 녹화한다. Ctrl+C 로 끝낸다 |
| `rdfpctl bag episodes […]` | `scripts/rosbag.sh list-episodes …` | ws | bag 에 담긴 에피소드와 DB 적재 여부를 표시한다 |
| `rdfpctl bag import […]` | `scripts/rosbag.sh export …` → `ros2 run rdfp rosbag export` | ws | bag 목록에서 **선택한 에피소드만** DB 에 적재한다 |
| `rdfpctl bag topics […]` | `scripts/rosbag.sh list-topics …` | ws | 녹화된 토픽을 요약한다 |
| `rdfpctl bag delete […]` | `scripts/rosbag.sh delete …` | ws | 선택한 에피소드를 bag 에서 삭제한다 |
| `rdfpctl bag clear […]` | `scripts/rosbag.sh clear …` | ws | bag 루트 아래 녹화가 끝난 세션을 전부 삭제한다 (녹화 중 · 비정상 종료 세션은 `--include-unfinished` 를 지정할 때만) |

#### 5.3.1 에피소드 선택 인자

`bag episodes` · `bag import` · `bag delete` 는 에피소드 선택 인자가 같다. 따라서 `bag episodes` 로 범위를 확인한 뒤, 같은 인자를 그대로 `bag import` 나 `bag delete` 에 지정하면 된다.

| 인자 | 선택 기준 |
|---|---|
| `--dates YYYY-MM-DD …` | 녹화 날짜(날짜 폴더). 여러 날짜는 공백으로 구분한다 |
| `--task <이름>` | 작업 이름 |
| `--result success\|failure\|none` | 작업 판정. `none` 은 판정 없음이며 실패가 아니다 |
| `--since` · `--until` | 시간 범위(로컬 시간, `'YYYY-MM-DD HH:MM[:SS]'`) |
| `--episodes 3-7,9` | `bag episodes` 목록의 순번. 순번은 bag 이 늘어나면 바뀌므로 스크립트에서는 `--start-ns` 를 쓴다 |
| `--start-ns <ns>` | 에피소드 시작 키(자연 키). 여러 번 지정할 수 있다 |
| `--only-new` (`bag import`) · `--exported` (`bag delete`) | 아직 적재하지 않은 것 · 이미 적재한 것 |

인자의 정확한 문법과 동작은 [rosbag_명령_가이드.md](collect/rosbag_명령_가이드.md) §4 를 따른다.

#### 5.3.2 녹화 종료와 metadata.yaml

`bag record` 는 Ctrl+C(SIGINT)로 끝내야 한다. rosbag2 는 SIGINT 를 받아야 `metadata.yaml` 을 남기고, 이 파일이 없는 세션은 오류 메시지 없이 적재 대상에서 제외된다. `bag record` 실행 경로에서는 각 단계가 `exec` 로 다음 명령을 실행하므로 녹화 프로세스까지 PID 가 유지된다(8.2절). 따라서 백그라운드로 실행할 때 저장한 `$!` 가 곧 `ros2 bag record` 의 PID 이며, 이 PID 에 SIGINT 를 보내 녹화를 정상 종료할 수 있다.

```bash
rdfpctl bag record > rosbag.log 2>&1 &
REC_PID=$!
# … 수집 …
kill -INT "$REC_PID"
```

### 5.4 적재 · DB

| 명령 | 하위 명령 | 환경 | 설명 |
|---|---|:-:|---|
| `rdfpctl import […]` | `scripts/rosbag.sh import …` → `ros2 run rdfp import` | ws | 적재 설정 범위의 bag 을 **전부** 적재한다. `--start-ns` · `--topics` · `--on-existing` 등은 그대로 전달한다 |
| `rdfpctl import --check […]` | `scripts/rosbag.sh import --check …` → `ros2 run rdfp import` + `scripts/check_import.py` | ws | 적재한 뒤 이어서 그 실행을 점검한다. 점검기는 적재와 같은 설정을 쓴다(`--config` 가 없으면 6.9.1절의 규칙). 이 경로만 `exec` 하지 않는다(점검이 이어져야 한다). 종료 코드는 `import` 의 종료 코드를 따른다. 단, 점검 자체가 실패하면(설정 · 실행 로그를 읽지 못함) `import` 가 성공했어도 0 이 아닌 값으로 끝난다 |
| `rdfpctl import check […]` | `python3 scripts/check_import.py …` | ws | 적재 한 번의 결과를 점검한다 — 적재 직전 · 직후 timestamp · 종료 코드 · 요약 JSON 을 직접 전달한다(`import --check` 가 대신 한다) |
| `rdfpctl db init […]` | `ros2 run rdfp init-db …` | ws | 스키마를 만든다. 기존 행은 보존한다 |
| `rdfpctl db stats […]` | `ros2 run rdfp stats …` | ws | 테이블별 행 수 |
| `rdfpctl db episodes […]` | `ros2 run rdfp list …` | ws | 적재된 에피소드 목록 |
| `rdfpctl db delete […]` | `ros2 run rdfp episode-delete …` | ws | 에피소드를 삭제한다(`--ids` · `--dry-run` · `--delete-files`) |
| `rdfpctl db mapping <list\|register\|unregister\|drop> […]` | `ros2 run rdfp mapping …` | ws | 동적 매핑 관리 |
| `rdfpctl db clear […]` | `scripts/clear_dataset.sh …` | ws | DB 스키마를 비운다 |
| `rdfpctl recordings prune […]` | `ros2 run rdfp recordings-prune …` | ws | DB 와 bag 어디에도 대응하지 않는(고아) 레코더 mp4(+ sidecar · metadata)를 삭제한다(`--dry-run` · `--yes`). 녹화 중이면 거부한다 |
| `rdfpctl recordings coverage […]` | `ros2 run rdfp coverage-check …` | ws | `scene_objects` 의 GT 위치(조작 대상 · 펑션베이 고정물)를 레코더 영상 프레임에 투영해 물체가 화면 안에 담긴 비율을 에피소드마다 잰다(`--backend` 또는 `--camera` 필수 · `--overlay-dir`). 팔 · 그리퍼 가림은 판정하지 않는다 — 결정 19 의 전제 확인용 |
| `rdfpctl data reset […]` | `bash scripts/reset_dataset.sh …` | ws | **DB · bag · 레코더 mp4 · 학습 샘플을 전부** 삭제한다 |

#### 5.4.1 import 와 bag import

둘 다 bag 을 DB 에 적재하지만 대상을 선택하는 방식이 다르다.

| | `rdfpctl import` | `rdfpctl bag import` |
|---|---|---|
| 적재 대상 | 적재 설정(`dataset.yaml`)이 가리키는 범위 전체 | `bag episodes` 목록에서 선택한 에피소드 |
| 선택 방법 | 설정의 `session_filter`, 또는 `--start-ns` · `--topics` | 5.3.1절의 선택 인자 |
| 미리 보기 | 없다 | `--dry-run` |
| 사용 시점 | 한 회차를 통째로 적재할 때 | 일부만 적재하거나 다시 적재할 때 |

#### 5.4.2 삭제 명령별 범위

삭제 명령이 여럿이고 범위가 서로 다르므로 실행 전에 확인한다. 대부분 `--dry-run` 이나 확인 절차가 있다.

| 명령 | DB | 적재 대기 bag | 레코더 mp4 | 학습 샘플 |
|---|:-:|:-:|:-:|:-:|
| `bag delete` | — | 선택한 것 | — | — |
| `bag clear` | — | 녹화가 끝난 것 전부 | — | — |
| `db delete --ids …` | 선택한 에피소드 | — | `--delete-files` 면 | — |
| `db clear` | 전부 | — | — | — |
| `recordings prune` | — | — | 대응 없는(고아) 것 | — |
| `data reset` | 전부 | 전부 | 전부 | 전부 |

### 5.5 학습 샘플 내보내기 · 재생 · GUI

| 명령 | 하위 명령 | 환경 | 설명 |
|---|---|:-:|---|
| `rdfpctl export […]` | `ros2 run rdfp export …` | ws | 학습 샘플 파일과 디렉터리 구조를 만든다(`--result` · `--episodes` · `--copy-media` · `--format lerobot_v3` 등 — 사용 예는 4.5절) |
| `rdfpctl replay <episode_id> […]` | `ros2 run rdfp replay <episode_id> …` | ws | 에피소드 데이터를 ROS 토픽으로 발행하여 재생한다 |
| `rdfpctl gui dataset […]` | `scripts/run_dataset_gui.sh …` | ws | 데이터셋 관리 GUI |
| `rdfpctl gui replay […]` | `ros2 run rdfp replay-gui …` | ws | 재생 GUI |

### 5.6 내장 명령

| 명령 | 기능 | 환경 |
|---|---|:-:|
| `rdfpctl doctor [--db]` | 환경을 점검한다 | - |
| `rdfpctl completion bash` | bash 자동 완성 스크립트를 출력한다 | - |
| `rdfpctl help [<대상>]` | 대상 목록, 또는 그 대상의 동작과 하위 명령 | - |
| `rdfpctl <대상> --help` | `help <대상>` 과 같다 | - |

#### 5.6.1 doctor 점검 항목

| 점검 | 판정 | 점검하는 이유 |
|---|---|---|
| 워크스페이스와 `.rdfprc` 가 있다 | FAIL | `ws` 명령은 모두 `.rdfprc` 가 있어야 실행된다 |
| `install/setup.bash` 가 있고 `src/` 의 패키지가 모두 빌드됐다 | FAIL | 빌드하지 않은 패키지가 있다 |
| `package.xml` · `setup.py` · `setup.cfg` · `CMakeLists.txt` 가 마지막 빌드보다 새롭지 않다 | WARN | 새 진입점 · 의존성 같은 변경은 symlink-install 로도 반영되지 않는다 |
| `src/<pkg>/install` · `src/<pkg>/build` · `src/<pkg>/log` 가 없다 | FAIL | 오래된 빌드 산출물이 설치본보다 먼저 읽힌다 |
| 설치본에만 있고 소스에 없는 백엔드 프로파일 · 트윈 설정이 없다 | WARN | 삭제하거나 이름을 바꾼 파일을 colcon 이 설치본에서 삭제하지 않아, 옛 이름이 별개 설정으로 다시 읽힌다 |
| `.rdfprc` 를 적용한 뒤 `ros2` 를 찾는다 | FAIL | ROS 배포판 환경이 설정되지 않았다 |
| `RDFP_DATA_ROOT` · `RDFP_ROSBAG_DIR` 가 설정되어 있고 디렉터리가 있다 | FAIL · WARN | 데이터 루트에는 숨은 기본값이 없다 |
| `RDFP_RECORDINGS_DIR` 가 설정되어 있다 | WARN | `image_pipeline.yaml` 을 읽지 못했다 |
| DB DSN 환경 변수가 설정되어 있다(값은 출력하지 않는다) · `--db` 면 접속까지 | FAIL | 적재 · 내보내기의 선행 조건 |
| `--config` 없이 사용될 데이터셋 설정이 있고 읽힌다(근거 `RDFP_DATASET_CONFIG` · `default` 를 함께 출력한다) | FAIL | 없거나 가리키는 `topics_file` 이 없으면 `--config` 를 생략한 명령이 멈춘다 — 이전 회차의 설정 파일을 기본으로 지정했을 때 주로 발생한다(6.9.1절) |
| `ffmpeg` · `psycopg` 가 있다 | FAIL | 레코더 · 적재 · 내보내기 |
| `jsonschema` 가 있다 | FAIL | 트윈은 연산 입력 스키마를 검증할 수 없으면 기동하지 않는다 |
| PyAV(`av`) · PySide6 가 있다 | WARN | 무손실 녹화 검증 · 내보내기, GUI |
| `ROS_DOMAIN_ID` | INFO | 트윈과 수집 계층은 같은 도메인이어야 한다 |

`doctor` 는 `.rdfprc` 를 적용한 bash 자식 프로세스에서 필요한 값만 받아 온다. 따라서 `doctor` 자체는 `.rdfprc` 를 적용하지 않은 셸에서도 실행된다.

---

## 6. 실행 시 알아 둘 사항

### 6.1 인자 해석 순서

`rdfpctl` 이 해석하는 것은 전역 옵션 · 대상 · 동작 · 위치 인자뿐이다. 그 뒤의 인자는 해석하지 않는다.

```mermaid
flowchart TD
    A["rdfpctl 인자"] --> B{"맨 앞이 --dry-run?"}
    B -- 예 --> B1["실행 대신 출력하도록 표시"] --> C
    B -- 아니요 --> C{"대상이 무엇인가"}
    C -- "help · doctor · completion" --> Z["rdfpctl 이 직접 처리<br/>(--dry-run 적용 안 됨)"]
    C -- "표에 없음" --> ERR["오류 (종료 코드 2)"]
    C -- "표의 대상" --> D{"다음 인자가 --help?"}
    D -- 예 --> H["대상 도움말 출력"]
    D -- 아니요 --> E{"다음 인자가 동작 이름?"}
    E -- 예 --> F["그 동작"]
    E -- 아니요 --> G["기본 동작<br/>(없으면 오류)"]
    F --> V{"위치 인자가 필요한데<br/>다음 인자가 --help?"}
    G --> V
    V -- 예 --> H2["대상 도움말 출력 (종료 코드 0)"]
    V -- 아니요 --> W["워크스페이스 확인<br/>(없으면 종료 코드 1)"]
    W --> P["위치 인자 확인 · 허용 값 검사"]
    P --> Q["나머지 인자를 붙여 실행할 명령 구성"]
    Q --> R{"--dry-run 표시?"}
    R -- 예 --> R1["명령 · 환경 · 작업 디렉터리 출력 후 종료"]
    R -- 아니요 --> S["하위 명령 실행"]
```

### 6.2 도움말

도움말은 입력 위치에 따라 `rdfpctl` 이 출력하거나 하위 명령이 출력한다. `-h` 는 `--help` 와 같다. 인자 없이 `rdfpctl` 만 실행하면 대상 목록을 출력하고 사용법 오류로 보아 종료 코드 2 로 끝난다. 하위 명령의 도움말을 확인하려면 동작과 필요한 위치 인자를 입력한 뒤 `--help` 를 지정한다. 대상 바로 뒤의 `--help` 는 `rdfpctl` 이 처리한다. 따라서 `export` 나 `import` 의 기본 동작에 대한 하위 명령 도움말은 `rdfpctl export -- --help` 또는 `rdfpctl import -- --help` 로 확인한다(6.5절).

| 입력 | 출력하는 곳 | 내용 |
|---|---|---|
| `rdfpctl help` · `rdfpctl --help` · `rdfpctl -h` | `rdfpctl` | 대상 목록 |
| `rdfpctl bag --help` | `rdfpctl` | `bag` 아래 동작과 각 동작의 하위 명령 |
| `rdfpctl bag import --help` | 하위 명령 | 인자의 정확한 문법 |
| `rdfpctl stack up --help` | `rdfpctl` | 위치 인자(`<backend>`)가 없어 실행할 하위 명령이 정해지지 않았으므로, 허용 값을 출력한다 |
| `rdfpctl stack up panda_isaac --help` | 하위 명령 | `run_panda_isaac.sh --help` 가 실행되어 `ros2 launch` 의 도움말이 출력된다. launch 인자 목록은 `--show-args` 로 확인한다 |
| `rdfpctl export -- --help` | 하위 명령 | `ros2 run rdfp export --help` |

인자의 정확한 정의는 하위 명령에 있으므로, 실행할 하위 명령이 정해진 뒤의 `--help` 는 하위 명령에 전달한다.

### 6.3 기본 동작

`import` · `export` · `replay` 는 동작 없이 대상만으로 실행된다. 대상 아래 동작 이름(`import check`)은 예약어이므로, 대상 뒤 첫 인자가 동작 이름과 같으면 동작으로 해석한다.

| 입력 | 해석 |
|---|---|
| `rdfpctl import --config x.yaml` | 기본 동작 → `rosbag.sh import --config x.yaml` |
| `rdfpctl import check --config x.yaml` | `check` 동작 → `check_import.py --config x.yaml` |
| `rdfpctl replay 42 --topic /ee_pose` | 기본 동작, 위치 인자 `42` |

### 6.4 위치 인자

위치 인자는 동작마다 정해져 있다. 허용 값이 정해진 인자에 그 밖의 값을 지정하면 허용 목록을 출력하고 거부한다.

```text
$ rdfpctl stack up panda_mock
rdfpctl: unknown backend 'panda_mock' (choices: panda_isaac, panda_functionbay)
```

| 위치 인자 | 받는 동작 | 허용 값 |
|---|---|---|
| `<backend>` | `stack up` · `collect start` · `collect layer` · `teleop keyboard` | `panda_isaac` · `panda_functionbay` |
| `<id>` | `twin up` | `panda01` · `rdfp01` |
| `<command>` | `db mapping` | `list` · `register` · `unregister` · `drop` |
| `<episode_id>` | `replay` | 제한 없음 |

### 6.5 --dry-run 과 -- 의 위치

`--dry-run` 은 **`rdfpctl` 바로 뒤에 둘 때만** `rdfpctl` 의 옵션이다. 동작 뒤에 쓴 `--dry-run` 은 하위 명령의 옵션으로 전달된다. 하위 명령에도 같은 이름의 옵션(`kill_stack.sh --dry-run`, `episode-delete --dry-run`, `rosbag export --dry-run`)이 있어서 위치로 구분한다.

| 입력 | 결과 |
|---|---|
| `rdfpctl --dry-run bag import --episodes 1-3` | 아무것도 실행하지 않고 실행할 명령만 출력한다 |
| `rdfpctl bag import --episodes 1-3 --dry-run` | 하위 명령을 실행하고, 하위 명령이 적재 대상만 출력한다 |

`--dry-run` 은 명령 표에 등록된 명령에만 적용된다. 내장 명령인 `doctor` · `help` · `completion` 은 `--dry-run` 을 앞에 붙여도 그대로 실행된다. 예를 들어 `rdfpctl --dry-run doctor --db` 는 실제로 DB 에 접속한다.

`--` 가 대상 · 동작 · 위치 인자 바로 다음에 오면, 그 뒤의 인자를 해석하지 않고 전달하라는 표시로 해석하고 `--` 자체는 제거한다. 예를 들어 `rdfpctl export -- --help` 는 `rdfpctl` 의 도움말이 아니라 `ros2 run rdfp export --help` 를 실행한다. 그 밖의 위치에 있는 `--` 는 하위 명령의 인자로 남긴다.

### 6.6 인자에 포함된 환경 변수

`rdfpctl import --config "$RDFP_DATA_ROOT/dataset.yaml"` 의 `$RDFP_DATA_ROOT` 는 `rdfpctl` 이 실행되기 **전에** 명령을 입력한 셸에서 값으로 치환된다. `rdfpctl` 이 적용하는 `.rdfprc` 는 하위 명령의 환경에만 영향을 주므로, 인자에 쓰는 변수는 명령을 입력하는 셸에 미리 설정되어 있어야 한다. 변수를 쓰는 명령은 `rdfp_env` 를 실행한 셸에서 입력한다.

### 6.7 종료와 종료 코드

포그라운드로 실행한 명령은 Ctrl+C 로 종료한다. `bag record` 는 녹화 프로세스까지 PID 가 유지되므로, 백그라운드 실행 시 `$!` 로 얻은 PID 에 SIGINT 를 보내 종료할 수 있다(5.3.2절). `rdfpctl` 이 실행하는 단계는 모두 `exec` 이지만, 하위 명령이 자식 프로세스를 생성할 수 있으므로(`ros2 run` 은 실행 파일을 자식 프로세스로 실행한다) 다른 명령의 백그라운드 종료 방법은 하위 명령의 프로세스 구성과 신호 처리 방식에 따라 다르다.

| 종료 코드 | 의미 |
|---|---|
| 하위 명령의 종료 코드 | 정상 실행된 경우. `rdfpctl` 은 관여하지 않는다 |
| 2 | 사용법 오류 — 인자 없이 실행, 없는 대상 · 동작, 빠졌거나 허용되지 않는 위치 인자 |
| 1 | 워크스페이스나 `.rdfprc` 를 찾지 못했다 · `doctor` 에 FAIL 이 있다 |
| 127 | 하위 명령을 실행할 수 없다 |
| `.rdfprc` 의 종료 코드 | `.rdfprc` 적용이 실패했다 |

### 6.8 실행 전에 확인하는 것과 확인하지 않는 것

`rdfpctl` 이 하위 명령을 실행하기 전에 확인하는 항목은 **명령 표에 있는 이름인지와 필요한 파일이 있는지**뿐이다. 설정 **값**이 맞는지는 실행된 하위 명령이 판단한다. 미리 확인하려면 `--dry-run`(2.3절 · 6.5절)과 `doctor`(2.2절 · 5.6.1절)를 쓴다.

#### 6.8.1 명령마다 자동으로 확인하는 순서

| 순서 | 확인 | 실패하면 |
|---|---|---|
| 1 | 명령 표에 대상 · 동작이 있는가 | 목록을 출력하고 거부한다 (종료 코드 2) |
| 2 | 워크스페이스를 찾는다(8.3절) | `workspace not found` (종료 코드 1) |
| 3 | 위치 인자가 있고 허용 값인가(6.4절) | 허용 목록을 출력하고 거부한다 (종료 코드 2) |
| 4 | `--dry-run` 이면 실행할 명령을 출력하고 끝낸다(6.5절) | — |
| 5 | `ws` 환경 명령이면 `.rdfprc` 파일이 있는가(8.1.1절) | `.rdfprc not found` (종료 코드 1) |
| 6 | `.rdfprc` 를 적용한다 | 하위 명령을 실행하지 않고 `.rdfprc` 의 종료 코드로 끝난다 |
| 7 | 하위 명령을 `exec` 로 실행한다 | 실행할 수 없으면 종료 코드 127 |

- **대상 · 동작은 워크스페이스보다 먼저 확인한다.** 그래서 워크스페이스를 찾지 못하는 곳에서도 없는 대상 · 동작은 종료 코드 2 로 거부된다.
- **위치 인자가 필요한 동작 바로 뒤의 `--help` 는 1단계 다음에 처리한다.** 위치 인자 오류로 거부하지 않고 대상 도움말을 출력한 뒤 종료 코드 0 으로 끝난다(6.2절).
- **3단계는 명령 표의 이름과 비교할 뿐이다.** 백엔드 인자가 `panda_isaac` 이어도 `config/backends/panda_isaac.yaml` 이 실제로 있는지는 보지 않는다.
- **`stack down` 은 5·6단계를 건너뛴다.** 환경 설정이 손상된 상황에서도 정리는 되어야 하기 때문이다.
- **`--dry-run` 은 3단계까지 확인한 뒤 출력하고 끝낸다.** 그래서 `.rdfprc` 가 없거나 적용에 실패하는 경우는 `--dry-run` 으로 드러나지 않는다. 이런 문제는 `doctor` 가 잡는다.

#### 6.8.2 rdfpctl 이 확인하지 않는 것

다음은 `--dry-run` 으로는 드러나지 않는다. `doctor` 로 미리 볼 수 있는 것은 표에 함께 적었다.

| 확인하지 않는 것 | 드러나는 곳 |
|---|---|
| `--config` 로 지정한 설정 파일의 내용(키 · 경로) | `import` · `export` 등이 설정을 읽을 때 검증한다. `doctor` 는 이 파일을 읽지 않는다 |
| `--config` 를 생략했을 때 사용될 설정 파일과 그 내용 | 하위 명령이 선택하고 `using config: …` 로그로 알린다(6.9절). `doctor` 의 `dataset config` 항목이 같은 규칙으로 선택해 실제로 읽어 본다 |
| launch 설정(`image_pipeline.yaml` · 백엔드 프로파일)의 키 | 키가 없으면 launch 가 `KeyError` 로 멈춘다 |
| 트윈 · 시뮬레이터가 실행 중인가 | `collect start` 같은 하위 명령이 기동할 때 확인한다 |

#### 6.8.3 권하는 확인 순서

1. 처음 쓰거나 환경을 바꾼 뒤에는 `rdfpctl doctor --db` 로 빌드 · 데이터 경로 · DB 접속을 점검한다.
2. 처음 쓰는 명령은 `rdfpctl --dry-run <대상> <동작> …` 으로 실행할 명령과 환경을 확인한다. `--dry-run` 은 맨 앞에 둔다(6.5절).
3. 인자의 정확한 문법은 하위 명령의 `--help` 로 확인한다(6.2절).

### 6.9 --config 를 생략할 때

`rdfpctl` 은 `--config` 를 해석하지 않는다. 다른 인자와 같이 그대로 하위 명령에 전달하고, 생략해도 대신 채우지 않는다. 생략했을 때의 동작은 하위 명령마다 다르며 세 갈래로 나뉜다.

| 분류 | 명령 | `--config` 를 생략하면 |
|---|---|---|
| 기본 설정 사용(6.9.1절) | `import`(`--check` 포함) · `export` · `replay` · `db init` · `db stats` · `db episodes` · `db delete` · `db mapping` · `recordings prune` · `recordings coverage` · `gui dataset` · `gui replay` | `RDFP_DATASET_CONFIG` → 워크스페이스 `config/dataset_config.yaml` 순으로 선택한다 |
| 선택 사항(6.9.2절) | `bag episodes` · `bag topics` · `bag delete` · `bag clear` · `bag record` | 설정 없이 실행된다. bag 루트는 `RDFP_ROSBAG_DIR`, 적재 여부는 `?` 로 표시한다(`bag record` 는 6.9.1절 규칙의 설정과 대조한다) |
| 필수(6.9.3절) | `bag import` · `import check` · `data reset` | 거부한다 |

`db clear` 는 `--config` 를 받지 않는다(6.9.3절).

#### 6.9.1 기본 설정 파일을 쓰는 명령

`import` · `export` · `replay` · `db init` · `db stats` · `db episodes` · `db delete` · `db mapping` · `recordings prune` · `recordings coverage` · `gui dataset` · `gui replay` 는 `--config` 가 없으면 다음 순서로 설정 파일을 선택한다.

```text
1. $RDFP_DATASET_CONFIG                        (설정되어 있을 때)
2. $RDFP_HOME/config/dataset_config.yaml       (RDFP_HOME 이 없으면 ./config/dataset_config.yaml)
```

- **선택한 파일과 근거는 항상 로그에 남는다.** `--config` 를 생략하면 어느 설정을 사용했는지가 명령줄에 남지 않기 때문이다.

  ```text
  [INFO] root: using config: /home/<user>/development/ros/rdfp_ws/config/dataset_config.yaml (default)
  ```

  근거는 `--config` · `RDFP_DATASET_CONFIG` · `default` 중 하나다.
- **`RDFP_DATASET_CONFIG` 는 기본으로 사용할 설정을 지정하는 변수다.** 기본값이 없다. 예를 들어 수집 회차의 설정(6.9.4절)을 항상 사용하려면 `.rdfprc` 에 `export RDFP_DATASET_CONFIG="$RDFP_DATA_ROOT/dataset.yaml"` 을 추가한다. 이 변수가 가리키는 파일이 없으면 2번 규칙(기본 설정)으로 넘어가지 않고 `RDFP_DATASET_CONFIG points to a missing file` 로 멈춘다 — 사용자가 지정한 설정 대신 다른 설정으로 적재하면 안 되기 때문이다. 회차 파일을 기본으로 사용하면 다음 회차가 그 파일을 덮어쓰거나 이전 회차의 내용이 남아 있을 수 있으므로(6.9.4절), `rdfpctl doctor` 의 `dataset config` 항목으로 파일이 읽히는지 확인한다.

- **`RDFP_HOME` 은 `.rdfprc` 가 워크스페이스 루트로 설정한다.** `rdfpctl` 은 하위 명령을 실행하기 전에 `.rdfprc` 를 적용하므로, 어느 디렉터리에서 실행해도 워크스페이스의 `config/dataset_config.yaml` 을 쓴다. `rdfpctl` 을 거치지 않고 `ros2 run rdfp …` 를 직접 실행하면서 `RDFP_HOME` 이 없으면 현재 디렉터리를 기준으로 찾는다.
- **이 파일의 경로는 환경 변수로 채워진다.** 결국 `.rdfprc` 가 설정한 값을 따른다.

  ```yaml
  rosbag_dir:     ${RDFP_ROSBAG_DIR:-$HOME/rosbag}
  output_mp4_dir: ${RDFP_VIDEOS_DIR:-/data/rdfp/videos}
  recordings_dir: ${RDFP_RECORDINGS_DIR:-/data/rdfp/recordings}
  db: { dsn_env: RDFP_DB_DSN }
  ```

- **기본 파일이 없으면** 대부분 `no --config given and default config not found` 를 출력하고 종료 코드 2 로 끝난다. `db init` 은 설정 없이 DB 기본값(DSN 변수 · `public`)으로 진행한다. 데이터셋 GUI 는 오류를 표시하고 화면에서 파일을 선택하게 한다.
- **`import` 에는 안전장치가 하나 더 있다.** `--config` 도 `RDFP_DATASET_CONFIG` 도 없고 `RDFP_ROSBAG_DIR` 도 비어 있으면 거부한다. 그대로 실행하면 기본 설정이 `$HOME/rosbag` 을 bag 루트로 쓰게 되기 때문이다. `.rdfprc` 가 이 변수를 설정하므로 `rdfpctl` 로 실행할 때는 이 경우가 생기지 않는다.

#### 6.9.2 설정이 선택 사항인 명령

`bag episodes` · `bag topics` · `bag delete` · `bag clear` 는 bag 만 다루므로 설정 없이도 실행된다. 설정이 없으면 다음 두 가지가 달라진다.

- **bag 루트:** `--rosbag-dir` → 설정의 `rosbag_dir` → `RDFP_ROSBAG_DIR` 순으로 정한다. 설정이 없으면 `RDFP_ROSBAG_DIR` 을 쓴다.
- **적재 여부:** `bag episodes` 목록의 적재 여부 열이 `?`(확인 못 함)로 표시된다. DB 를 알 수 없기 때문이다. 지정한 설정을 읽지 못해도 경고만 출력하고 목록은 그대로 출력한다.

`bag record` 는 `--config` 가 없으면 6.9.1절의 규칙으로 선택한 설정을 읽어, 녹화 토픽 목록과 bag 루트가 적재 설정과 맞는지 대조한다.

#### 6.9.3 --config 가 반드시 필요한 명령

다음 명령은 6.9.1절의 규칙을 쓰지 않고, `--config` 가 없으면 거부한다(`RDFP_DATASET_CONFIG` 도 보지 않는다).

| 명령 | 생략하면 | 이유 |
|---|---|---|
| `bag import` | `--config is required for export` | 선택한 에피소드를 적재할 DB 와 mp4 위치를 정해야 한다 |
| `import check` | `the following arguments are required: --config …` (종료 코드 2) | 점검할 적재 실행에서 사용한 설정을 직접 지정해야 한다 — 실행 로그와 DB 를 그 설정에서 찾는다 |
| `data reset` | `--config is required` (종료 코드 2) | 삭제할 DB 와 경로를 기본값으로 정하면 위험하다 |

`db clear` 는 `--config` 를 받지 않는다. DSN 환경 변수의 DB 에서 스키마만 비운다. `import --check` 는 예전에는 `--config` 가 필요했지만, 지금은 적재와 같은 규칙(6.9.1절)으로 선택한 설정을 점검기에도 전달한다.

#### 6.9.4 수집 회차의 dataset.yaml

`collect start` 가 실행하는 수집 스크립트는 수집을 시작할 때 데이터 루트 아래에 `dataset.yaml` 을 만든다. 적재할 때 쓸 설정을 그 회차에서 실제로 쓴 경로로 고정하기 위해서다.

```yaml
rosbag_dir:     <데이터 루트>/rosbag
output_mp4_dir: <데이터 루트>/videos
recordings_dir: <레코더 mp4 위치>
topics_file:    <녹화 토픽 목록>
db: { dsn_env: RDFP_DB_DSN, schema: public }
```

이 파일을 만드는 이유는 세 가지다.

1. **네 경로가 서로 맞아야 하고, 어긋나도 오류가 나지 않는다.**
   - 레코더가 mp4 를 쓴 위치(`image_recorder.output_dir`)와 적재가 찾는 `recordings_dir` 이 다르면, 적재는 성공하지만 `image_frames` 가 0 건이 되어 학습 샘플 내보내기가 막힌다.
   - 녹화한 bag 위치와 `rosbag_dir` 이 다르면, 적재가 빈 요약으로 성공한다.
   - `--data-root` · `--recordings-dir` 로 정한 값을 나중에 수동으로 입력하면 어긋나기 쉬우므로, 정한 시점에 파일로 남긴다.
2. **적재하는 셸의 환경과 무관하게 같은 회차를 가리킨다.** 워크스페이스 기본 설정은 경로를 환경 변수로 채우므로 적재하는 셸에 따라 뜻이 바뀐다. 이 파일은 펼쳐진 절대 경로를 적는다. DB 는 DSN 값이 아니라 환경 변수 이름만 적으므로 비밀 값이 파일에 남지 않는다.
3. **녹화를 시작할 때 적재 설정과 대조한다.** 녹화보다 먼저 만들고 `bag record` 의 `--config` 로 전달한다. 적재에서 제외될 토픽이 있으면 수집이 끝난 뒤가 아니라 시작할 때 경고한다.

사용할 때 알아 둘 점:

- **`--config` 를 생략하면 이 파일이 아니라 6.9.1절의 규칙으로 선택한 설정이 사용된다.** `RDFP_DATASET_CONFIG` 가 없으면 워크스페이스 기본 설정이다. 기본 데이터 루트로 수집했다면 두 파일의 경로가 같아 결과에 차이가 없지만, `--data-root` · `--recordings-dir` 를 바꿔 수집했다면 서로 다른 경로를 참조하게 되어 오류 없이 빈 결과가 나오거나 영상 프레임이 0 건으로 적재된다.
- **수집 스크립트가 두 설정을 비교해 다를 때 경고한다.** 이 파일을 쓴 직후(녹화 전)와 종료할 때, 적재와 같은 코드로 경로 · 녹화 토픽 · DB 를 비교한다. 다르면 차이를 키별로 출력하고 `--config` 를 지정하라고 경고한다. 같으면 종료할 때 `--config 를 빼도 같은 경로 · 토픽 · DB 를 본다` 고 알린다.

  ```text
  [collect] 적재:  rdfpctl import --config /data/other/dataset.yaml
  [collect] ⚠️ 이 회차는 --config 없이 쓰일 설정과 다르다 — 적재할 때 반드시 --config /data/other/dataset.yaml 을 준다
  [collect]    recordings_dir: /data/other/recordings (this run) vs /data/rdfp/recordings (…/config/dataset_config.yaml)
  ```

  경고가 나온 회차는 출력된 명령 그대로 적재한다.

  ```bash
  rdfpctl import --config "$RDFP_DATA_ROOT/dataset.yaml"
  ```

- **워크스페이스의 `config/dataset_config.yaml` 은 수정하지 않는다.** 수집 스크립트가 쓰는 것은 데이터 루트 아래의 파일뿐이다.
- **같은 데이터 루트로 다시 수집하면 덮어쓴다.** 수집을 시작할 때 쓰므로, 앞 회차의 파일은 다음 회차가 시작될 때 바뀐다. 옵션이 같으면 내용도 같지만, `--recordings-dir` 를 바꿨다면 앞 회차의 경로가 사라진다. 경로를 바꿔 가며 수집한 회차는 적재를 먼저 끝내거나 파일을 따로 보관한다.
- **수집 스크립트를 거치지 않고 수집한 데이터에는 이 파일이 갱신되지 않는다.** 파일 머리의 생성 timestamp를 보고, 적재하려는 회차의 파일인지 확인한다.

---

## 7. 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| `rdfpctl: command not found` | `scripts/` 가 `PATH` 에 없다 | `rdfp_env` 를 실행하거나 절대 경로로 실행한다(2.1절) |
| Tab 완성이 안 된다 | 이미 열려 있던 셸이라 완성 함수가 등록되지 않았다 | `rdfp_env` 를 다시 실행한다 |
| `unknown target` · `unknown action` (종료 코드 2) | 이름 오타, 또는 `rdfpctl` 대상이 아닌 명령 | `rdfpctl help` · `rdfpctl <대상> --help` |
| `.rdfprc not found` | 워크스페이스에 `.rdfprc` 가 없다 | `.rdfprc` 를 만든다(git 에서 제외된 파일이다) |
| `workspace not found` | 워크스페이스 밖의 복사본을 실행했다 | `scripts/rdfpctl` 로 실행하거나 `RDFP_HOME` 을 설정한다 |
| `collect start` 가 "트윈이 없다" 로 종료한다 | 트윈이 실행 중이 아니다 | `rdfpctl twin up <id>` 를 먼저 실행하거나 `--with-stack` 을 지정한다(4.1절) |
| 인자 속 경로가 비어 있다(`--config /dataset.yaml`) | 명령을 입력한 셸에서 `RDFP_DATA_ROOT` 가 설정되지 않았거나 빈 값이어서, 경로의 변수 부분이 빈 문자열로 치환되었다 | 그 셸에서 `rdfp_env` 를 실행한다(6.6절) |
| 동작 뒤의 `--dry-run` 이 실제로 실행됐다 | 그 위치의 `--dry-run` 은 하위 명령의 옵션이다 | `rdfpctl --dry-run …` 처럼 맨 앞에 둔다(6.5절) |
| `--help` 가 하위 명령이 아니라 `rdfpctl` 의 도움말을 출력한다 | 위치 인자를 지정하지 않았거나, 대상 바로 뒤에 `--help` 를 썼다 | 위치 인자까지 입력하거나 `rdfpctl export -- --help` 형식을 쓴다(6.2절) |
| `note: … is renamed to 'replay-gui'` | 옛 이름(`replay_gui` · `dataset_gui`)으로 실행했다 | 새 이름으로 바꾼다. 동작은 같다 |
| 수정한 내용이 반영되지 않는다 | 빌드가 오래됐거나 `src/` 안의 오래된 산출물이 먼저 읽힌다 | `rdfpctl doctor` |

---

## 8. 동작 방식

8~10장은 `rdfpctl` 을 수정하거나 명령을 추가하는 개발자를 위한 내용이다.

### 8.1 환경 설정

#### 8.1.1 환경 종류

| 종류 | 기능 | 해당 명령 |
|---|---|---|
| `ws` | `.rdfprc` 를 적용한다 — ROS 배포판 환경, 워크스페이스 overlay(`install/setup.bash`), `RDFP_DATA_ROOT` · `RDFP_ROSBAG_DIR` · DB DSN 환경 변수가 한 번에 설정된다 | `stack down` 을 제외한 모든 하위 명령 |
| `-` | 아무것도 하지 않는다 | `stack down` · `doctor` · `help` · `completion` |

`stack down` 은 스택을 정리하는 명령이며 환경 설정이 손상된 상황에서도 동작해야 하므로 환경을 설정하지 않는다.

#### 8.1.2 rdfp_env 를 실행하지 않는 이유

`rdfp_env` 함수(`~/development/.devrc`)는 `.rdfprc` 를 적용한 뒤 워크스페이스 루트로 `cd` 한다. `rdfpctl` 은 상대 경로 인자를 명령 실행 위치를 기준으로 해석할 수 있도록 현재 작업 디렉터리를 유지해야 하므로, `rdfp_env` 대신 `.rdfprc` 를 직접 적용한다. 이미 `rdfp_env` 를 실행한 셸에서 실행해도 `.rdfprc` 를 한 번 더 적용할 뿐 문제가 없다.

`.rdfprc` 적용이 실패하면(ROS 배포판을 찾지 못하는 등) 하위 명령을 실행하지 않고 `.rdfprc` 의 종료 코드로 끝난다.

#### 8.1.3 ROS 도메인 — 펑션베이는 41

`.rdfprc` 가 부르는 `~/development/ros/.ros2rc` 는 **도메인 프로파일** 환경 변수 `ROS2_DOMAIN_PROFILE` 로 `ROS_DOMAIN_ID` 를 정한다 — 비우면 배포판 기본(Humble 31 · Jazzy 32), `functionbay` 면 41, 모르는 값이면 적용을 거부한다. `rdfpctl` 은 백엔드 · 트윈 id 를 받는 명령(`stack up` · `twin up` · `collect start` · `collect layer` · `teleop keyboard`)에서 이 변수를 **스스로 정해** 하위 명령의 환경에 넣는다.

| 인자 | `ROS2_DOMAIN_PROFILE` | `ROS_DOMAIN_ID` |
|---|---|---|
| `panda_functionbay` · `rdfp01` | `functionbay` | 41 |
| `panda_isaac` · `panda01` | `''`(빈 값) | 31 |

Isaac 쪽에도 빈 값을 **명시하는** 것은 사용자 셸에 남은 `functionbay` 를 물려받지 않게 하려는 것이다. `--dry-run` 의 `environ` 줄에 이 값이 보인다.

**왜 펑션베이만 따로인가 (2026-12-17).** 도메인은 이 PC 안이 아니라 LAN 전체에서 공유된다 — WSL 이 mirrored 네트워크라 같은 서브넷의 다른 PC 가 같은 ID 를 쓰면 토픽 · 서비스 · 액션이 섞인다. 그날 펑션베이 스택(31)이 다른 PC 의 Isaac 수집(31)에 붙어 시뮬레이터 `/clock` 이 그쪽 `use_sim_time` 노드들의 시계를 바꾸고 `/session_control/*` 서버가 둘이 되었는데, 오류는 하나도 나지 않았다. 펑션베이 진입 스크립트는 `scripts/functionbay/fb_domain.sh` 로 셸과 `ros_tcp_endpoint` 가 41 인지 다시 본다 — endpoint 는 사용자가 띄우므로 `rdfpctl` 이 도메인을 정해 줄 수 없고, 31 에 남아 있으면 스택이 시뮬레이터를 못 본다.

하위 명령 없이 셸에서 같은 환경을 켜려면 `ROS2_DOMAIN_PROFILE=functionbay rdfp_env` 를 쓴다.

### 8.2 exec 사슬

```mermaid
sequenceDiagram
    participant T as 터미널
    participant P as PID 1234
    T->>P: rdfpctl bag record 실행
    Note over P: python3 (rdfpctl)<br/>명령 표 조회
    Note over P: exec → bash<br/>.rdfprc 적용
    Note over P: exec → scripts/rosbag.sh
    Note over P: exec → ros2 bag record
    T->>P: SIGINT (Ctrl+C 또는 kill -INT 1234)
    Note over P: rosbag2 가 metadata.yaml 을 쓰고 종료
    P-->>T: ros2 bag record 의 종료 코드
```

처음부터 끝까지 PID 가 하나다. 이것이 필요한 이유는 **특정 PID 에 신호를 보내야 하는 경우**가 있기 때문이다. 수집 스크립트와 백그라운드 실행(5.3.2절)은 시작할 때 얻은 PID 에 SIGINT 를 보내 녹화를 끝낸다. 중간에 자식 프로세스를 생성하는 단계가 끼면 그 PID 는 녹화 프로세스가 아니라 중간 프로세스를 가리키고, 중간 프로세스가 신호를 녹화 프로세스에 전달하지 않으면 녹화가 정상 종료되지 않는다. 결국 SIGKILL 로 끝나면 `metadata.yaml` 이 남지 않아 그 세션은 오류 메시지 없이 적재 대상에서 제외된다. `scripts/rosbag.sh` 가 모든 명령을 `exec` 로 실행하는 것도 같은 이유다. 최종 프로세스의 종료 코드가 그대로 반환되는 것도 같은 구조 때문이다.

`ws` 환경에서 실행하는 셸 명령은 다음과 같다.

```bash
exec bash -c 'rc="$1"; shift; args=("$@"); set --; source "$rc" >/dev/null || exit $?; exec "${args[@]}"' \
    rdfpctl "$RDFP_HOME/.rdfprc" <하위 명령> <인자…>
```

실행할 명령을 배열로 옮기고 위치 인자를 비운 뒤(`set --`) `.rdfprc` 를 적용한다. bash 의 `source` 는 인자를 주지 않으면 현재 위치 인자를 그대로 전달하므로, 비우지 않으면 `.ros2rc` 가 실행할 명령의 첫 인자를 ROS 배포판 이름으로 해석한다.

### 8.3 워크스페이스를 찾는 순서

1. `scripts/rdfpctl` 이 자기 위치에서 구해 전달하는 `RDFPCTL_WS`
2. 모듈의 실제 위치(심볼릭 링크를 해석한다)에서 상위로 올라가며 `src/` 와 `scripts/rosbag.sh` 가 함께 있는 디렉터리
3. `RDFP_HOME`

`.rdfprc` 는 워크스페이스 판별 기준으로 쓰지 않는다. git 에서 제외된 파일이라 저장소를 처음 복제한 직후에는 없기 때문이다. 이 순서 덕분에 `rdfp_env` 를 실행하기 전에도, colcon 설치본(`ros2 run rdfpctl rdfpctl`)으로도 실행할 수 있다.

### 8.4 비밀 값 보호

DB DSN 에는 평문 비밀번호가 들어 있다. `rdfpctl` 은 셸의 환경 변수를 출력하지 않는다.

- `--dry-run` 은 명령 표가 만든 환경 변수(`TELEOP_BACKEND` 등)만 출력한다.
- `doctor` 는 DSN 변수의 설정 여부만 출력한다. DB 접속 오류 메시지에 접속 문자열이 포함되면 비밀번호 부분을 `***` 로 가린다.

### 8.5 자동 완성의 동작

`.rdfprc` 는 대화형 셸에서만 `rdfpctl completion bash` 의 출력을 읽어 완성 함수를 등록한다. 완성 함수는 Tab 을 누를 때마다 숨은 명령 `rdfpctl __complete` 에 후보를 요청한다. 후보 목록을 완성 스크립트에 넣어 두면 명령 표가 바뀌었을 때 완성 후보가 실제 명령과 일치하지 않게 되기 때문이다.

대화형 셸에서만 등록하는 것은, `rdfpctl` 이 하위 명령을 실행할 때도 `.rdfprc` 를 적용하므로 그때마다 Python 을 한 번 더 실행하지 않기 위해서다.

---

## 9. 설계 결정

### 9.1 기본 원칙

| 결정 | 이유 |
|---|---|
| **디스패처로 만든다.** 명령마다 실행할 하위 명령이 정확히 하나이고, 인자는 변경하지 않고 전달한다 | 각 기능은 하위 명령에서만 구현하여 중복 구현에 따른 동작 불일치를 방지한다 |
| **마지막 단계는 `exec` 다** | PID 와 종료 코드가 최종 프로세스와 같아야, PID 로 보낸 SIGINT 로 녹화를 정상 종료할 수 있다(8.2절) |
| **환경은 `rdfpctl` 이 설정한다** | 셸마다 적용한 설정에 따라 결과가 달라지는 일을 없앤다 |
| **기존 명령은 남긴다** | 이미 그 이름을 쓰는 스크립트(`run_collect_*.sh` 등)와 자동화가 깨지지 않는다 |
| **실행 전에 실행할 내용을 확인할 수 있다** | 명령 표에 등록된 명령은 `--dry-run` 으로 실행할 명령과 환경 설정을 미리 확인할 수 있다. 내장 명령(`doctor` · `help` · `completion`)에는 적용되지 않는다 |
| **비밀 값은 출력하지 않는다** | DSN 의 평문 비밀번호가 화면 · 로그에 남지 않게 한다 |

### 9.2 이름 규칙

1. **`<대상> <동작>` 형식이다.** 대상은 명사, 동작은 동사나 짧은 명사다.
2. **여러 단어는 하이픈으로 잇는다**(`list-topics`). 밑줄은 쓰지 않는다. 이 규칙은 사용자가 직접 실행하는 하위 명령에도 적용했다 — `ros2 run rdfp replay_gui` 는 `replay-gui` 로, `ros2 run rdfp_gui dataset_gui` 는 `dataset-gui` 로 바꿨다. 옛 이름은 stderr 에 이름이 바뀌었다는 알림을 출력하고 같은 작업을 수행하는 별칭으로 남겼다.
3. **ROS 노드 실행 파일은 밑줄 그대로 둔다.** `*_node` · `teleop_keyboard` · `session_teleop` · `teleop_retarget` · `clutch_pedal` · `rdfp_image_recorder` 는 launch 파일의 `executable=` 이 가리키는 이름이고, ROS 관례도 밑줄이다.
4. **대상만으로 끝나는 명령은 그 대상의 기본 동작이다**(`import` · `export` · `replay <id>`). 같은 대상의 다른 동작 이름(`import check`)은 예약어로 둔다.
5. **하위 명령의 옵션 이름은 바꾸지 않는다.** `rdfpctl` 이 받는 것은 대상 · 동작 · 위치 인자뿐이다. 옵션을 `rdfpctl` 에서 다시 정의하면 두 정의의 동작이 달라질 수 있다.
6. **같은 이름은 같은 작업을 수행한다.** `export` 는 학습 샘플 내보내기 하나만 뜻한다. bag 에서 선택한 에피소드를 적재하는 하위 명령(`rosbag.sh export`)은 `rdfpctl` 에서 `bag import` 라고 한다. 에피소드 선택 인자가 같은 `bag episodes` · `bag delete` 와 같은 대상 아래 두기 위해서다.
7. **백엔드 이름은 프로파일 이름 그대로 받는다**(`panda_isaac` · `panda_functionbay`). launch 의 `backend:=` · 트윈의 `twin.backend` 와 같은 이름이라 사용자가 이름을 두 벌 외우지 않는다.
8. **`db clear` 와 `data reset` 은 대상을 나눴다.** 삭제 범위가 DB 만인지, 수집 데이터 전체인지가 다르기 때문이다(5.4.2절).

### 9.3 범위에서 제외한 것과 그 이유

| 제외한 것 | 이유 |
|---|---|
| mock 백엔드 | 수집은 Isaac · 펑션베이에서만 한다. mock 은 개발 · 시험용이다(mock 트윈 설정은 없다) |
| launch 가 시작하는 노드 | 사용자가 아니라 launch 가 시작하는 것이라, 명령 목록에 넣으면 무엇을 실행해야 하는지가 오히려 불분명해진다 |
| 백엔드 진단 스크립트 · 개발 도구 | 백엔드를 다루는 개발자의 도구라 작업 흐름의 명령과 섞지 않는다. 펑션베이 시작 차트 대기(`fb_wait_chart.py`)도 여기에 속한다 |
| `robot-twin-client` · `rdfp-train` | 별도 저장소이고, 각각 ROS 환경을 적용하지 않은 가상환경에서 실행된다 |

### 9.4 구현 방식

| 결정 | 이유 |
|---|---|
| **표준 라이브러리만 쓰는 Python** | 명령 표 · 인자 전달 · `exec` 형태를 pytest 로 시험할 수 있다. 셸 스크립트로 작성하면 의존성은 더 적지만 시험이 어렵고, 표가 커질수록 명령 표와 실제 구현의 불일치를 발견하기 어려워진다. ROS 를 import 하지 않으므로 실행 환경을 설정하는 도구이면서도 환경 설정 전에 실행할 수 있다 |
| **명령 표를 데이터로 둔다**(`commands.py`) | 도움말 · `--dry-run` · 자동 완성 · 시험이 같은 표 하나를 읽는다 |
| **ament_python 패키지 + 셸 진입점** | 패키지로 두어 시험이 `colcon test` 로 다른 패키지와 같은 경로에서 실행된다. `scripts/rdfpctl` 은 소스 경로의 모듈을 바로 실행하므로 빌드 전에도 쓸 수 있다. 모듈 경로는 `PYTHONPATH` 가 아니라 `sys.path` 에만 추가하여, 하위 명령의 환경에 전달되지 않게 했다 |
| **`.rdfprc` 가 `PATH` 와 자동 완성을 설정한다** | 셸 프로필은 수정하지 않는다. `PATH` 에는 한 번만 추가한다 |
| **자동 완성 후보는 매번 `__complete` 에 요청한다** | 완성 스크립트에 목록을 넣어 두면 명령 표가 바뀌었을 때 완성 후보가 실제 명령과 일치하지 않게 된다 |
| **적재 CLI 를 `*_cmd.py` 로 나눈 기존 결정과 충돌하지 않는다** | 그 결정은 구현을 한 argparse 에 모으지 말라는 것이다. `rdfpctl` 은 구현을 모으지 않고 이미 나뉜 명령을 실행하기만 한다. 새 적재 명령은 지금처럼 `*_cmd.py` 로 만들고 명령 표에 한 줄을 더한다 |

### 9.5 다른 문서의 명령 표기

수집 · 적재 관련 사용자 문서(파이프라인 개요, 수집 절차서, 적재 운영 가이드, rosbag 명령 가이드, Isaac 런북, 펑션베이 사용법, `src/rdfp/README.md`)는 명령을 `rdfpctl` 로 적는다. 각 문서의 앞부분에 **명령 표기** 안내와 "이 문서의 명령 → 하위 명령" 표를 두어 옛 이름을 한 번 적어 두었다. 스크립트의 동작을 설명하는 본문 · 주석의 파일 이름과, `rdfpctl` 대상이 아닌 재생 전용 스택 명령은 원래 이름 그대로 둔다. 패키지의 console script 레퍼런스(`src/rdfp/README.md` §9)도 `ros2 run rdfp …` 이름으로 적는다.

---

## 10. 명령 추가와 변경

### 10.1 명령 표에 한 줄 더하기

명령은 [src/rdfpctl/rdfpctl/commands.py](../src/rdfpctl/rdfpctl/commands.py) 의 `TARGETS` 에 있다. 대상(`Target`) 아래 동작(`Action`)을 하나 더하면 도움말 · `--dry-run` · 자동 완성에 바로 반영된다.

```python
Target('db', '데이터셋 DB', (
    ...
    Action('vacuum', ('ros2', 'run', 'rdfp', 'db-vacuum'), ENV_WS, 'DB 를 정리한다'),
)),
```

| 필드 | 의미 |
|---|---|
| `name` | 동작 이름. `None` 이면 대상의 기본 동작이다 |
| `argv` | 실행할 명령. 각 요소는 `str.format` 템플릿이며 `{ws}`(워크스페이스 루트)와 위치 인자 이름을 쓸 수 있다 |
| `env` | `ENV_WS` 또는 `ENV_NONE` |
| `summary` | 도움말(`rdfpctl <대상> --help`)에 출력되는 한 줄 설명. 필수다 |
| `positionals` | 위치 인자. `choices` 가 있으면 값마다 `argv` 템플릿에 넣을 치환표를 갖는다(예: 백엔드 → 수집 스크립트 이름) |
| `environ` | 하위 명령에 더할 환경 변수 템플릿 |

새 하위 명령 이름은 하이픈으로 짓는다. 실행 권한이 없는 스크립트는 `('python3', …)` · `('bash', …)` 처럼 인터프리터를 앞에 둔다.

### 10.2 백엔드나 트윈을 더할 때

`commands.py` 의 `BACKENDS` · `TWIN_IDS` 에 이름을 더한다. 백엔드는 `config/backends/<이름>.yaml` 프로파일과 `scripts/run_<이름>.sh` 가 있어야 하고, 수집 스크립트 이름을 치환표에 적는다. 트윈 id 는 `config/twins/<id>.yaml` 이 있어야 한다.

### 10.3 시험이 막는 것

`colcon test --packages-select rdfpctl` 로 실행한다.

| 시험 | 방지하는 문제 |
|---|---|
| 명령 표의 하위 명령이 모두 실제로 있다(스크립트 파일과 실행 권한 · `setup.py` 의 console script · launch 파일 · `rosbag.sh` 의 하위 명령) | 하위 명령 이름이 바뀌었는데 명령 표가 실제 구현과 일치하지 않게 되는 것 |
| 백엔드 · 트윈 id 의 프로파일 · 설정 파일이 있다 · mock 이 없다 | 없는 이름으로 엉뚱한 파일을 찾는 것 |
| 이름이 겹치지 않고 하이픈을 쓴다 · 전달하는 `ros2 run` 명령도 하이픈 이름이다 · 옛 밑줄 이름이 별칭으로 남아 있다 | 이름 규칙이 다시 섞이는 것, 옛 이름을 쓰던 자동화가 깨지는 것 |
| `exec` 사슬 끝의 프로세스가 처음과 같은 PID 다 · `.rdfprc` 에 인자가 전달되지 않는다 · `.rdfprc` 가 실패하면 실행하지 않는다 | 중간 프로세스 생성으로 녹화 프로세스의 PID 가 달라지는 것 |
| `--dry-run` 출력에 DSN 이 없다 | 비밀 값 노출 |
| 표준 라이브러리만 import 한다(AST 검사) | ROS 를 import 하여 `.rdfprc` 를 적용하기 전 셸에서 실행되지 않는 것 |
| ROS 환경이 없는 셸에서 `scripts/rdfpctl` 이 실행되고 사용자의 작업 디렉터리를 유지한다 | 빌드 · 환경에 대한 숨은 의존 |

---

## 11. 관련 파일

| 파일 | 내용 |
|---|---|
| [src/rdfpctl/rdfpctl/commands.py](../src/rdfpctl/rdfpctl/commands.py) | 명령 표 |
| [src/rdfpctl/rdfpctl/cli.py](../src/rdfpctl/rdfpctl/cli.py) | 인자 해석 · `--dry-run` · `exec` |
| [src/rdfpctl/rdfpctl/doctor.py](../src/rdfpctl/rdfpctl/doctor.py) | 환경 점검 |
| [src/rdfpctl/rdfpctl/completion.py](../src/rdfpctl/rdfpctl/completion.py) | bash 자동 완성 |
| [src/rdfpctl/rdfpctl/workspace.py](../src/rdfpctl/rdfpctl/workspace.py) | 워크스페이스 찾기 |
| [src/rdfpctl/rdfpctl/tests/](../src/rdfpctl/rdfpctl/tests/) | 시험 |
| [scripts/rdfpctl](../scripts/rdfpctl) | 셸 진입점 |
| `.rdfprc` | `PATH` · 자동 완성 등록(git 에서 제외) |
| [collect/rosbag_명령_가이드.md](collect/rosbag_명령_가이드.md) | `bag` 하위 명령(`rosbag.sh`)의 인자 |
| [collect/데이터셋_적재_운영_가이드.md](collect/데이터셋_적재_운영_가이드.md) | 적재 · DB 명령의 인자와 운영 절차 |
| [collect/학습_데이터_파이프라인_개요.md](collect/학습_데이터_파이프라인_개요.md) | 생성부터 학습까지의 전 과정 |
