# Isaac 블록 쌓기 — 수집부터 추론까지 직접 실행 절차 (임시)

> **임시 문서** (2026-12-13). 한 번 직접 돌려 보기 위한 명령 순서다. 정본은 아래 「단계별 정본 문서」이고,
> 돌려 본 결과가 정리되면 이 문서는 지우거나 정본에 합친다.
>
> **2026-12-14 현행화** — 바로잡기 시연 수집(§2, 선택) · 그 export 가림(§3) · 평가 녹화 `--record`(§5-3, 선택)를
> 더했다. 수집 클라이언트가 파지 뒤 팔 관절이 멈출 때까지 기다리게 되어(상승 거부 69건 중 6건의 원인) 따로 할 일은 없다.

명령은 통합 명령 `rdfpctl` 을 기준으로 적었다. `rdfpctl` 이 다루지 않는 단계는 원래 명령을 쓰고
**(rdfpctl 없음)** 으로 표시했다: 수집 · 평가(robot-twin-client), 학습(rdfp-train), 추론 노드(P1), 어댑터(P2).

**모든 ROS 쪽 터미널은 먼저 환경을 켠다:**

```bash
cd ~/development/ros/rdfp_ws && source ./.rdfprc      # 또는 rdfp_env
```

---

## 1. 지우기

스택과 녹화가 내려간 상태에서 한다. 레코더가 살아 있으면 지우는 족족 다시 쓴다.

```bash
rdfpctl stack down --dry-run          # 무엇이 떠 있는지 먼저 본다
rdfpctl stack down                    # Isaac · ROS 잔여물 정리

rdfpctl data reset --config "$RDFP_DATA_ROOT/dataset.yaml" --check-only   # 지울 대상만 본다
rdfpctl data reset --config "$RDFP_DATA_ROOT/dataset.yaml"                # 'delete' 입력 후 삭제

# 옛 수집 seed 기록이 있으면 치운다 (없으면 생략)
[ -d /data/rdfp/collect_summaries ] && mv /data/rdfp/collect_summaries /data/rdfp/collect_summaries.old_$(date +%Y%m%d)
```

`data reset` 이 한 번에 지우는 것: DB(스키마를 다시 만든다), 적재 대기 bag, 보관 bag, 레코더 mp4, 학습 샘플.

## 2. 수집

**터미널 1 — 시뮬레이터** (2분쯤 걸린다. `/clock` 이 도는 것까지 확인하고 넘어간다)

```bash
rdfpctl sim isaac --gui               # 창이 필요 없으면 --headless
```

**터미널 2 — 로봇 스택 · 트윈 · 수집 계층 · rosbag 을 한 번에**

```bash
rdfpctl collect start panda_isaac --with-stack
```

"준비됐다" 안내가 나올 때까지 기다린다.

**터미널 3 — 에피소드 구동** (rdfpctl 없음)

```bash
cd ~/development/mdtpy/robot-twin-client
mkdir -p /data/rdfp/collect_summaries
.venv/bin/robot-twin-collect --repeat 20 \
    --summary-json /data/rdfp/collect_summaries/collect_$(date +%Y%m%d-%H%M%S).json
```

- 원하는 수만큼 이 명령을 되풀이한다. 매번 요약 파일이 새로 생기고, 나중에 평가가 이 파일들로 학습에 쓴 seed 를 뺀다.
- 다 모았으면 **터미널 2 에서 Ctrl-C** — rosbag 이 안전하게 닫히고(`metadata.yaml` 이 남는다) 스택도 함께 내려간다.

### 2-1. 바로잡기 시연을 섞을 때 (선택)

깨끗한 시연만으로는 정책이 "조금 빗나갔을 때 고치는 법"을 못 배운다. `--perturb-prob` 를 주면 집기 · 놓기의 하강 경로에
**D(하강) → P(옆으로 빗나감) → C(바로잡기)** 를 끼우고, 학습에서 가릴 P 의 연산 id 를 에피소드 metadata `perturbation`
에 남긴다.

**확률은 에피소드가 아니라 단계(집기 · 놓기)에 걸린다.** 에피소드마다 두 단계에서 따로 난수를 뽑아
`--perturb-prob` 보다 작으면 그 단계에 D → P → C 를 넣는다. 그래서 단계 확률이 `p` 일 때 깨끗한 시연(두 단계 모두
섭동 없음)의 비율은 `(1 − p)²` 이다 — `0.5` 를 주면 깨끗한 시연은 절반이 아니라 25 % 다. 옵션을 안 주면 섭동하지 않는다.

**예 — 깨끗한 시연을 대략 절반으로** (같은 터미널 3 에서). `(1 − p)² = 0.5` 에서 `p = 1 − √0.5 ≈ 0.29`:

```bash
.venv/bin/robot-twin-collect --repeat 300 --perturb-prob 0.29 \
    --summary-json /data/rdfp/collect_summaries/collect_perturb_$(date +%Y%m%d-%H%M%S).json
```

| 구분 | 확률 | 300회 중 (기대값) |
|---|---|---|
| **깨끗한 시연** | 0.71² ≈ 0.50 | **약 150** |
| 한 단계만 섭동 | 2 × 0.29 × 0.71 ≈ 0.41 | 약 124 |
| 집기 · 놓기 둘 다 섭동 | 0.29² ≈ 0.08 | 약 25 |

- 다른 비율도 같은 식으로 푼다 — 예: `0.4` 면 깨끗한 시연 0.36(300회 중 약 108), 섭동 에피소드를 40 % 로 하려면
  `1 − (1 − p)² = 0.4` 에서 `p ≈ 0.225`.
- 실제 개수는 기대값에서 흔들린다 — 난수(깨끗한 시연 수의 표준편차 약 ±9), 아래의 건너뛰는 경우(그만큼 깨끗한
  시연이 조금 많아진다), 실패한 회차도 에피소드로 남는 것(`outcome=failure` — 성공한 시연만 세면 그만큼 준다).

**정확히 반반으로 하려면** 확률에 맡기지 말고 두 번 나눠 모은다:

```bash
# 깨끗한 시연 150
.venv/bin/robot-twin-collect --repeat 150 \
    --summary-json /data/rdfp/collect_summaries/collect_clean_$(date +%Y%m%d-%H%M%S).json
# 바로잡기 시연 150 — 모든 에피소드의 집기 · 놓기 둘 다 섭동
.venv/bin/robot-twin-collect --repeat 150 --perturb-prob 1.0 \
    --summary-json /data/rdfp/collect_summaries/collect_perturb_$(date +%Y%m%d-%H%M%S).json
```

- 두 번 다 같은 수집 세션(터미널 2) 안에서 이어 돌리면 된다.
- `--seed` 를 주지 않으면 회차마다 무작위 배치라 둘이 겹칠 일이 드물다. `--seed` 를 줄 때는 두 실행의 범위가 겹치지
  않게 한다(같은 seed 는 같은 배치다).
- 이 방식의 섭동 에피소드는 전부 두 단계를 섭동한다 — 확률 방식(대부분 한 단계만)과 섞이는 모양이 다르다.
- 아래의 건너뛰는 경우가 있어 `1.0` 이어도 섭동 없는 단계가 드물게 생긴다.

**공통 사항**

- **1.0 이어도 그 단계만 건너뛰는 경우**가 있다 — 접근 높이와 바닥 하한 사이에 내려갈 여유가 없을 때, 정해진
  변위로 10 방향을 시도했는데 모두 이웃 물체에 30 mm 보다 가까울 때. 이유는 metadata 의 `perturbation.note` 에 남는다.
- 섭동을 넣지 않은 에피소드에도 `perturbation` 기록(넣지 않았다는 사실)이 남는다 — export 가 옛 에피소드와 "확률로
  깨끗하게 모은" 에피소드를 가를 수 있게.
- 크기는 기본값(변위 5~35 mm · yaw ±6°)을 그대로 쓴다 (`--perturb-min-mm` · `--perturb-max-mm` · `--perturb-yaw-deg`).
- 섭동 난수는 배치 seed 와 따로라(`seed + 1`), 같은 `--seed` 로 섭동 유무만 바꿔 다시 모을 수 있다.
- 파일럿(5회 × 2)에서 에피소드당 가린 원소는 8~11 % 였고 블록을 건드리거나 미끄러뜨린 일은 없었다.
- 요약 파일은 깨끗한 수집과 같은 디렉터리에 둔다 — 평가가 이 seed 도 빼야 한다.

## 3. 적재 → 학습 샘플

```bash
rdfpctl import --config "$RDFP_DATA_ROOT/dataset.yaml"
rdfpctl db episodes                   # 에피소드가 다 들어왔는지
rdfpctl db stats                      # 테이블별 행 수 (joint_states · image_frames 가 0 이 아니어야 한다)

rdfpctl export --config "$RDFP_DATA_ROOT/dataset.yaml" --out "$RDFP_DATA_ROOT/datasets/stack_v1"
```

- export 출력 끝의 **에피소드 수 · 샘플 수 · `camera_hz`(약 10 이어야 한다)** 를 적어 둔다.
- 섭동 에피소드(§2-1)가 있으면 export 가 metadata 를 보고 **P 시작부터 다음 연산 직전까지를 `is_pad` 로 자동으로
  가린다**(옵션 없음). 가린 건수와 규칙은 `manifest.json` 의 `perturbation_mask` 에 남는다. 기록이 불완전한 섭동
  에피소드(`perturbation_incomplete` · `perturbation_unmatched`)는 빠진다. ⚠️ `--format lerobot_v3` 는 원소 단위
  가림을 못 실어 **섭동 에피소드를 통째로 뺀다** — 이 절차의 기본 형식(npz)에서는 해당 없다.
- 적재 뒤에 더 수집할 계획이면 그 전에 적재한 bag 을 `rosbag_dir` 밖으로 옮긴다 — 안 옮기면 다음 회차의 관절
  데이터가 0 건이 된다. 명령은 runbook §2 「전 과정 한눈에」 아래에 있다.

## 4. 학습 (rdfpctl 없음)

GPU 를 Isaac 과 나눠 쓰지 않으므로 먼저 Isaac 을 내린다.

```bash
rdfpctl stack down
```

**ROS 를 켜지 않은 새 터미널**에서:

```bash
cd ~/development/rdfp/rdfp-train && mkdir -p outputs
DS=/data/rdfp/datasets/stack_v1

# 배선 확인 — 40 스텝, 1분 안쪽. 손실이 내려가고 "[train] 저장:" 이 찍히는지, samples_per_s 를 적어 둔다
.venv/bin/python -u -m rdfp_train.train --root "$DS" --recordings /data/rdfp/recordings \
    --steps 40 --save-every 0 --out /tmp/smoke && rm -rf /tmp/smoke

# 본 학습 — 기본 20,000 스텝, 5,000 스텝마다 체크포인트
.venv/bin/python -u -m rdfp_train.train --root "$DS" --recordings /data/rdfp/recordings \
    --out outputs/act 2>&1 | tee outputs/run.log
```

- 걸리는 시간은 `20000 × 8 ÷ samples_per_s` 초로 어림한다.
- 진행은 다른 터미널에서 본다: `tail -f ~/development/rdfp/rdfp-train/outputs/act/train_log.jsonl`
- 끝나면 `outputs/act/final/` 이 생긴다. 중간 체크포인트는 `outputs/act/step_XXXXXX/` 다.

## 5. 추론

이번에는 수집 계층 없이 띄운다. 터미널마다 `.rdfprc` 를 켠다.

| 터미널 | 명령 |
|---|---|
| 1 | `rdfpctl sim isaac --gui` |
| 2 | `rdfpctl stack up panda_isaac` |
| 3 | `rdfpctl twin up panda01` |
| 4 — P1 (rdfpctl 없음) | `./scripts/run_act_inference.sh --checkpoint ~/development/rdfp/rdfp-train/outputs/act/final` |
| 5 — P2 (rdfpctl 없음) | `ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_isaac` |

⚠️ 추론 중에는 `teleop_keyboard` · `robot-twin-collect` · `robot-twin-stack` · MCP 를 쓰지 않는다. 모두 추론 어댑터와
같은 팔 컨트롤러에 명령을 보낸다.

### 5-1. 먼저 팔을 움직이지 않고 출력만 보기 (권장)

P2(터미널 5)를 **띄우기 전에** 한다. P1 만 켜면 목표만 내고 팔은 움직이지 않는다.

```bash
ros2 service call /act_inference/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /act_inference/arm_targets --once        # 목표가 나오는지
ros2 topic echo /act_inference/gripper_cmd               # 그리퍼 심볼
ros2 service call /act_inference/enable std_srvs/srv/SetBool "{data: false}"
```

켜기가 거부되면 응답 `message` 에 이유가 나온다. P1 이 막 떴을 때는 카메라 주기를 아직 못 재서(30 프레임 필요)
거부한다 — 몇 초 뒤 다시 부른다.

### 5-2. 실제로 움직이기 — 평가 1회부터 (rdfpctl 없음)

터미널 5(P2)를 띄운 뒤:

```bash
cd ~/development/mdtpy/robot-twin-client
.venv/bin/robot-twin-eval --repeat 1 --seed 900000 \
    --exclude-seeds /data/rdfp/collect_summaries/*.json --checkpoint stack_v1 -v
```

- 한 회차: 장면 초기화 → `ready` 자세 → 정책 켜기 → 지켜보기 → 정책 끄기 → 판정.
- 끝나는 이유는 셋 중 하나다: 성공(얹힘 + 그리퍼 open 이 1.5 초 이어짐), 60 초 시간 제한, 노드 스스로 꺼짐.
- ⚠️ `--timeout 90` 처럼 시간 제한을 늘리면 P1 도 `-- -p max_duration_sec:=120.0` 을 붙여 띄운다. P1 의
  `max_duration_sec`(기본 60)는 sim 시계로 재므로, 늘리지 않으면 벽시계 70~90 초쯤에 노드가 먼저 꺼진다.
- P1 이 `numpy.dtype size changed` 로 죽으면 학습 venv 에 scipy 가 없는 것이다 —
  `cd ~/development/rdfp/rdfp-train && uv pip install --python .venv/bin/python 'scipy<1.16'`.
- 1회가 무사하면 `--repeat 20 --summary-json eval.json` 으로 늘린다.

**팔이 안 움직이면** 터미널 5(어댑터) 로그에서 거부 경고를 본다. 첫 목표가 속도 상한을 넘으면 어댑터가
메시지째 버린다. 그때는 상한을 올려 본다:

```bash
ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_isaac -p velocity_scale:=0.8
```

(기본값은 0.5 — 허용 속도 = `velocity_scale` × 관절 최대 속도)

### 5-3. 평가 롤아웃 녹화 (선택)

실패한 회차를 영상과 관절 기록으로 되짚어 보려면 `--record` 를 준다. 수집 계층을 **학습 데이터와 다른 자리**에 띄운
뒤에 평가한다(`--data-root` · `--recordings-dir` 둘 다 줘야 학습용 bag · mp4 에 안 섞인다):

```bash
# 터미널 6 — 평가용 수집 계층 + rosbag (Isaac 스택 · 트윈은 이미 떠 있다)
rdfpctl collect start panda_isaac --data-root /data/rdfp_eval/$(date +%Y%m%d) \
    --recordings-dir /data/rdfp_eval/$(date +%Y%m%d)/recordings

# robot-twin-client 터미널
.venv/bin/robot-twin-eval --record --repeat 20 --seed 900000 \
    --exclude-seeds /data/rdfp/collect_summaries/*.json --checkpoint stack_v1 \
    --summary-json /data/rdfp_eval/$(date +%Y%m%d)/eval.json
```

- 끝나면 터미널 6 에서 Ctrl-C. "기본 설정과 다르다" 경고는 데이터 루트를 바꿨기 때문이라 정상이다.
- 에피소드에는 `demonstration_source: policy` 가 실린다. 같은 DB 에 적재해도 **학습 export 는 `policy` 를 기본으로
  뺀다** — 섞일 걱정은 없다.
- Isaac 을 재기동한 뒤의 평가 녹화는 sim 시계가 되감겨 학습 수집과 에피소드 키가 겹칠 수 있고, 그 회차는 적재가
  거부된다. 볼 일만 있으면 bag · mp4 를 그대로 본다.

---

## 돌려 보며 적어 둘 것

처음 확인되는 항목들이다. 결과는 정본 문서에 옮긴다. **2026-12-14 1회차 결과는 옮겼다**(D4 의 rdfp-train README 만
남았다 — 그 저장소는 git 밖이다). 궤적 교체 순간의 튐은 재지 않았다.

| 단계 | 항목 | 정본에 옮길 곳 |
|---|---|---|
| 3 | 에피소드 수 · 샘플 수 · `camera_hz` | `docs/learning/미구현_목록.md` §0 C 행 |
| 2-1 · 3 | 섭동 에피소드 수 · 가린 원소 비율(`manifest.perturbation_mask`) | 바로잡기 시연 수집 설계 §8 |
| 4 | 무손실 녹화에서 `samples_per_s` · 학습 시간 · 최종 손실 | rdfp-train README D4 |
| 5-1 | P1 추론 지연(프레임 stamp → 발행) | 추론기 배치 스택 문서 §9 Q2 |
| 5-2 | 어댑터 거부 여부 · `velocity_scale` 값 | 같은 문서 §4.4 · §9 Q4 |
| 5-2 | 궤적 교체 순간의 튐(mock 1.5–3 mrad) | 같은 문서 §4.4 |
| 5-2 | 성공 판정이 맞았는가 · 성공률 | 같은 문서 §8.1 |

## 단계별 정본 문서

- 수집 ~ export: `docs/backends/isaac/isaac_bringup_runbook.md` §2
- 바로잡기 시연 수집 · 가림: `docs/learning/바로잡기_시연_수집_설계.md` §8, `docs/learning/저장_형식.md` §4.6
- 학습: `~/development/rdfp/rdfp-train/docs/학습_실행_절차.md`
- 추론 · 평가: `docs/learning/추론기_배치_스택_구성.md` §4.4 · §8.1 (평가 롤아웃 녹화는 §8.1 「평가 녹화」)
- `rdfpctl` 명령: `docs/rdfpctl_사용자_가이드.md`
