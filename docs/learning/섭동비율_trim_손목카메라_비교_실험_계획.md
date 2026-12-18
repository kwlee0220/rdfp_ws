# 섭동 비율 · trim · 손목 카메라 — ACT 블록 쌓기 비교 실험 계획 (2026-12-17)

Isaac 블록 쌓기 ACT 정책에서 세 요인의 효과를 따로 본다. 세 요인은 **섭동 시연의 비율**(0 · 2/3 · 1),
**정지 구간 잘라내기**(export `--trim-still`), **손목 카메라**다. 앞선 실험
([정지구간_섭동_학습_비교_실험.md](정지구간_섭동_학습_비교_실험.md))에서 섭동과 trim 이 함께일 때 92 % 가
나왔다. 이번에는 에피소드 수를 300 으로 고정하고 요인을 하나씩 바꾼다.

## 1. 모델

| 모델 | 무섭동 | 섭동 (`perturb_prob=1`) | trim | 손목 카메라 | 학습 데이터셋 (§4) |
|---|---|---|---|---|---|
| `act_pert_trim_wrist` | 100 | 200 | ✓ | ✓ | `mix_trim` |
| `act_all-pert_trim_wrist` | 0 | 300 | ✓ | ✓ | `pert_trim` |
| `act_trim_wrist` | 300 | 0 | ✓ | ✓ | `clean_trim` |
| `act_pert_wrist` | 100 | 200 | ✗ | ✓ | `mix` |
| `act_pert_trim` | 100 | 200 | ✓ | ✗ | `mix_trim` |
| `act` | 300 | 0 | ✗ | ✗ | `clean` |

### 1.1 비교

`act_pert_trim_wrist` 를 중심으로 요인 하나만 바꾼 쌍을 비교한다.

| 보려는 효과 | 비교 | 다른 것 |
|---|---|---|
| 섭동 비율 | `act_trim_wrist`(0) ↔ `act_pert_trim_wrist`(2/3) ↔ `act_all-pert_trim_wrist`(1) | 섭동 비율만 다르다 |
| trim | `act_pert_trim_wrist` ↔ `act_pert_wrist` | trim 만 다르다 |
| 손목 카메라 | `act_pert_trim_wrist` ↔ `act_pert_trim` | 카메라만 다르다(같은 데이터셋) |
| 기준선 | `act` | 세 요인이 모두 달라 원인을 가르지 못한다. 참고용이다 |

- `act_all-pert_trim_wrist` 에는 무섭동 시연이 없다. 모든 집기 · 놓기가 "빗나감 → 바로잡기"로 이루어진다. P(섭동) 구간은
  `is_pad` 로 가려지므로 빗나가는 동작 자체는 배우지 않는다. 남는 차이는 처음부터 바르게 내려가는 시연이 없다는 것이다.
- 앞선 실험의 최고 모델(섭동 포함 488, 92 %)과 숫자를 비교할 때는 차이를 함께 적는다. 앞선 실험은 `perturb_prob` 0.7,
  에피소드 488, 학습 80k step 이었다.

## 2. seed

### 2.1 구간

세 용도의 seed 구간을 겹치지 않게 나눈다. 같은 seed 는 같은 물체 배치를 만들므로, 구간이 겹치면 두 데이터가 같은
장면을 공유한다. `robot-twin-collect` 는 `--seed S --repeat N` 으로 연속 구간만 쓰므로(S, S+1, …) seed 를
"미리 만든다"는 것은 구간을 정한다는 뜻이다.

| 용도 | 구간 | 필요한 유효 개수 | 비고 |
|---|---|---|---|
| 무섭동 수집 | 30000 부터 | 300 | 보충은 같은 구간을 이어 쓴다(30300, 30301, …) |
| 섭동 수집 | 40000 부터 | 300 | 같음 |
| 평가 | 900000 ~ 900049 | 50 | 앞선 실험과 같은 50개다 |

- 앞선 실험의 수집 seed(10000~10100, 20000~20399)와 겹치지 않는다.
- 평가 seed 50개는 앞선 실험과 같은 장면이다. 그래서 앞선 다섯 모델과도 같은 조건으로 비교된다.

### 2.2 유효 seed

seed 는 아래 조건을 **모두** 만족해야 유효하다. 하나라도 어긋나면 그 seed 는 버리고 어느 모델에서도 쓰지 않는다.

| 조건 | 확인 방법 |
|---|---|
| 에피소드가 기록됐다 | 수집 요약(`--summary-json`)의 `episode: true` |
| 스크립트 쌓기가 성공했다 | 같은 요약의 `ok: true`. export 는 실패 에피소드를 기본으로 거르지 않으므로 여기서 뺀다 |
| export 에 포함됐다 | 기준 export(§4.1)의 `episodes.jsonl` 에 있다. `extra_camera_unpaired` · `perturbation_incomplete` · `assumed_full_duration` 로 빠지지 않았다 |
| (섭동 수집만) 섭동이 실제로 두 번 걸렸다 | 에피소드 metadata `perturbation.masked_operations` 가 2개(집기 · 놓기)다 |

`perturb_prob=1` 이어도 섭동이 빠질 수 있다. 접근 높이와 바닥 사이에 여유가 없거나, 이웃 물체를 피하는 방향을
10번 안에 찾지 못하면 그 단계는 섭동 없이 간다. 그래서 섭동 개수는 설정이 아니라 기록된 `masked_operations` 로 센다.

### 2.3 모델별 seed 선택

유효 seed 를 **seed 순서대로** 정렬한 목록을 `clean_valid` · `pert_valid` 라 하고, 모델마다 앞에서부터 쓴다.

| 모델 | 무섭동 | 섭동 |
|---|---|---|
| `*_pert_*` (혼합) | `clean_valid[:100]` | `pert_valid[:200]` |
| `act_all-pert_trim_wrist` | – | `pert_valid[:300]` |
| `act_trim_wrist` · `act` | `clean_valid[:300]` | – |

혼합 모델의 데이터는 무섭동 · 섭동 300 모델의 데이터에 포함된다(앞 100개 · 앞 200개).

## 3. 수집

### 3.1 준비

- 스택: `panda_isaac` + 트윈 `panda01` + 수집 계층(`rdfp_collect`, 손목 카메라 레코더 포함).
- 레코더는 커밋 `1501c11`(정지 시점에 처리 중인 프레임을 남긴다) 이후 빌드여야 한다. 앞선 수집에서는 손목 카메라
  짝이 없어 10개가 export 에서 빠졌다.
- **손목 카메라를 쓰지 않는 모델도 손목 카메라를 켠 채 수집한다.** 데이터는 한 벌이고, 학습할 때 카메라를 고른다(§5).

### 3.2 명령

```bash
SUM=/data/rdfp/collect_summaries
# 무섭동 300
robot-twin-collect --seed 30000 --repeat 300 --summary-json $SUM/clean2_30000.json
# 섭동 300 (집기 · 놓기 모두 섭동)
robot-twin-collect --seed 40000 --repeat 300 --perturb-prob 1 --summary-json $SUM/pert2_40000.json
```

나눠 돌릴 때는 `--seed` 를 이어서 준다(예: `--seed 30100 --repeat 100`).

### 3.3 보충

1. 적재(`rdfpctl bag import`)한 뒤 기준 export(§4.1)를 돌린다.
2. §2.2 로 유효 seed 를 센다.
3. 모자라면 구간 끝 다음 seed 부터 모자란 만큼(여유를 두고) 더 수집하고 1로 돌아간다.

## 4. export

### 4.1 기준 export와 유효 목록

손목 카메라를 포함하고(`--extra-cameras all`, 기본) trim 없이 전체 수집분을 한 번 내보낸다. 이 결과로
`clean_valid` · `pert_valid` 를 확정하고, 두 목록을 파일로 남긴다(seed 와 DB 에피소드 id 쌍).

### 4.2 학습 데이터셋

다섯 데이터셋 모두 **확정 목록의 에피소드 id 를 `--episodes` 로 넘겨** 만든다. 같은 seed 가 같은 에피소드라는 것을
export 의 제외 규칙에 맡기지 않는다.

| 데이터셋 | 에피소드 | 옵션 |
|---|---|---|
| `mix_trim` | `clean_valid[:100]` + `pert_valid[:200]` | `--trim-still` |
| `mix` | 위와 같음 | – |
| `pert_trim` | `pert_valid[:300]` | `--trim-still` |
| `clean_trim` | `clean_valid[:300]` | `--trim-still` |
| `clean` | `clean_valid[:300]` | – |

- 전부 손목 카메라 포함, npz 형식, 나머지는 기본값이다(chunk 20 · trim 임계 0.05 rad/s · 정지 유지 0.2 s).
- 내보낸 뒤 각 `episodes.jsonl` 의 에피소드 수가 표와 같은지 확인한다. 적으면 목록과 export 제외가 어긋난 것이다.

## 5. 학습

- `rdfp-train`, 모든 모델 **60,000 step**. batch 8, chunk 20 등 나머지는 앞선 실험과 같다.
- 손목 카메라 미포함 모델(`act_pert_trim` · `act`)은 같은 데이터셋에 `--no-extra-cameras` 를 준다.
- step 이 같아도 epoch 는 모델마다 다르다. trim 은 샘플을 약 20 % 줄이고, 섭동 에피소드는 바로잡기 동작만큼 길다.
  결과에 모델별 **샘플 수 · epoch 수**(= 60,000 × 8 ÷ 샘플 수)를 함께 적는다.
- 마지막 체크포인트(`final`)로 평가한다. 검증 손실은 없다.
- GPU 를 Isaac 과 함께 쓰지 않는다(수집 · 평가 중에는 학습하지 않는다).

## 6. 평가

### 6.1 실행

모델마다 같은 50개 seed 로 한 번씩 돌린다.

```bash
robot-twin-eval --record --repeat 50 --seed 900000 --timeout 60 \
    --checkpoint <모델> --summary-json <평가 디렉터리>/<모델>.json \
    --exclude-seeds /data/rdfp/collect_summaries/*.json
```

- `--exclude-seeds` 에 앞선 실험과 이번 수집의 요약을 **모두** 넘긴다. 평가 구간(900000~)은 수집 구간과 겹치지 않으므로
  seed 는 900000~900049 그대로다. 실행 로그의 첫 seed 와 마지막 seed 를 확인한다.
- 평가 녹화는 학습 데이터와 떼어 둔다(`run_collect_isaac.sh --data-root <평가용> --recordings-dir <평가용>`,
  [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §8.1). DB 에는 적재하지 않는다.
- **시간 제한은 60 s 다**(앞선 실험은 90 s). 벽시계 기준이라 Isaac 이 실시간보다 느리면 정책이 쓰는 sim 시간은 그만큼
  짧다. 평가는 수집과 같이 **headless** Isaac 으로 돌리고, 속도가 모델마다 달라지지 않게 평가 중에 다른 GPU 작업을 하지 않는다.
- 앞선 실험과 비교할 때는 시간 제한 차이를 함께 적는다. 앞선 실험의 성공 회차는 성공까지 sim 시간 중앙값이 28~48 s 였다.
  60 s 안에 늦게 성공하는 회차는 이번에는 시간 초과가 될 수 있다. 요약 JSON 의 `first_success_sec` 으로 그 몫을 확인한다.

### 6.2 성공 판정

블록이 실린더 위에 얹혀 있고 그리퍼가 열려 있으면 성공이다. 앞선 실험의 가로 거리 조건은 뺀다 (2026-12-17 확정).

| 조건 | 새 기준 | 옛 기준(앞선 실험) |
|---|---|---|
| 높이차가 기대값(두 반높이의 합, 55 mm) ±8 mm | ✓ | ✓ |
| 그리퍼 `open` | ✓ | ✓ |
| 블록 · 실린더 중심의 가로 거리 ≤ 20 mm | – | ✓ |

- 그리퍼 조건은 남긴다. 빼면 쥔 채 실린더 위에 내려놓고 멈춘 회차(C2)도 성공이 된다.
- 높이차 조건이 "실린더 위에 있다"를 판정한다. 실린더 밖으로 떨어졌거나 크게 기울어 걸쳐 있으면 높이차가 기대값보다
  작아 실패다.
- **평가기 코드는 고치지 않는다.** `robot-twin-eval` 의 `ok` 는 옛 기준 그대로 두고, 요약 JSON 의 회차별 `check`
  (`lateral_m` · `height_gap_m`)와 `gripper` 로 두 기준을 모두 계산한다. 결과표에는 두 성공률을 나란히 싣는다. 옛 기준
  값이 있어야 앞선 실험과 비교된다.

### 6.3 실패 유형과 정지 지표

앞선 실험 §4.2 · §4.3 의 분류(A · B · C1 · C2 · D · E)와 정지 지표를 그대로 쓴다. 새 기준에서는 "얹었지만 가로 20 mm 를
넘은" 회차가 E 가 아니라 성공이 된다. 실패 유형 표는 새 기준의 실패만으로 만든다.

## 7. 해석할 때의 한계

- 모델마다 학습 1회, 평가 50회다. 성공률 70 % 근처에서 95 % 신뢰구간은 약 ±13 %p 다. 이보다 작은 차이는 확정하지 않는다.
- 차이가 애매하면(두 모델 차가 20 %p 안쪽) 그 두 모델만 평가 seed 50개를 더 돌린다(900050 부터).
- 모든 평가는 Isaac 의 한 scene(블록 1 · 실린더 1)이다.

## 8. 자료 위치와 수집 기록

| 무엇 | 경로 |
|---|---|
| 수집 요약 | `/data/rdfp/collect_summaries/clean2_*.json` · `clean3_30300.json` · `pert2_*.json` |
| 실행 스크립트 · 로그 | `/data/rdfp/logs/exp20261217/` (`run_*.sh` · `validate.py` · `build_datasets.sh` · `train_all.sh`) |
| rosbag (적재 끝) | `/mnt/sda1/rdfp/rosbag_imported/2026-12-17/` (세션 3개) |
| 기준 export | `/mnt/sda1/rdfp/datasets/exp1217_baseline2` (후보 616 → 남김 612) |
| 유효 목록 | `/data/rdfp/logs/exp20261217/valid.json` — 무섭동 305 · 섭동 307 |
| 데이터셋 | `/mnt/sda1/rdfp/datasets/exp1217_{mix_trim,mix,pert_trim,clean_trim,clean}` |
| 체크포인트 | `rdfp-train/outputs/exp1217/<모델>/` (로그 `<모델>.log`) |
| 평가 녹화 · 요약 | (정한다) |

### 8.1 수집 기록 (2026-12-17)

- **무섭동**: 30000~30299 300회 전부 녹화 · 성공. 유효 297 — 30000 · 30001 은 export 가
  `assumed_full_duration` 으로 빼고, 30002 는 DB 에 에피소드가 없다. 30300~30307 8회를 보충해 305.
- **섭동 간섭**: 다른 머신(10.254.91.75, 펑션베이 스택 + Unity endpoint)이 같은 `ROS_DOMAIN_ID` 31 에서
  `/clock` · `/tf` · `/session` 등을 냈다. 15:53~15:54 와 16:19 이후에 `reset_scene` 의 `unknown object` ·
  `start_episode rejected` · `TIMED_OUT` 가 났고, 그 머신을 내린 뒤 스택을 다시 띄워 40135 부터 이었다.
  **40017~40026 · 40055~40134 는 버린다** (40100~40134 는 수집하지 않았다). 외부 `/session` 이 만든
  메타데이터 없는 에피소드 하나(DB id 822)도 쓰지 않는다. 같은 일을 막으려면 수집 중에는 도메인 31 의
  discovery 포트(7400 + 250×31 = 15150)에 다른 IP 가 보이는지 감시한다.
- **섭동**: 40000~40399 중 간섭 구간을 뺀 365회의 요약에서 유효 307 (스크립트 실패 18 · 녹화 안 됨 39 ·
  DB 없음 1). 간섭 이후 묶음(40135~40399)은 265회 중 263회가 섭동 2회까지 정상이었다.
- **데이터셋** (모두 300 에피소드, 제외 0): `mix_trim` 87,532 · `mix` 120,861 · `pert_trim` 94,276 ·
  `clean_trim` 73,961 · `clean` 93,437 샘플.
- **export 주의**: 카메라가 둘이라 `--camera-topic /isaac/camera/image_raw` 를 줘야 한다. 프레임 · 관절 상태가
  없는 에피소드(전부 간섭 구간)는 export 를 멈추게 하므로 후보에서 미리 뺐다.
