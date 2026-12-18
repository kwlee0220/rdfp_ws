# Temporal Ensembling — 원리와 추론 노드(P1) 구현 지침

> **문서 성격**: ACT 추론 기법인 Temporal Ensembling의 원리 설명서이자, 추론 노드(P1) 구현 시 따라야 할 기술 지침이다.
> **상태**: 2026-12-13 작성. 추론 노드(P1)는 미구현 상태이다([미구현_목록.md](미구현_목록.md) §6 P1).
> **문서 관계**: 방식 선택(a · b · c)의 결론은 [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §5.2에 정리되어 있으며, 본 문서는 그 기술적 배경과 상세 구현 지침을 다룬다. 미확정 세부 사항은 [열린_결정.md](열린_결정.md) O-23으로 관리한다.
> **확인 근거**: `lerobot==0.4.4` 소스(`modeling_act.py` · `configuration_act.py` · `processor_act.py`), `rdfp-train` 소스(`train.py` · `dataset.py`) 및 시험 체크포인트 후처리기 동작, 2026-12-01 Isaac 블록 쌓기 수집 50개 에피소드의 프레임 stamp 실측(부록 A).

---

## 목차

1. [개요 및 요약](#1-개요-및-요약)
2. [배경 및 원리](#2-배경-및-원리)
   - [2.1 왜 필요한가 — Action Chunking의 두 가지 한계](#21-왜-필요한가--action-chunking의-두-가지-한계)
   - [2.2 동작 원리 — 동일 시점 예측의 지수 가중 평균](#22-동작-원리--동일-시점-예측의-지수-가중-평균)
3. [`lerobot==0.4.4` 구현 분석과 본 프로젝트의 문제](#3-lerobot044-구현-분석과-본-프로젝트의-문제)
   - [3.1 활성화 조건 및 설정 제약](#31-활성화-조건-및-설정-제약)
   - [3.2 내부 동작 — 호출 횟수 기반 Online 평균](#32-내부-동작--호출-횟수-기반-online-평균)
   - [3.3 전·후처리 파이프라인과 정규화 공간의 평균 등가성](#33-전후처리-파이프라인과-정규화-공간의-평균-등가성)
   - [3.4 본 프로젝트의 문제 — 물리 시간 레이블과 위상 불일치](#34-본-프로젝트의-문제--물리-시간-레이블과-위상-불일치)
4. [설계 대안 비교 (a · b · c)](#4-설계-대안-비교-a--b--c)
5. [(b) Timestamp 인덱스 앙상블 구현 지침](#5-b-timestamp-인덱스-앙상블-구현-지침)
   - [5.1 추론 노드(P1) 내부 데이터 흐름](#51-추론-노드p1-내부-데이터-흐름)
   - [5.2 타임 슬롯(slot) 인덱싱과 격자 검증](#52-타임-슬롯slot-인덱싱과-격자-검증)
   - [5.3 `TimestampEnsembler` 구현 참고 코드](#53-timestampensembler-구현-참고-코드)
   - [5.4 추론·역정규화·메모리 정리 호출 흐름](#54-추론역정규화메모리-정리-호출-흐름)
   - [5.5 그리퍼 출력 처리](#55-그리퍼-출력-처리)
   - [5.6 프레임 누락 시 슬롯 발행 트리거 선택](#56-프레임-누락-시-슬롯-발행-트리거-선택)
   - [5.7 에피소드(회차) 초기화](#57-에피소드회차-초기화)
6. [검증 및 실험 계획](#6-검증-및-실험-계획)
7. [FunctionBay 단계 — 격자 밖 프레임 보간 (2026-12-17 구현)](#7-functionbay-단계--격자-밖-프레임-보간-2026-12-17-구현)
- [부록 A. 확인 근거](#부록-a-확인-근거)
- [부록 B. 관련 문서](#부록-b-관련-문서)

---

## 1. 개요 및 요약

- **기법 정의**: ACT는 단일 관측으로 미래 $k$ 스텝의 행동 시퀀스(action chunk)를 예측한다(본 프로젝트 기준 $k = 20$, 스텝 간격 $\text{step} = 100\text{ ms}$, 총 $2.0\text{ s}$). **Temporal Ensembling**은 매 스텝 추론을 수행하고, 동일한 미래 목표 시점을 가리키는 여러 chunk의 예측값을 지수 가중 평균하여 최종 명령을 산출하는 **추론 전용(학습 무관)** 기법이다.
- **기존 구현의 한계**: `lerobot==0.4.4`의 `ACTTemporalEnsembler`는 **메서드 호출 1회 = 1스텝 경과**로 가정한다. 반면 본 프로젝트의 행동 레이블은 **물리 시간**($\tau_j = t_i + \Delta + j \times 100\text{ ms}$)으로 정의되어 있으므로, 카메라 프레임이 누락되거나 콜백이 지연되면 앙상블 버퍼의 시간 위상이 어긋난다. 이때 예외나 경고는 발생하지 않는다.
- **권고 방식**: **(b) Timestamp 인덱스 앙상블**을 추론 노드(P1)에 직접 구현하고, **(c) 앙상블 미사용**을 성능 비교 기준선(baseline)으로 함께 구현한다. 구현 시 `policy.select_action()` 대신 `policy.predict_action_chunk()`를 호출하여 `lerobot` 내부의 앙상블러와 행동 큐를 모두 우회한다(§5).
- **전제 조건 실측**: Isaac 환경에서는 카메라 프레임 stamp 14,425개가 모두 동일 위상의 $100\text{ ms}$ 격자 위에 있으며, 프레임 간격도 예외 없이 $100\text{ ms}$의 정수배(최대 $600\text{ ms}$)임을 실측으로 확인했다(부록 A.1). **벽시계 카메라(FunctionBay · 실기)는 격자에 오지 않으므로** chunk 를 격자 칸에 선형 보간해 넣는다(§7, 2026-12-17).

| 핵심 항목 | 본 프로젝트 기준값 / 결정 | 근거 위치 |
|---|---|---|
| Chunk 길이 ($k$) · 스텝 간격 · 첫 스텝 오프셋 ($\Delta$) | $k = 20$, $\text{step} = 0.1\text{ s}$, $\Delta = 0.1\text{ s}$ | [학습_샘플_사양.md](학습_샘플_사양.md) §6 |
| 채택 방식 / 비교 기준선 | **(b) Timestamp 인덱스 앙상블** / (c) 앙상블 미사용 | §4, [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §5.2 |
| 정책 호출 메서드 | `policy.predict_action_chunk(batch)` (`select_action` 미사용) | §3.1, §5.4 |
| 추론 지연 예산 | $< 100\text{ ms}$ (프레임 수신 ~ 명령 발행) | §5.6, §6 |
| 격자 밖 프레임 | `frame_grid`: sim 시계면 `strict`(멈춤), 벽시계면 `resample`(칸에 선형 보간) — 기본 `auto` | §5.2, §7 |
| 미확정 설계 항목 | 프레임 누락 시 발행 트리거(격자 타이머 vs 다점 궤적) | §5.6, [열린_결정.md](열린_결정.md) O-23 |

---

## 2. 배경 및 원리

### 2.1 왜 필요한가 — Action Chunking의 두 가지 한계

ACT는 단일 시점의 행동 하나가 아니라 $k$ 스텝 분량의 행동 시퀀스(action chunk)를 한 번에 예측한다. 매 스텝 단일 행동을 예측하는 정책에 비해 오차 누적(compounding error)이 적고, 사람 시연에 포함된 일시적 정지(pause)나 다봉성(multimodality)에도 강건하다.

그러나 예측한 chunk를 **"앞에서부터 $k$ 스텝을 모두 실행한 뒤 다시 추론하는 방식(open-loop chunk 실행)"**으로 사용하면 두 가지 문제가 발생한다.

1. **Chunk 경계에서의 궤적 불연속(점프)**: 새 chunk의 첫 번째 목표 관절값이 이전 chunk의 마지막 값과 연속적으로 이어진다는 보장이 없다. $100\text{ ms}$ 사이에 목표 위치가 급변하면 JTC(`JointTrajectoryController`)가 이를 급가속으로 추종하면서 동작이 튄다.
2. **장시간 Open-Loop 구간**: $k = 20$ 스텝($2.0\text{ s}$) 동안 새로운 관측을 전혀 반영하지 못한다. 작업 중 물체가 미끄러지거나 파지 정렬이 어긋나더라도 다음 추론 시점까지 이를 보정할 수 없다.

### 2.2 동작 원리 — 동일 시점 예측의 지수 가중 평균

매 스텝($100\text{ ms}$)마다 추론을 수행하면, 미래의 특정 목표 시점 $\tau$에 대해 **최근 최대 $k$ 개의 chunk가 각각 하나의 예측값을 생성**해 둔 상태가 된다. 아래 표는 $k = 4$인 단순화 예시에서 여러 시점의 chunk가 동일한 목표 시점 $\tau_n$에 어떻게 중첩되는지를 보여준다.

| 추론 시점 | 생성된 Chunk (인덱스 $j = 0, \dots, k-1$) | $\tau_1$ | $\tau_2$ | $\tau_3$ | $\tau_4$ | $\tau_5$ | $\tau_6$ |
|---|---|:-:|:-:|:-:|:-:|:-:|:-:|
| $t_0$ | $\text{chunk}(t_0)$ | $a_{t_0}[0]$ | $a_{t_0}[1]$ | $a_{t_0}[2]$ | $a_{t_0}[3]$ | — | — |
| $t_1$ | $\text{chunk}(t_1)$ | — | $a_{t_1}[0]$ | $a_{t_1}[1]$ | $a_{t_1}[2]$ | $a_{t_1}[3]$ | — |
| $t_2$ | $\text{chunk}(t_2)$ | — | — | $a_{t_2}[0]$ | $a_{t_2}[1]$ | $a_{t_2}[2]$ | $a_{t_2}[3]$ |
| $t_3$ | $\text{chunk}(t_3)$ | — | — | — | $a_{t_3}[0]$ | $a_{t_3}[1]$ | $a_{t_3}[2]$ |
| **앙상블 결과** | **시점별 가중 평균** | 1개 평균 | 2개 평균 | 3개 평균 | **4개 평균** | … | … |

특정 목표 시점 $\tau$에 도착한 예측값들을 도착 순서대로 $a_0(\tau), a_1(\tau), \dots, a_{N-1}(\tau)$라 할 때($i = 0$이 가장 오래된 예측, 최대 $N = k$), 최종 명령 $\hat{a}(\tau)$는 ACT 원 논문(Algorithm 2)에 따라 다음과 같이 지수 가중 평균으로 계산한다.

$$w_i = \exp(-m \cdot i), \qquad \hat{a}(\tau) = \frac{\sum_{i=0}^{N-1} w_i \cdot a_i(\tau)}{\sum_{i=0}^{N-1} w_i}$$

계수 $m$에 따른 정규화 가중치 분포($k = 20$ 기준)는 다음과 같다.

| 계수 $m$ | 가장 오래된 예측 ($i = 0$) | 가장 최신 예측 ($i = 19$) | 동작 특성 |
|---|---:|---:|---|
| $0$ | $0.050$ | $0.050$ | 모든 예측에 동일 가중치(단순 평균) |
| **$0.01$ (논문 기본값)** | **$0.055$** | **$0.045$** | 단순 평균에 가까우며, 오래된 예측의 비중이 소폭 높음 |
| $0.1$ | $0.110$ | $0.016$ | 오래된 예측 위주 — 궤적이 매우 매끄러우나 외란 반응이 둔함 |
| $-0.1$ | $0.016$ | $0.110$ | 최신 예측 위주 — 반응은 민첩하나 action chunking의 평활화 이점이 감소 |

> **참고 — 왜 오래된 예측에 더 큰 가중치를 주는가?**
> 직관적으로는 최신 관측 기반의 예측이 더 정확할 것처럼 보이지만, `lerobot` 문서(PR #319 실험 근거)에 따르면 최신 예측의 가중치를 과도하게 높이면 action chunking이 제공하는 시간적 일관성 이점이 약화된다. 본 프로젝트에서는 $m$을 고정 상수로 두지 않고 실험 변수로 검증한다(§6).

**트레이드오프 요약**:

| 장점 | 비용 / 한계 |
|---|---|
| chunk 경계 없이 연속적이고 매끄러운 궤적 생성 | 매 스텝 추론을 수행해야 하므로 추론 지연이 $100\text{ ms}$ 미만이어야 함 |
| 매 스텝 최신 관측이 예측에 반영됨 | 과거 예측이 섞여 급격한 환경 변화에 대한 반응이 지연됨 |
| 단발성 이상 예측(outlier)이 여러 예측의 평균으로 완화됨 | 에피소드 초반 $k - 1$ 스텝 동안은 누적 예측 수가 적어 평활화 효과가 약함 |

---

## 3. `lerobot==0.4.4` 구현 분석과 본 프로젝트의 문제

### 3.1 활성화 조건 및 설정 제약

- `rdfp-train`(`train.py`)으로 학습 시 체크포인트에 저장되는 기본 설정은 `chunk_size=20`, `n_action_steps=20`, `temporal_ensemble_coeff=None`(비활성)이다.
- `lerobot` 내장 앙상블러를 활성화하려면 모델 로드 시 `temporal_ensemble_coeff`(예: `0.01`)와 **`n_action_steps=1`**을 반드시 함께 지정해야 한다. `temporal_ensemble_coeff`가 설정되어 있는데 `n_action_steps > 1`이면 `ACTConfig.__post_init__()`가 `NotImplementedError`를 발생시킨다(`configuration_act.py:139`).
- 활성화되면 `ACTPolicy.select_action()`은 내부 행동 큐(`_action_queue`)를 사용하지 않고, 호출될 때마다 `predict_action_chunk()` → `temporal_ensembler.update()`를 실행한다(`modeling_act.py:109~112`).

### 3.2 내부 동작 — 호출 횟수 기반 Online 평균

`ACTTemporalEnsembler`(`modeling_act.py:165~253`)는 과거 chunk 전체를 메모리에 보관하지 않고, 길이 $k$의 버퍼에 **시점별 누적 평균(`ensembled_actions`)과 누적 예측 수(`ensembled_actions_count`)**만 유지하며 online으로 평균을 갱신한다.

1. **초기화(첫 호출)**: 첫 chunk를 버퍼에 그대로 복사하고 모든 슬롯의 카운트를 $1$로 설정한다.
2. **Online 갱신(이후 호출)**: 새 chunk의 앞 $k - 1$개 스텝을 버퍼의 기존 $k - 1$개 슬롯에 가중 평균으로 합산한다. 각 슬롯의 현재 카운트 `count`를 인덱스로 하여 가중치 $w[\text{count}]$를 적용하므로, **가중치는 해당 슬롯에 예측이 도착한 순서**로 결정된다. 새 chunk의 마지막 스텝은 버퍼 끝에 새 슬롯(카운트 $1$)으로 추가한다.
3. **소비 및 시프트**: 버퍼의 0번 슬롯을 꺼내(**소비**) 반환하고, 나머지 슬롯을 왼쪽으로 **1칸 시프트(shift)**한다.
4. **초기화 메서드**: `reset()`은 버퍼를 비우며, `policy.reset()` 내부에서 자동 호출된다.

**3번의 "호출당 무조건 1칸 시프트"가 본 프로젝트에서 발생하는 문제의 근본 원인이다.** 버퍼의 인덱스가 물리 시간이 아니라 `update()` 호출 횟수에 종속되어 있기 때문이다.

### 3.3 전·후처리 파이프라인과 정규화 공간의 평균 등가성

`predict_action_chunk()`와 `select_action()`은 모두 **정규화된 공간(normalized space)**의 텐서를 반환한다. 입력 정규화와 출력 역정규화는 `make_act_pre_post_processors()`(`processor_act.py`)가 생성하는 파이프라인이 담당한다.

- **전처리기(`preprocessor`)**: `RenameObservations`(빈 맵) → `AddBatchDimension` → `Device(config.device)` → `Normalizer` 순서로 동작한다.
- **후처리기(`postprocessor`)**: `Unnormalizer(policy_postprocessor.json)` → `Device("cpu")` 순서로 동작하므로, GPU 텐서를 입력하면 역정규화된 **CPU 텐서**를 반환한다.

시험 체크포인트와 `rdfp-train` 소스(`dataset.py:298~325`)를 통해 확인한 핵심 성질 세 가지는 다음과 같다(부록 A.2).

1. **형상 보존**: 후처리기는 단일 스텝 `(1, 10)`뿐만 아니라 chunk 전체 `(1, 20, 10)`에도 그대로 적용되며 텐서 형상을 유지한다.
2. **그리퍼 차원 통과**: `rdfp_train/dataset.py`의 `lerobot_stats()`가 그리퍼 one-hot 3차원(인덱스 7~9)의 통계를 $\text{mean} = 0, \text{std} = 1$로 고정하므로, 역정규화를 거쳐도 그리퍼 값은 변하지 않고 그대로 통과한다.
3. **평균과 역정규화의 교환 법칙 성립**: 역정규화는 아핀 변환($x \cdot \sigma + \mu$)이므로 가중 평균(합이 1인 선형 결합)과 순서를 바꾸어도 수학적으로 동일한 결과를 낸다.

$$\left(\sum_i \tilde{w}_i x_i\right)\sigma + \mu = \sum_i \tilde{w}_i (x_i \sigma + \mu), \qquad \sum_i \tilde{w}_i = 1$$

따라서 **정규화 공간에서 앙상블 평균을 계산한 뒤 최종 발행할 1개 스텝에만 후처리기를 적용**하면 결과가 동일하면서도 역정규화 연산량을 20배 줄일 수 있다.

### 3.4 본 프로젝트의 문제 — 물리 시간 레이블과 위상 불일치

본 프로젝트의 행동 레이블은 호출 횟수가 아니라 **물리 시간**으로 정의된다([학습_샘플_사양.md](학습_샘플_사양.md)). 프레임 stamp $t_i$에서 예측한 chunk의 $j$번째 요소는 목표 시점 $\tau_j = t_i + \Delta + j \times 100\text{ ms}$ ($\Delta = 100\text{ ms}$)의 관절 계획이다.

프레임이 정상 수신될 때는 호출 횟수와 물리 시간이 일치하지만, **프레임이 1개라도 누락되면 `ACTTemporalEnsembler`의 버퍼 시프트가 누락 횟수만큼 뒤처져 위상이 어긋난다.**

| 수신 상황 | 수신된 프레임 (물리 시간) | `ACTTemporalEnsembler` (호출 횟수 기반) | `TimestampEnsembler` (물리 시간 기반) |
|---|---|---|---|
| **정상 수신** | $t_0 \to t_1 \to t_2 \to t_3$ ($300\text{ ms}$ 경과, 4회 호출) | 버퍼 3칸 시프트 → $t_3$의 $j=0$이 $\tau_4$ 슬롯에 합산 ✅ | 슬롯 번호 $n(t_3)+1 = 4$ → $\tau_4$ 슬롯에 합산 ✅ |
| **$t_2$ 프레임 누락** | $t_0 \to t_1 \to \times \to t_3$ ($300\text{ ms}$ 경과, **3회 호출**) | 버퍼 **2칸만** 시프트 → $t_3$의 $j=0$($\tau_4$ 예측)이 **$\tau_3$ 슬롯에 섞임** ❌ | $n(t_3) = 3$으로 계산 → $\tau_4$ 슬롯에 정확히 합산 ✅ |

누락이 한 번 발생하면 이후 1개 chunk 길이($2.0\text{ s}$) 동안 **서로 다른 목표 시점의 예측값이 같은 슬롯에서 평균**된다. 팔이 이동 중일 때 $100\text{ ms}$ 어긋난 목표가 혼합되어 궤적이 흐려지고 반응이 지연되지만, 런타임 오류나 경고는 전혀 발생하지 않는다. 학습-배치 규약 불일치가 항상 그렇듯 평가 성공률 하락으로만 드러난다.

**실측 프레임 누락 빈도**:
레코더 구독 QoS를 `RELIABLE`로 수정한 이후인 2026-12-01 Isaac 수집 데이터에서도 총 14,375개 프레임 간격 중 **73건(0.5%)이 $200\text{ ms}$ 이상**이었으며 최대 간격은 $600\text{ ms}$였다(부록 A.1; 수정 전 `BEST_EFFORT` 시기는 15%). 추론 노드는 레코더와 동일 호스트에서 같은 카메라 토픽을 구독하면서 GPU 추론 부하까지 추가로 부담하므로, 누락 빈도는 이와 비슷하거나 더 높을 것으로 가정하고 설계해야 한다.

---

## 4. 설계 대안 비교 (a · b · c)

| 대안 | 동작 방식 | 장점 | 단점 / 리스크 | 채택 여부 |
|---|---|---|---|---|
| **(a) 고정 타이머** | sim 시계 기준 $100\text{ ms}$ 주기로 `select_action()` 호출. 새 프레임이 없으면 직전 영상을 재사용 | `lerobot` 내장 앙상블러를 그대로 사용 가능 | 프레임 누락 구간에서 **"수백 ms 오래된 영상 + 현재 `qpos`"** 라는 학습 분포 밖(OOD) 조합이 입력됨 | 미채택 |
| **(b) Timestamp 인덱스 앙상블** | `predict_action_chunk()`로 chunk를 받아 프레임 stamp $t_i$ 기준으로 목표 시점 $\tau$ 슬롯에 누적 평균 | 프레임이 누락되어도 시간 위상이 어긋나지 않음. 누락 구간의 목표는 이전 chunk들이 쌓아 둔 예측으로 보완 가능 | 수십 줄 수준의 자체 앙상블러 구현 및 누락 시 발행 트리거 설계 필요 | **권고 (주 구현)** |
| **(c) 앙상블 미사용** | chunk의 앞 $n$ 스텝($n < 20$)을 순차 실행한 뒤 재추론 (`n_action_steps = n`) | 구현이 가장 단순하고 추론 부하가 낮음 | chunk 경계에서 궤적 불연속(점프) 발생 가능 | **비교 기준선 (함께 구현)** |

---

## 5. (b) Timestamp 인덱스 앙상블 구현 지침

### 5.1 추론 노드(P1) 내부 데이터 흐름

```mermaid
flowchart LR
    OBS["관측 수신<br/>카메라 프레임 (stamp = t_i)<br/>/joint_states · /gripper_states"]
    PRE["preprocessor<br/>배치 차원 · GPU 이동 · 정규화"]
    ACT["ACTPolicy<br/>predict_action_chunk(batch)<br/>→ (1, 20, 10) 정규화 공간"]
    ENS["TimestampEnsembler<br/>n0 = slot(t_i)<br/>각 j → 슬롯 n0 + delta_steps + j 누적"]
    VAL["발행 슬롯 조회<br/>target = value(n_out)<br/>(10,) 정규화 공간"]
    POST["postprocessor<br/>역정규화 + CPU 이동<br/>→ (10,) 물리 단위"]
    ARM["팔 어댑터 (P2)<br/>action[:7] → JTC 단일점<br/>time_from_start = τ − now"]
    GRIP["그리퍼 출력<br/>argmax(action[7:]) → 심볼<br/>변경 시에만 /gripper_cmds"]

    OBS --> PRE --> ACT --> ENS --> VAL --> POST
    POST --> ARM
    POST --> GRIP
```

### 5.2 타임 슬롯(slot) 인덱싱과 격자 검증

Isaac 카메라 프레임의 stamp는 sim 시계 $100\text{ ms}$ 격자 위에 놓여 있으나 **정확히 0초에서 시작하지 않는다**(실측 위상 `.083333333 s`, $60\text{ Hz}$ sim tick의 배수). 따라서 에피소드 첫 프레임의 stamp $t_{\text{ref}}$를 기준점으로 삼아 정수 타임 슬롯 번호 $n(t)$를 계산한다.

$$n(t) = \operatorname{round}\!\left(\frac{t - t_{\text{ref}}}{\text{step}}\right), \qquad \text{목표 슬롯} = n(t_i) + \delta_{\text{steps}} + j$$

여기서 $\text{step} = 0.1\text{ s}$이고, 본 프로젝트의 첫 스텝 오프셋 $\Delta = 0.1\text{ s}$([학습_샘플_사양.md](학습_샘플_사양.md) §4)이므로 $\delta_{\text{steps}} = \operatorname{round}(\Delta / \text{step}) = 1$이다. 즉, 프레임 $i$에서 예측한 chunk의 $j$번째 요소($j = 0, \dots, k - 1$)는 슬롯 $n(t_i) + 1 + j$에 들어간다.

**부동소수점 비교 및 격자 검증 규칙**:
- 실측 stamp에는 $1\text{--}2\text{ ns}$ 수준의 반올림 오차가 존재하므로(부록 A.1) `==` 비교 대신 반올림(`round`)을 사용한다.
- 정규화 잔차 $\left|\frac{t - t_{\text{ref}}}{\text{step}} - n\right|$가 허용 임계값($0.1$, 즉 $10\text{ ms}$)을 초과하면 격자가 깨진 것으로 판정하고 정책을 끈다(`OffGridError`). 이를 통해 sim 시계 이상이 조용히 섞이는 상황을 즉시 감지할 수 있다.
- **이 엄격 판정은 sim 시계(Isaac)에만 쓴다** — 노드 파라미터 `frame_grid` 가 `strict` 일 때다. 벽시계 카메라(펑션베이 · 실기)는 프레임이 격자에 오지 않는 것이 정상이라 `resample` 로 chunk 를 격자 칸에 보간해 넣는다(§7). 기본 `auto` 가 백엔드 프로파일의 `use_sim_time` 으로 고른다.

### 5.3 `TimestampEnsembler` 구현 참고 코드

아래 코드는 프로젝트의 Python 코딩 컨벤션(`CLAUDE.md`)을 따르는 참고 구현이다. `lerobot`의 `ACTTemporalEnsembler`와 동일한 가중 평균 의미(도착 순서 기준 $i = 0$이 가장 오래된 예측, 실제 누적된 가중치 합으로 정규화)를 유지한다.

```python
from __future__ import annotations

from typing import Optional

import math

import torch


class TimestampEnsembler:
    """목표 시점의 타임 슬롯 번호로 chunk 예측을 모아 도착 순서 가중 평균을 계산한다."""

    def __init__(self, coeff: float, chunk_len: int, step: float, delta: Optional[float] = None) -> None:
        self.coeff = coeff
        self.chunk_len = chunk_len
        self.step = step
        delta_sec = step if delta is None else delta
        self.delta_steps = round(delta_sec / step)
        if abs(delta_sec / step - self.delta_steps) > 1e-6:
            raise ValueError(f"delta ({delta_sec}) must be an integer multiple of step ({step})")
        self.reset()

    def reset(self) -> None:
        """에피소드 시작 시 기준 시점과 누적 버퍼를 초기화한다."""
        self.t_ref: Optional[float] = None
        self.last_slot: Optional[int] = None
        self._sum: dict[int, torch.Tensor] = {}   # 슬롯 번호 → 가중합 텐서 (action_dim,)
        self._wsum: dict[int, float] = {}         # 슬롯 번호 → 누적 가중치 합
        self._count: dict[int, int] = {}          # 슬롯 번호 → 도착한 예측 수 (다음 가중치 인덱스 i)

    def slot(self, t: float) -> int:
        """프레임 stamp를 격자 슬롯 번호로 변환한다."""
        if self.t_ref is None:
            self.t_ref = t
        x = (t - self.t_ref) / self.step
        n = round(x)
        if abs(x - n) > 0.1:
            raise ValueError(f"frame stamp {t:.9f} is off the {self.step}s grid")
        return n

    def slot_time(self, n: int) -> float:
        """슬롯 번호 n에 대응하는 물리 목표 timestamp를 반환한다."""
        if self.t_ref is None:
            raise RuntimeError("t_ref is not initialized yet")
        return self.t_ref + n * self.step

    def add(self, t_frame: float, chunk: torch.Tensor) -> int:
        """정규화 공간의 chunk (chunk_len, action_dim)를 목표 슬롯에 누적하고 프레임 슬롯 번호를 반환한다."""
        n0 = self.slot(t_frame)
        if self.last_slot is not None and n0 <= self.last_slot:
            raise ValueError(f"non-monotonic frame slot: {n0} <= {self.last_slot}")
        self.last_slot = n0

        for j in range(self.chunk_len):
            n = n0 + self.delta_steps + j
            i = self._count.get(n, 0)
            w = math.exp(-self.coeff * i)
            if n in self._sum:
                self._sum[n] = self._sum[n] + w * chunk[j]
            else:
                self._sum[n] = w * chunk[j]
            self._wsum[n] = self._wsum.get(n, 0.0) + w
            self._count[n] = i + 1
        return n0

    def value(self, n: int) -> Optional[torch.Tensor]:
        """슬롯 n의 가중 평균을 반환한다. 누적된 예측이 없으면 None을 반환한다."""
        if n not in self._sum:
            return None
        return self._sum[n] / self._wsum[n]

    def drop_before(self, n: int) -> None:
        """슬롯 n 미만의 과거 항목을 버퍼에서 제거한다."""
        for table in (self._sum, self._wsum, self._count):
            for key in [k for k in table if k < n]:
                del table[key]
```

> **구현 참고**: 위 코드는 가독성을 위해 `dict`를 사용했다. 실제 추론 노드에서는 에피소드가 길어지더라도 메모리 사용량을 상수로 유지하기 위해 슬롯 발행 후 `drop_before()`를 주기적으로 호출하거나, 고정 길이 링 버퍼(ring buffer)로 대체할 수 있다. 또한 프레임 누락 뒤의 슬롯은 기여 예측 수가 $k$보다 적을 뿐, 실제 모인 가중치 합 `_wsum[n]`으로 나누므로 가중 평균은 정확하게 유지된다.

> **예외 처리**: `add()`가 내는 `ValueError`는 두 종류이며 호출자가 다르게 다룬다. 예외를 콜백 밖으로 흘리면 노드가 죽고 launch 는 함께 죽지 않으므로 증상이 "팔이 멈췄다"뿐이다.
> - **슬롯이 되돌아감**(`non-monotonic frame slot`): 같은 프레임이 두 번 왔거나 순서가 뒤바뀐 것이면 그 프레임만 버리고 경고한다. 슬롯이 크게 되돌아가면 sim 시계가 되감긴 것(Isaac 프로세스 재시작)이므로 추론을 멈추고 비활성 상태로 돌린다 — `t_ref` 이전의 시점이 섞이면 모든 슬롯이 틀린다.
> - **격자 이탈**(`off the grid`): 이 백엔드에 격자 전제가 맞지 않는다는 뜻이다(§7). 추론을 멈추고 비활성 상태로 돌린다.

### 5.4 추론·역정규화·메모리 정리 호출 흐름

```python
batch = preprocessor(raw_obs)                    # 배치 차원 추가 · GPU 이동 · 입력 정규화
chunk = policy.predict_action_chunk(batch)[0]    # (20, 10), 정규화 공간 — 내장 앙상블러·큐 우회
n0 = ens.add(t_frame, chunk)

n_out = n0 + ens.delta_steps                     # 이 프레임이 마지막으로 기여한 슬롯 (j = 0)
target = ens.value(n_out)                        # (10,), 정규화 공간
action = postprocessor(target.unsqueeze(0))[0]   # (10,), CPU 텐서 — 팔 7 (rad) + 그리퍼 one-hot 3
ens.drop_before(n_out)                           # 발행 완료된 과거 슬롯 정리
```

- **`t_frame` 은 카메라 메시지의 `header.stamp` 다**: 수신 timestamp(`now`)를 쓰면 추론 지연만큼 모든 슬롯이 밀린다. 학습 샘플의 기준도 레코더 sidecar 의 프레임 stamp 였다. 노드는 `use_sim_time: true` 로 돌아 stamp 와 `now` 가 같은 시계다.
- **`select_action()`을 호출하지 않는다**: `temporal_ensemble_coeff`를 켜면 `lerobot` 앙상블러가, 끄면 행동 큐가 동작하며 둘 다 호출 횟수 기반이다. `predict_action_chunk()`는 `@torch.no_grad()`가 적용된 공개 메서드이므로 이를 직접 사용한다.
- **체크포인트 설정 유지**: 체크포인트의 `temporal_ensemble_coeff`는 `None` 그대로 둔다. 앙상블 계수 $m$은 우리 `TimestampEnsembler`의 생성자 인자로 관리한다.
- **역정규화 위치**: 평균은 정규화 공간에서 수행하고, 역정규화(`postprocessor`)는 실제 발행할 단일 스텝(`target`)에만 적용한다(§3.3에 따라 수학적으로 등가이며 연산량이 20배 적다).

### 5.5 그리퍼 출력 처리

행동 10차원(팔 관절 7차원 + 그리퍼 one-hot 3차원)을 **함께 가중 평균**한 뒤, 그리퍼 3차원(`action[7:10]`)에 `argmax`를 적용하여 심볼(`open`, `close`, `grasp` — 이 순서가 배치 계약)로 복원한다.

- **노이즈 억제 효과**: one-hot 벡터를 평균하면 각 원소가 해당 심볼에 투표한 가중 비율이 되므로, 단발성 예측 흔들림으로 그리퍼 심볼이 깜박이는 현상을 방지할 수 있다.
- **전환 지연 트레이드오프**: 20개 예측 중 과반이 바뀌어야 `argmax` 결과가 전환되므로, 정책이 일관되게 개폐 전환을 예측하더라도 실제 전환 시점이 최대 약 $1.0\text{ s}$ 지연될 수 있다.
- **중복 발행 금지**: `/gripper_cmds`는 **이전 스텝과 심볼이 달라졌을 때만** 발행한다. 매 스텝 동일 심볼을 재발행하면 `GripperActionNode`가 매번 기존 동작을 선점(preempt)한다([추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.2).
- **지연 대응(실험 항목)**: 그리퍼 전환 지연이 작업 성공률에 악영향을 미친다면 팔과 그리퍼의 앙상블을 분리한다(예: 그리퍼는 최근 몇 개 chunk만 평균하거나 $m < 0$ 적용). 이는 §6의 실험 항목으로 검증한다.

### 5.6 프레임 누락 시 슬롯 발행 트리거 선택

슬롯 $n$에 마지막으로 기여할 수 있는 프레임은 $n - 1$($j = 0$)이다. 정상 수신 시에는 **프레임 $n - 1$의 추론이 완료된 직후 슬롯 $n$의 값이 확정**되므로, 이를 목표 시점 $\tau = t_{n-1} + \Delta$로 어댑터(P2)에 전달한다. 어댑터는 `time_from_start = τ − now`인 단일점 `JointTrajectory`를 JTC로 발행한다([추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.1). 추론 지연 $d = \text{now} - t_{n-1}$가 $100\text{ ms}$ 미만이면 `time_from_start > 0`이 보장되며, **지연 예산 $100\text{ ms}$**가 바로 이 식에서 도출된다.

**문제는 프레임 $n$이 누락되었을 때이다.** 슬롯 $n + 1$에는 이전 프레임들이 쌓아 둔 예측이 이미 존재하지만, "프레임 콜백에서만 발행하는" 구조에서는 슬롯 $n + 1$을 꺼내 보낼 트리거가 없다. 그 결과 JTC는 슬롯 $n$ 목표에 도달한 뒤 다음 프레임이 올 때까지 정지하게 된다. 이를 해결하는 두 가지 방안은 다음과 같다.

```mermaid
sequenceDiagram
    participant Cam as 카메라 (t_n 누락)
    participant P1 as 추론 노드 (P1)
    participant JTC as panda_arm_controller

    rect rgb(235, 245, 255)
        Note over Cam,JTC: 해법 1: 격자 타이머 (100 ms sim 시계)
        Cam->>P1: 프레임 t_{n-1} 수신 → 앙상블러 누적
        P1->>JTC: [타이머] 슬롯 n 발행 (단일점)
        Note over Cam: 프레임 t_n 누락!
        P1->>JTC: [타이머] 슬롯 n+1 발행 (기존 누적 평균 사용, 멈춤 없음)
    end

    rect rgb(245, 240, 255)
        Note over Cam,JTC: 해법 2: 다점 궤적 (Multi-point JointTrajectory)
        Cam->>P1: 프레임 t_{n-1} 수신 → 슬롯 n ~ n+m 현재 평균 계산
        P1->>JTC: [콜백] 슬롯 n ~ n+m 다점 궤적 발행
        Note over Cam: 프레임 t_n 누락!
        Note over JTC: 이미 받은 궤적의 슬롯 n+1 구간을 그대로 이어서 추종
        Cam->>P1: 프레임 t_{n+1} 수신 → 새 다점 궤적으로 즉시 대체
    end
```

| 해법 | 동작 방식 | 장점 | 단점 / 고려 사항 |
|---|---|---|---|
| **격자 타이머** | `use_sim_time` 기반 $100\text{ ms}$ 타이머가 격자 위상에 맞춰 슬롯을 발행하고, 프레임 콜백은 앙상블러 누적만 수행 | [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.1의 단일점 발행 구조와 그대로 호환 | 타이머 발행 시점과 마지막 프레임 추론 완료 시점 사이의 경합(race condition) 처리 필요 |
| **다점 궤적** | 프레임 콜백마다 슬롯 $n + 1 \sim n + m$의 현재 평균을 다점 `JointTrajectory`로 발행(새 메시지가 이전 궤적을 대체) | 별도 타이머가 불필요하며 프레임 누락 구간을 JTC가 자연스럽게 이어감 | 누락이 길어질 경우 누적 예측 수가 적은 먼 슬롯의 값이 일시 실행될 수 있음(다음 프레임 도착 시 즉시 교체) |

**공통 안전 규칙** (어느 해법을 택하든 반드시 준수):
- **이미 지난 슬롯($\tau \le \text{now}$) 건너뛰기**: `time_from_start`를 $0$으로 잘라 발행하면 금지된 계단(step) 명령이 되므로([결정_기록.md](결정_기록.md) 26, [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §9 질문 6), 지난 슬롯은 건너뛴다.
- **빈 슬롯 처리**: 프레임 공백이 chunk 길이($2.0\text{ s}$)를 초과하여 `ens.value(n)`이 `None`을 반환하면 마지막 명령 자세를 유지하고 경고를 로깅한다(2026-12-01 실측 최대 공백은 $600\text{ ms}$로 빈 슬롯은 발생하지 않았다).

**권고는 다점 궤적이다.** 비교 기준선 (c) 도 chunk 의 앞 $n$ 스텝을 실행하는 동안에는 새 프레임 없이 명령을 내보내야 하므로, 이 기능은 누락 대비책이 아니라 어댑터(P2)의 기본 기능이다. 다점 궤적이면 (b) 는 슬롯 $n+1 \sim n+m$ 의 현재 평균을, (c) 는 chunk 의 앞 $n$ 스텝을 같은 경로로 보낸다. 상세와 실측 계획은 [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.1 「발행 트리거」 · §9 질문 7 에 있다.

두 해법 중 최종 선택은 [열린_결정.md](열린_결정.md) O-23의 하위 질문으로 결정한다.

### 5.7 에피소드(회차) 초기화

매 평가 에피소드 시작 시 **`ens.reset()`과 `policy.reset()`을 반드시 함께 호출**한다. 이전 에피소드의 슬롯이 남아 있으면 첫 명령이 직전 에피소드의 종료 자세 쪽으로 끌려가며, 기준 시점 `t_ref` 역시 에피소드마다 첫 프레임으로 새로 잡아야 한다.

---

## 6. 검증 및 실험 계획

모든 비교 실험은 **동일한 체크포인트**와 **동일한 평가 seed 집합(학습 수집 seed와 비중복)**으로 수행한다.

> **선행 조건**: **추론 지연 실측을 앙상블 비교 실험보다 가장 먼저 수행한다.** 지연 시간이 $100\text{ ms}$를 초과하면 (b)와 (c) 모두 슬롯을 건너뛰기 시작하여 비교 실험 결과 자체가 오염된다.

| 실험 항목 | 비교 대상 | 평가 지표 |
|---|---|---|
| **1. 추론 지연 (선행)** | Isaac Sim과 동일 GPU에서 동시 실행 실측 | 프레임 stamp ~ 명령 발행 지연 분포, 과거 슬롯 건너뜀 비율(§5.6) |
| **2. 앙상블 도입 이득** | (b) $m = 0.01$ vs (c) $n = 1, 5, 10, 20$ | 작업 성공률, 최대 관절 속도 · 저크(궤적 매끄러움), 에피소드 소요 시간 |
| **3. 가중 계수 민감도** | $m \in \{0,\; 0.01,\; 0.1,\; -0.1\}$ | 작업 성공률, 파지 및 내려놓기 직전 위치 오차 |
| **4. 그리퍼 전환 지연** | 10차원 통합 평균 vs 그리퍼 분리(최근 예측 위주) | 정책의 전환 예측 시점과 실제 `/gripper_cmds` 발행 시점의 차이 |

---

## 7. FunctionBay 단계 — 격자 밖 프레임 보간 (2026-12-17 구현)

FunctionBay 카메라는 벽시계 stamp이고 주기가 정확히 $10\text{ Hz}$가 아니다 — `MMR-Build_261214` `t1`에서 실측 $10.2\text{--}10.5\text{ Hz}$(학습 데이터 평균 $10.53\text{ Hz}$), 간격도 프레임마다 흔들린다(옛 빌드는 $9.54\text{--}9.60\text{ Hz}$). 그래서 §5.2의 엄격 판정이 **둘째 프레임에서** 실패했다(실측 잔차 $0.118$ 스텝, 활성 $0.5\text{ s}$ 만에 정지). 실기 카메라도 같다 — 지터가 없어도 주기가 $0.1\,\%$만 어긋나면 프레임당 $0.1\text{ ms}$씩 밀려 $10\text{ s}$ 뒤 $10\text{ ms}$ 한도를 넘는다.

**택한 방식은 아래 1번(고정 격자 + 선형 보간)이다.**

1. **고정 격자 + 선형 보간 (채택)**: 출력 격자(첫 프레임 기준 $100\text{ ms}$ 칸)는 그대로 두고, chunk 를 그 칸들에 보간해 넣는다.
2. **비격자 시간 근접도 가중 (미채택)**: 칸 없이 목표 시점 주변의 예측을 시간 거리로 가중한다 — 출력 · 어댑터 · 프레임 누락 처리(§5.6)가 모두 칸을 전제로 하므로 바꿀 것이 많다.

반올림으로 가장 가까운 칸에 넣는 방식도 쓰지 않았다. 예측을 최대 $50\text{ ms}$ 밀어 넣게 되고, 주기가 $10\text{ Hz}$가 아니면 프레임이 격자 위를 미끄러져 두 프레임이 한 칸에 겹치거나 칸을 건너뛴다. 학습 레이블은 원래 프레임 시각 기준 $\tau_j = t_i + \Delta + j \cdot \text{step}$에서 만든 것이라 격자에 묶여 있지 않으므로, 시간 기준 보간이 레이블의 정의와 맞는다.

**보간 규칙** (`planner.py`, `resample=True`): 프레임 $i$의 연속 격자 좌표를

$$x_i = \frac{t_i - t_{\text{ref}}}{\text{step}}$$

로 두면 chunk 의 $j$번째 점은 좌표 $x_i + \delta_{\text{steps}} + j$에 있다. 칸 $n$($\lceil x_i + \delta_{\text{steps}} \rceil \le n \le x_i + \delta_{\text{steps}} + k - 1$)마다 $u = n - x_i - \delta_{\text{steps}}$, $q = \lfloor u \rfloor$로

$$\hat a_n = (1 - (u - q))\, a_{i,q} + (u - q)\, a_{i,q+1}$$

을 그 칸에 넣는다. chunk 범위 밖의 칸은 채우지 않는다(외삽 없음). 그 뒤는 엄격 모드와 같다 — (b)는 칸마다 도착 순서 가중치 $\exp(-m \cdot i)$로 누적하고(§5.3), (c)는 앞 $n$칸을 채운 뒤 $\lceil x + \delta_{\text{steps}} \rceil$가 계획 끝에 닿으면 다시 추론한다. 프레임 좌표가 앞으로 가지 않으면 거부하는 것도 같다. 격자 위 프레임($x_i$가 정수)이면 $u$가 정수라 엄격 모드와 **같은 값**을 낸다(시험 `test_resample_matches_strict_on_grid`).

**모드 선택** — 노드 파라미터 `frame_grid`:

| 값 | 동작 |
|---|---|
| `auto` (기본) | 백엔드 프로파일이 `use_sim_time` 이면 `strict`, 아니면 `resample`. 기동 로그 `ready (… frame grid …)` 에 고른 값이 나온다 |
| `strict` | §5.2 — 격자 밖 프레임이면 정책을 끈다. Isaac 에서 벗어나면 고장이다 |
| `resample` | 위 보간 |

**한계**: 보간된 예측도 도착 순서로만 가중한다 — 그 칸에서 얼마나 떨어진 두 점으로 보간됐는지는 가중치에 넣지 않았다. 실기에서는 stamp가 노출 시각인지 수신 시각인지가 별도 문제다 — 학습 데이터와 배치가 같은 기준이어야 한다.

**실측** (2026-12-17, 펑션베이 `t1`, `peg_v2v3` 체크포인트): P3 통과(카메라 $10.38\text{ Hz}$ vs 학습 $10.53\text{ Hz}$), 정책이 $60\text{ s}$ 상한까지 멈추지 않았고 어댑터가 회당 약 600 건의 다점 궤적을 받아 팔이 명령을 $0.04\text{ rad}$ 이내로 따랐다.

FunctionBay에는 JTC가 없으므로 어댑터(P2)가 목표 열을 기억해 프로파일 `arm_command.publish_rate`($50\text{ Hz}$)로 선형 보간 자세를 직접 스트리밍하고 중력 보상을 더한다([추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.4 항목 6).

---

## 부록 A. 확인 근거

### A.1 Isaac 프레임 stamp 격자 실측 (2026-12-13)

대상: 2026-12-01 Isaac 블록 쌓기 트윈 수집 50개 에피소드의 `image_frames` (레코더 `RELIABLE` 구독, 설정 $10\text{ Hz}$).

| 측정 항목 | 실측 결과 |
|---|---|
| 총 프레임 수 | 14,425 |
| $100\text{ ms}$ 위상 (`stamp_nanosec % 10⁸`) | `83333333` (14,131건) · `83333331` (258건) · `83333332` (36건) — **단일 위상**에 반올림 오차 $1\text{--}2\text{ ns}$ |
| 프레임 간격 분포 ($100\text{ ms}$ 단위) | 1슬롯: 14,302 · 2슬롯: 33 · 3슬롯: 24 · 4슬롯: 8 · 5슬롯: 4 · 6슬롯: 4 — **전부 정수배** |
| $200\text{ ms}$ 이상 간격 (누락 발생) | 73 / 14,375 (**0.5%**) |
| 최대 프레임 간격 | $600\text{ ms}$ (6슬롯) |

> 참고: 해당 데이터셋은 작업 순서상 삭제 후 재수집 예정이며, 재수집 데이터에서도 아래 SQL로 동일하게 재검증한다.

```sql
SELECT stamp_nanosec % 100000000 AS phase, COUNT(*)
FROM image_frames
GROUP BY 1
ORDER BY 2 DESC;
```

### A.2 후처리기 동작 검증 (2026-12-13)

`rdfp-train` 40스텝 시험 체크포인트에서 `PolicyProcessorPipeline.from_pretrained(..., config_filename="policy_postprocessor.json")`을 로드하여 확인했다.

- 입력 `(1, 20, 10)` → 출력 `(1, 20, 10)` (chunk 전체에 적용되며 형상 유지). 단일 스텝 `(1, 10)` 도 형상이 유지되고, GPU 입력이 **CPU 텐서**로 나온다.
- 정규화 공간의 0 벡터 입력 시 팔 관절 7차원은 데이터 평균(`ready` 자세 부근)으로 복원되고, 그리퍼 `[1, 0, 0]`은 변경 없이 통과한다.
- 무작위 chunk 대상 "평균 후 역정규화"와 "역정규화 후 평균" 결과가 일치한다(`torch.allclose`, 허용 오차 `1e-5`).

### A.3 `TimestampEnsembler`와 `ACTTemporalEnsembler` 수치 대조 (2026-12-13)

§5.3의 `TimestampEnsembler`(이 문서의 코드 블록을 그대로 떼어 실행 — `delta` 인자 · 단조성 검사가 들어간 판)와 `lerobot`의 `ACTTemporalEnsembler`에 동일한 무작위 chunk($k = 20$, 10차원, $m = 0.01$)를 입력하여 대조했다.

| 시험 조건 | 대조 결과 |
|---|---|
| **누락 없음** (60프레임, stamp에 $1\text{--}2\text{ ns}$ 오차 부여) | 전 스텝에서 `lerobot` 결과와 일치(`allclose`, `1e-5`) — 동일한 가중 평균 의미 확인 |
| **프레임 1개 누락** (30프레임 중 5번 프레임 제거) | "5번 프레임 기여만 제외된" 오프라인 정답 평균과의 최대 오차: `TimestampEnsembler` **$1.2 \times 10^{-7}$** vs `lerobot` **$1.22$** (정규화 단위) — §3.4의 위상 불일치 수치 검증 |

### A.4 관련 소스 코드 위치

| 저장소 / 패키지 | 파일 및 위치 | 내용 |
|---|---|---|
| `lerobot==0.4.4` | `policies/act/modeling_act.py:100~122` | `select_action()` — 앙상블 활성화 시 `predict_action_chunk()` → `temporal_ensembler.update()`, 비활성 시 행동 큐 사용 |
| `lerobot==0.4.4` | `policies/act/modeling_act.py:165~253` | `ACTTemporalEnsembler` — $w_i = \exp(-m \cdot i)$, $i = 0$이 가장 오래된 예측, online 평균, 호출마다 0번 슬롯 소비 |
| `lerobot==0.4.4` | `policies/act/configuration_act.py:139` | `temporal_ensemble_coeff` 설정 시 `n_action_steps == 1` 강제 (`NotImplementedError`) |
| `lerobot==0.4.4` | `policies/act/processor_act.py:56~72` | 전처리기: `RenameObservations` → `AddBatchDimension` → `Device` → `Normalizer`, 후처리기: `UnnormalizerProcessorStep` → `DeviceProcessorStep(device="cpu")` |
| `rdfp` | `src/rdfp/rdfp/inference/planner.py` (`SlotGrid.position`, `SlotPlanner._resampled`, `make_planner(resample=…)`) · `act_inference_node.py` (`frame_grid`) | 격자 밖 프레임 보간(§7) |
| `rdfp-train` | `src/rdfp_train/dataset.py:298~325` | `lerobot_stats()` — 팔 통계 유지, 그리퍼 one-hot 3차원은 $\text{mean} = 0, \text{std} = 1$ 설정 |

---

## 부록 B. 관련 문서

- [추론기_배치_스택_구성.md](추론기_배치_스택_구성.md) §4.1 · §4.2 · §5.2 · §9 — 어댑터 `time_from_start`, 그리퍼 중복 발행 금지, 방식 선택, 열린 질문
- [열린_결정.md](열린_결정.md) O-23 — 앙상블 방식 및 누락 시 발행 트리거 결정
- [학습_샘플_사양.md](학습_샘플_사양.md) §6 — 배치 규약($\Delta$, 스텝 간격, $k$)
- [미구현_목록.md](미구현_목록.md) §6 — P1 · P2 · P3 구현 항목
- [결정_기록.md](결정_기록.md) 26 — 계단(step) 명령 금지
- [../backends/isaac/isaac_카메라_프레임_손실_조사.md](../backends/isaac/isaac_카메라_프레임_손실_조사.md) — 프레임 누락 원인 분석 및 `RELIABLE` 구독 전환
- ACT 원 논문: Zhao et al., *Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware* (2023), Algorithm 2
