# Isaac 카메라 프레임 손실 조사

> **종류** — 조사 기록 (2026-12-01 실측). 조치는 `rdfp_image_recorder` 에 반영됐다.
>
> **요약** — Isaac 카메라(10 Hz)로 수집한 영상에서 프레임의 약 37 % 가 빠져 실효 주기가 4.7~6.4 Hz 였다. 원인은 레코더가 0.9 MB 짜리 raw 이미지를 **BEST_EFFORT** 로 구독한 것이다. 손실은 같은 호스트의 FastDDS 공유 메모리 전송(세그먼트 0.5 MB)에서 일어났다(§3). 발행자 QoS 를 따라 RELIABLE 로 받게 하고 구독 큐를 늘린 뒤, 같은 조건의 수집에서 프레임을 100 % 받았다.

## 1. 증상

2026-11-28 에 Isaac 으로 수집해 적재한 45 에피소드를 LeRobot v3 형식으로 내보내려 했더니, 모든 에피소드가 영상 공백(`image_gap`) 검사에서 빠져 `nothing to export after quality checks` 로 멈췄다.

적재된 `image_frames` 의 timestamp 로 에피소드별 프레임 간격을 보면 다음과 같았다.

| 항목 | 값 |
|---|---|
| 프레임 간격 중앙값 | 모든 에피소드 100 ms (설정 10 Hz 와 같다) |
| 실효 주기 | 4.7 ~ 6.4 Hz — 프레임의 약 37 % 가 비어 있다 |
| 200 ms 넘는 공백 | 에피소드마다 16 ~ 42 번 |
| 최대 공백 | 700 ~ 1,700 ms |

오류나 경고는 어디에도 없었다. 레코더 로그도 모든 회차가 `frames_dropped=0` 이었다.

## 2. 원인을 좁힌 과정

1. **sim 시계와 Isaac 루프는 정상이었다.** 같은 회차의 `/joint_states` 83,000 여 건이 모두 16.7 ms(60 Hz) 간격이었고 최대 간격도 17 ms 였다. sim 시간이 멈추거나 건너뛴 것이 아니다.
2. **카메라 프레임은 설정대로 만들어졌다.** 프레임 간격 7,737 개가 전부 100 ms 의 정확한 배수(100 · 200 · 300 … 1,200 ms)였고 예외가 하나도 없었다. Isaac 의 카메라 그래프는 60 Hz 렌더 틱에서 `frameSkipCount=5` 로 6 틱마다 한 장을 내므로, 프레임은 100 ms 격자 위에서 만들어지고 그중 일부가 통째로 사라졌다는 뜻이다.
3. **레코더는 받은 프레임을 버리지 않았다.** `frames_dropped=0` 이므로 프레임은 레코더에 도착하기 전, 전송 단계에서 사라졌다.
4. **구독자 수 때문이 아니었다.** 수집 계층 없이 측정 스크립트 하나만 구독해도(레코더와 같은 QoS) 기대치의 16 % 만 받았다. 수집 중보다 오히려 나빴다.
5. **구독 QoS 로 확정했다.** 같은 카메라를 두 방식으로 30 초씩 받았다.

   | 구독 QoS | 받은 비율 | 200 ms 넘는 공백 | 최대 공백 |
   |---|---|---|---|
   | BEST_EFFORT (당시 레코더) | 16 % | 35 | 2,600 ms |
   | RELIABLE | 100 % (299/299) | 0 | 100 ms |

   발행자(Isaac `ROS2CameraHelper`)의 QoS 는 RELIABLE 이었다. Isaac 은 프레임을 하나도 빠뜨리지 않고 내고 있었다.

## 3. 원인

**확인된 원인** — 레코더(`rdfp_image_recorder`)가 카메라를 `qos_profile_sensor_data`, 즉 **BEST_EFFORT** 로 구독하고 있었다. 같은 발행자를 같은 시간에 받았을 때 BEST_EFFORT 는 16~20 %, RELIABLE 은 100 % 를 받았다(§2 · §5). 빠진 프레임은 손상 없이 통째로 없었고, 레코더에 도착하지 않았으므로 레코더는 이를 알 수 없다. 증상은 sidecar · `image_frames` 의 timestamp 간격이 100 ms 의 배수로 벌어지는 것뿐이다.

**손실이 일어난 전송 경로 (2026-12-02 실측)** — 같은 호스트에서 Isaac 과 구독자는 FastDDS **공유 메모리 전송**으로 통신한다(Isaac 프로세스가 `/dev/shm/fastrtps_*` 를 매핑하고, 측정 스크립트도 같다). 공유 메모리 세그먼트는 549,408 바이트(약 0.5 MB)로 이미지 한 장(0.9 MB)보다 작다. 전송 경로를 바꿔 가며 BEST_EFFORT 로 30 초씩 받고, 그동안 UDP 수신 버퍼 넘침 카운터(`/proc/net/snmp` 의 `RcvbufErrors`) 증가분을 쟀다.

| 전송 경로 (BEST_EFFORT) | 받은 비율 | `RcvbufErrors` 증가 |
|---|---|---|
| 기본 설정 — 공유 메모리 (실제 수집과 같은 경로) | 46 · 50 % | 0 · 21 |
| 공유 메모리를 끄고 UDP 만 | 40 % | 1,332 |
| (비교) RELIABLE, 기본 설정 | 100 % | 0 |

1. **실제 수집에서 프레임이 빠진 곳은 UDP 가 아니라 공유 메모리 경로다.** 기본 설정에서 절반을 잃는 동안 UDP 수신 버퍼 넘침은 거의 없었다. 처음에 세운 "UDP 조각 손실" 추정은 이 경로에는 맞지 않는다.
2. **UDP 로 강제해도 비슷하게 잃는다.** 이때는 수신 버퍼 넘침이 크게 늘어 UDP 조각 손실이 실제로 확인된다. 즉 이 크기의 이미지는 BEST_EFFORT 로는 어느 전송으로도 온전히 받지 못한다.
3. **공유 메모리 경로에서 정확히 무엇이 넘치는지는 확인하지 않았다.** 세그먼트(0.5 MB)가 샘플(0.9 MB)보다 작아 조각의 버퍼가 읽히기 전에 재사용되거나 수신 포트 큐가 넘치는 것이 유력하다. RELIABLE 은 빠진 조각을 다시 보내므로 어느 경우든 되찾는다.

펑션베이는 이 조사의 대상이 아니며 측정하지 않았다. 경로도 다르다 — Windows 시뮬레이터에서 WSL 의 `ros_tcp_endpoint` 까지는 DDS 가 아닌 TCP(ROS-TCP-Connector)이고, 그 뒤 WSL 안의 노드끼리(`ros_tcp_endpoint` → `fb_camera_restamp` → 레코더)만 DDS 다. 그 구간은 같은 커널이라 FastDDS 가 공유 메모리를 고를 것으로 보이나 확인하지 않았다. 압축 이미지(약 27 KB)는 세그먼트(0.5 MB)보다 훨씬 작아 영향이 작을 것으로 예상하지만, 펑션베이 녹화본의 프레임 간격으로 확인해야 한다. RELIABLE 의 재전송은 전송 수단보다 위인 RTPS 계층에서 동작하므로 공유 메모리든 UDP 든 전송 단계의 손실을 되찾는다. RELIABLE 로도 막지 못하는 것은 구독자의 KEEP_LAST 큐가 넘쳐 덮이는 손실이며, 이것은 §4 의 큐 깊이로 다룬다. 이 호스트의 `RcvbufErrors` 는 측정 전에 이미 26 만 건이 쌓여 있었으므로, UDP 로 큰 메시지를 주고받는 다른 경로가 있다면 수신 버퍼(`net.core.rmem_max`, 기본 208 KB)를 늘리는 것을 검토한다.

## 4. 조치

`rdfp_image_recorder` 에 파라미터 둘을 더했다. 상세는 [rdfp_image_recorder_node_guide.md](../../collect/rdfp_image_recorder_node_guide.md) §4 · §8 에 있다.

| 파라미터 | 기본값 | 내용 |
|---|---|---|
| `image_reliability` | `auto` | 발행자가 모두 RELIABLE 이면 RELIABLE, 하나라도 BEST_EFFORT 이거나 알 수 없으면 BEST_EFFORT 로 구독한다. `reliable` · `best_effort` 로 고정할 수 있다. 고른 값은 기동 로그와 metadata 의 `qos_reliability` 에 남는다 |
| `image_queue_depth` | `50` | 구독 큐 깊이(KEEP_LAST). 10 Hz 에서 5 초 분량, 640×480 RGB 로 약 45 MB 다 |

두 값을 이렇게 정한 이유는 다음과 같다.

1. **RELIABLE 로 일괄 고정하지 않는다.** BEST_EFFORT 로 발행하는 카메라 노드(`camera_node` · `rdfp_camera_node`)에 RELIABLE 로 구독하면 QoS 가 맞지 않아 연결 자체가 되지 않고, 오류 없이 0 프레임이 된다. 그래서 발행자를 따른다.
2. **RELIABLE 이어도 큐가 짧으면 빠진다.** 구독은 KEEP_LAST 라 레코더 콜백이 큐 길이만큼 밀리면 오래된 프레임이 덮인다. 큐가 5(0.5 초)였을 때, 시스템 부하가 겹친 회차(Isaac · VS Code · 브라우저 동시 사용, load average 11)에서 수신률이 77 ~ 96 % 로 떨어졌다.

## 5. 검증

**같은 에피소드를 두 레코더로 동시에 녹화** (headless Isaac, 약 30 초)

| 레코더 | 구독 | 담긴 프레임 | 최대 공백 |
|---|---|---|---|
| 새 기본값(`auto`) | RELIABLE | 392 / 392 (100 %) | 100 ms |
| 예전 방식 | BEST_EFFORT | 74 / 374 (20 %) | 1,900 ms |

**수정한 레코더로 실제 수집** (2026-12-01, 50 에피소드)

- 47 건은 프레임 100 %, 최대 공백 100 ms 다. 수정 전 11-28 회차의 평균 수신률은 63 % 였다.
- 나머지 3 건(48 · 49 · 50번)은 96 · 78 · 77 % 다. 큐를 늘리기 전, 부하가 겹친 시점에 녹화됐다. 이 결과로 `image_queue_depth` 를 50 으로 올렸다.

큐를 50 으로 늘린 뒤 부하를 일부러 건 상태에서의 수신률은 아직 재지 않았다.

## 6. 남은 것과 운영 지침

- **이미 적재된 11-28 데이터 45 건은 되살릴 수 없다.** 빠진 프레임이 기록되지 않았으므로 LeRobot 형식이 필요하면 다시 수집한다. npz 형식은 이 검사가 없어 내보낼 수 있으나, 샘플이 실효 5.5 Hz 안팎에 1 초 안팎의 공백을 포함한다.
- **수집 중에는 영상 재생 같은 무거운 작업을 피한다.** 큐가 5 초를 버티지만 그 이상 밀리면 다시 빠진다.
- **수집 후 수신률을 확인한다.** 적재 뒤 에피소드별 프레임 간격을 보거나, 레코더 metadata 의 `qos_reliability` 가 `reliable` 인지 본다. 간격이 100 ms 의 배수로 벌어져 있으면 이 문제다.
- 뷰어(`image_viewer_node` · `rdfp_image_viewer`)도 같은 손실로 화면이 초당 2~5 장으로 끊기고 1~2 초씩 멈췄다(녹화와는 무관하다). 2026-12-02 부터 뷰어도 발행자를 따른다 — 파라미터는 레코더와 같은 `image_reliability`(기본 `auto`)이고 큐 깊이 `image_queue_depth` 는 **1** 이다(화면은 최신 한 장이면 된다). 발행자가 나타날 때까지 0.5 초마다 확인한 뒤 구독한다. 판정 함수는 두 노드가 함께 쓰도록 제어 계층 `robot_control.camera.qos` 에 둔다(뷰어가 제어 계층이라 상위 계층 `rdfp` 를 import 할 수 없다).

## 7. 조사 중에 만난 별개의 문제 — 절전 복귀 뒤 CUDA 고장

실측하려고 Isaac 을 headless 로 띄웠을 때 카메라 토픽이 나오지 않고 로그에 `CUDA error 999: cudaErrorUnknown` 이 쉬지 않고 쌓였다(6 분에 230 MB 이상). 카메라 프레임 손실과는 무관하다.

- 절전(suspend)에서 복귀한 뒤 `nvidia_uvm` 모듈이 깨진 것이었다. 학습 venv 의 torch 도 CUDA 를 잡지 못했고 `nvidia-smi` 는 정상으로 보였다.
- `sudo rmmod nvidia_uvm && sudo modprobe nvidia_uvm` 으로 복구했다. 절차는 [isaac_bringup_runbook.md](isaac_bringup_runbook.md) §6 "카메라 토픽이 안 뜬다" 에 있다.

## 8. 관련 문서

- [rdfp_image_recorder_node_guide.md](../../collect/rdfp_image_recorder_node_guide.md) — 레코더 파라미터 · metadata · §8 구독 QoS
- [isaac_bringup_runbook.md](isaac_bringup_runbook.md) — Isaac 실행 절차와 함정(§6)
- [LeRobot_형식_데이터셋_만들기.md](../../learning/LeRobot_형식_데이터셋_만들기.md) — `image_gap` 품질 검사(§4.6)
