# RdfpImageRecorderNode — Programmer's Guide

세션 제어 토픽(`/session`)에 따라 ROS2 이미지 토픽을 타임스탬프 기반으로 MP4
녹화하는 노드 사용 가이드.

- 실행 파일(CLI): `ros2 run rdfp rdfp_image_recorder`
- Python 클래스: `RdfpImageRecorderNode`
- ROS2 노드 이름: `rdfp_image_recorder_node`

---

## 목차

1. [개요](#1-개요)
2. [사전 요구사항](#2-사전-요구사항)
3. [Quick Start](#3-quick-start)
4. [파라미터](#4-파라미터)
5. [녹화 제어 흐름](#5-녹화-제어-흐름)
6. [타임스탬프 기반 녹화 경계](#6-타임스탬프-기반-녹화-경계)
7. [출력 파일](#7-출력-파일)
8. [토픽 연결](#8-토픽-연결)
9. [에러 처리](#9-에러-처리)
10. [실전 예제](#10-실전-예제)
11. [트러블슈팅](#11-트러블슈팅)
12. [관련 문서](#12-관련-문서)

---

## 1. 개요

`RdfpImageRecorderNode`는 `SessionControlNode` 가 발행하는 세션 토픽
(`rdfp_msgs/msg/SessionCommand`, 기본 `/session`) 의 상태 변경
(`IN_EPISODE` / `IN_SESSION`) 에 따라 이미지 스트림을 MP4 파일로 녹화한다.

**`ImageRecorderNode` 와의 차이:**

| 항목 | `ImageRecorderNode` | `RdfpImageRecorderNode` |
|---|---|---|
| 녹화 제어 | 서비스 호출 (`~/start_session`, `~/stop_session`) | 세션 토픽 구독 (자동) |
| 녹화 경계 | 메시지 도착 순서 | **타임스탬프 기반** |
| 프레임 버퍼링 | 없음 | `pending_image_queue` |
| 필수 파라미터 | `resolution` (optional), `fps` (기본 10) | `output_dir`, `resolution` |

**핵심 특징:**
- 메시지 `header.stamp` 을 기준으로 녹화 경계를 판정하여 도착 순서 차이를 보상
- `pending_image_queue` (DropOldest) 로 start/stop 경계 근처 프레임을 정확히 처리
- `FFMpegMp4Recorder` 를 녹화 엔진으로 재사용
- 세션 퍼블리셔와 호환되는 `TRANSIENT_LOCAL` QoS 로 late-join 시 직전 상태 즉시 수신
- 녹화 1회마다 **MP4 + sidecar(jsonl) + metadata(json)** 3개 파일 생성 — mp4
  프레임과 sidecar 라인은 1:1 매치되어 프레임별 `header.stamp` 복원이 가능
  (자세한 스키마는 [출력 파일](#7-출력-파일) 참조)

---

## 2. 사전 요구사항

```bash
# ffmpeg 설치
sudo apt install ffmpeg

# rdfp_msgs + rdfp 빌드
colcon build --packages-select rdfp_msgs robot_control robot_twin rdfp
source install/setup.bash
```

`SessionControlNode` 가 실행 중이어야 세션 토픽(`/session`) 이 발행된다.
[`ros2 launch rdfp rdfp_collect.launch.py`](../../src/rdfp/launch/rdfp_collect.launch.py)
로 session_control + viewer + **이 레코더**를 한 번에 띄울 수도 있다
(아래 [실전 예제](#10-실전-예제) 참조).

> ⚠️ **그 launch 의 레코더는 이 노드 하나다.** 이름이 비슷한 `image_recorder_node`
> (서비스 구동)는 2026-09-13 부터 launch 로 뜨지 않는다 — `ros2 run` 으로 띄운다.

---

## 3. Quick Start

```bash
# 터미널 1: 세션 제어 노드
ros2 run rdfp session_control_node

# 터미널 2: 카메라 노드
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=0 -p fps:=30 -p resolution:=640x480

# 터미널 3: 레코더 노드
# 이미지 토픽은 **`image_topic` 파라미터**다 (remap 이 아니다 — 아래 §8 참조).
# session 토픽은 기본이 /session 이므로 별도 지정 불필요.
ros2 run rdfp rdfp_image_recorder --ros-args \
  -p image_topic:=/camera_node/image_raw \
  -p output_dir:=/data/rdfp/recordings \
  -p fps:=30 \
  -p resolution:=640x480

# 터미널 4: 녹화 제어 (SessionControlNode 서비스 호출로 상태 전이)
ros2 service call /session_control/start_session std_srvs/srv/Trigger
ros2 service call /session_control/start_episode std_srvs/srv/Trigger
# ... 녹화 진행 ...
ros2 service call /session_control/stop_episode std_srvs/srv/Trigger
ros2 service call /session_control/stop_session std_srvs/srv/Trigger

# 결과 확인
ls /data/rdfp/recordings/*.mp4
```

`start_episode` → 녹화 시작, `stop_episode` → 녹화 종료. 레코더 자체에는
별도 서비스 호출이 없고, 세션 토픽 구독으로 자동 제어된다.

---

## 4. 파라미터

### 필수 파라미터

| 파라미터 | 타입 | 설명 |
|----------|------|------|
| `output_dir` | string | MP4 저장 디렉터리. 없으면 자동 생성 |
| `resolution` | string | `"WIDTHxHEIGHT"` 형식 (예: `"640x480"`) |

### 선택 파라미터

| 파라미터 | 기본값 | 설명 |
|----------|--------|------|
| `image_topic` | `camera/image_raw` | 입력 이미지 토픽. **상대 이름이다** — 네임스페이스를 태우려면 상대로 두어야 한다. `sensor_msgs/Image` 와 `sensor_msgs/CompressedImage` 를 모두 받는다 (§8) |
| `input_format` | `rawvideo` | ffmpeg 에 **무엇을 넘길 것인가**. `mjpeg` 이면 JPEG 바이트를 디코드 없이 그대로 넘긴다 (§8) |
| `fps` | `10` | 녹화 프레임 레이트 (CFR). **입력 이미지 스트림의 실제 frame rate 와 일치시켜야 한다** — 불일치 시 재생 속도 왜곡 또는 프레임 drop |
| `file_prefix` | `"session"` | 파일명 접두사. **`/session` 과 무관하다** — 한 디렉터리에 카메라 여러 대를 녹화할 때 파일을 가른다. 경로 구분자·`.`·`..`·빈 문자열은 **기동 시 거부**한다 (`output_dir` 를 벗어나 쓰는 것을 막는다) |
| `pixel_format` | `"bgr8"` | `bgr8`/`rgb8`/`mono8` |
| `encoder_mode` | `"auto"` | `auto`/`cpu`/`gpu` |
| `queue_size` | `120` | FFMpegMp4Recorder 내부 프레임 큐 크기 |
| `pending_queue_length` | `60` | 타임스탬프 경계 보상 큐 크기 (프레임 수) |
| `stop_drain_timeout_sec` | `2.0` | 정지 메시지 뒤 **창 안 프레임을 기다리는 상한**(벽시계 초). 정지 stamp 이후 프레임이 오면 그 전에 닫는다. `0` 이면 정지 메시지에서 바로 닫는다(옛 동작) — §6 |
| `image_reliability` | `auto` | 이미지 구독의 reliability. `auto` 는 발행자를 따른다 — 발행자가 모두 RELIABLE 이면 RELIABLE, 아니면 BEST_EFFORT. `reliable` · `best_effort` 로 고정할 수 있다 (§8) |
| `image_queue_depth` | `50` | 이미지 구독 큐 깊이(KEEP_LAST). 콜백이 이 길이만큼 밀리면 RELIABLE 이어도 오래된 프레임이 덮인다 — 10 Hz 에서 50 은 5초 분량이다 (§8) |
| `lossless` | `false` | 받은 이미지를 **추가 손실 없이** 담는다 — raw 는 `libx264rgb -qp 0`(RGB 무손실), `mjpeg` 는 JPEG 바이트 그대로(`-c:v copy`). 켜면 `bitrate` 와 하드웨어 인코더 선택은 쓰이지 않는다. `rdfp_collect` 는 `image_pipeline.yaml` 의 값(`true`)을 넘긴다 — [영상_무손실_보관.md](영상_무손실_보관.md) |
| `bitrate` | `"4M"` | ffmpeg `-b:v`. `lossless` 가 꺼져 있을 때만 쓴다 |
| `gop_size` | `0` | `0`이면 `fps*2` 적용. `mjpeg` 무손실에서는 쓰지 않는다 |
| `preset` | `"medium"` | libx264 preset |
| `preferred_hw_codec` | `""` | 빈 문자열이면 자동 probe |
| `ffmpeg_binary` | `"ffmpeg"` | ffmpeg 실행 파일 경로 |
| `vaapi_device` | `"/dev/dri/renderD128"` | VAAPI 디바이스 경로 |

> ⚠ `fps` 기본값(10)은 보수적인 값이다. 카메라가 30fps 로 발행한다면 반드시
> `-p fps:=30` 으로 맞춰야 한다. CFR 기반이므로 불일치 시 저장된 영상 재생
> 속도가 실시간과 어긋난다.

> 출력 파일명 규칙과 sidecar·metadata 스키마는 아래 [출력 파일](#7-출력-파일)
> 섹션에서 종합적으로 설명한다.

---

## 5. 녹화 제어 흐름

```mermaid
sequenceDiagram
    autonumber
    participant SC as SessionControlNode
    participant Rec as RdfpImageRecorder

    SC->>Rec: state = "IN_SESSION"<br/>(start_session)
    Note right of Rec: 무시 — 세션 시작만으로는 녹화하지 않는다

    SC->>Rec: state = "IN_EPISODE"<br/>(start_episode)
    Rec->>Rec: recorder.start() → 녹화 시작
    Note right of Rec: 이미지 프레임을 recorder.write()

    SC->>Rec: state = "IN_SESSION"<br/>(stop_episode)
    Rec->>Rec: 큐 flush → 정리 대기 → recorder.stop() → MP4 저장

    loop start_episode ↔ stop_episode 반복 가능
        SC->>Rec: IN_EPISODE ↔ IN_SESSION
        Rec->>Rec: 에피소드마다 새 MP4 파일 생성
    end

    SC->>Rec: state = "IDLE"<br/>(stop_session)
    Rec->>Rec: 녹화 중이면 stop 처리 (큐 flush 포함)
```

- `IN_EPISODE` → 녹화 시작
- `IN_SESSION` **또는 `IDLE`** → 녹화 종료 (녹화 중일 때만)
- 에피소드를 반복하면 매번 새 MP4 파일이 생성됨

> ⚠️ **`IDLE` 도 정지다 — 이것을 놓치면 에피소드가 통째로 사라진다.**
> 에피소드 도중 `stop_session` 을 부르면 노드는 `IN_SESSION`, `IDLE` 을 연달아
> 발행하는데, 이 노드처럼 **depth 1** 로 구독하면 앞의 것이 뒤의 것에 덮여 `IDLE` 만
> 도착한다 (실측 2026-09-06 — depth 10 이면 둘 다 온다).
> `IN_SESSION` 만 정지로 보면 그 경로에서 녹화가 끝나지 않아 큐에 쌓인 프레임이
> flush 되지 않고, MP4 가 미완결로 남고, `metadata.json` 도 안 써진다.
> 실측(2026-09-06): 6초 에피소드가 sidecar 한 줄만 남기고 유실됐다.

---

## 6. 타임스탬프 기반 녹화 경계

### 문제

네트워크 지연으로 `start_episode` 메시지가 도착하기 전에 이미 `start_ts` 이후의
이미지가 도착할 수 있다. `stop_episode`도 마찬가지.

### 해결: `pending_image_queue`

이미지가 도착하면 즉시 녹화하지 않고 큐에 버퍼링한다:

1. **큐 삽입**: 모든 이미지는 `pending_image_queue`에 먼저 들어감
2. **overflow 처리**: 큐가 가득 차면 가장 오래된 프레임(victim)이 밀려남
   - 녹화 중: `frame_ts >= start_ts`이면 recorder에 전달, 아니면 drop
   - 비녹화 중: `frame_ts < stop_ts`이면 recorder에 전달, 아니면 drop
3. **start 도착 시**: 큐에서 `frame_ts < start_ts`인 프레임 제거
4. **stop 도착 시**: 큐에서 `frame_ts < stop_ts`인 프레임을 recorder에 전달하고 **정리 상태**로 들어간다 — 파일은 아직 닫지 않는다
5. **정리 중**: `frame_ts < stop_ts` 인 프레임이 오면 바로 기록한다. `frame_ts >= stop_ts` 인 프레임이 오면(앞 프레임은 다 왔다는 증거다), `stop_drain_timeout_sec`(벽시계, 기본 2 초)이 지나면, 또는 다음 에피소드가 시작되면 그때 `recorder.stop()` 으로 닫는다. 큐에 이미 정지 이후 프레임이 있으면 바로 닫는다

> ⚠️ **정지 메시지 순간에 닫으면 에피소드 끝이 잘린다 (2026-12-15).** 정지는 `/session`
> 메시지가 처리되는 순간 오는데, 그때 이미 찍혔지만 아직 처리되지 않은 프레임이 있다 —
> 큰 raw 이미지(0.9 MB)가 구독 큐에 밀린 사이 작은 세션 메시지가 먼저 처리된다. 바로 닫던
> 때는 그것이 `late frame after stop` 으로 버려져, Isaac 500 에피소드에서 전면 40 · 손목 13 개가
> 끝 0.2~0.9 초를 잃었고 손목만 더 잘린 10 개가 export 에서 `extra_camera_unpaired` 로 빠졌다.
> 정리 중에 받은 프레임 수는 metadata `drained_after_stop` 과 종료 로그에 남는다.

### `pending_queue_length` 튜닝

| 값 | 효과 |
|---|---|
| 작음 (예: 10) | 메모리 절약, 경계 정밀도 낮음 (프레임 누락/초과 가능) |
| 기본값 (60) | 30fps에서 2초 버퍼, 일반적인 네트워크 지연 보상 |
| 큼 (예: 120) | 경계 정밀도 높음, 메모리 사용 증가 |

경계 정밀도 손실 시 WARNING 로그가 출력된다.

---

## 7. 출력 파일

녹화 1 회(`IN_EPISODE` → `IN_SESSION`)마다 다음 **3 개 파일**이 생성된다.
`start_ts` 는 `_build_output_path()` 가 녹화 시작 시점에 생성한
`YYYYMMDD-HHMMSS.SSS` 타임스탬프 문자열이다 (예: `20260416-153012.456`).

```
<output_dir>/
├── <file_prefix>_<start_ts>.mp4      ← 영상
├── <file_prefix>_<start_ts>.jsonl    ← frame-level sidecar
└── <file_prefix>_<start_ts>_metadata.json   ← recording metadata
```

**`<start_ts>` 는 에피소드 시작 timestamp이다 — 파일은 에피소드마다 하나씩 생긴다.**
한 세션 안에서 `start_episode` ↔ `stop_episode` 가 반복되므로 세션 하나가 여러
파일을 남긴다.

> **`file_prefix` 는 `/session` 과 무관하다.** 이름이 `session_prefix` 였다가 바뀐
> 이유가 이것이다 — 세션은 시스템에 하나인데(규약 §2.5) 이 값은 파일을 여럿으로
> 가르는 용도라 뜻이 정반대로 읽혔다. **실제 쓸모는 한 디렉터리에 카메라 여러 대를
> 녹화하는 것**이다 (`wrist` / `overhead` 처럼).

> **세 파일이 모두 `<start_ts>` 를 공유한다 — 에피소드마다 한 벌이다** (2026-09-18).
> 그 전에는 `_metadata.json` 만 `<start_ts>` 가 없어 **매 `stop` 시 덮어쓰여졌고**
> 마지막 에피소드의 것만 남았다. 적재가 mp4 하나하나를 그 에피소드 행에 붙여야 하므로
> (좌표 공간 문서 권고 12), 앞 에피소드의 metadata 가 사라지면 그 영상은 **어느
> 에피소드 것인지 알 수 없다.**

### MP4 파일

`FFMpegMp4Recorder` 가 쓴 영상. `lossless: true` 면 raw 입력은 RGB 무손실(`libx264rgb`), JPEG 입력은 받은 JPEG 그대로(`mjpeg`)이고, `lossless: false` 면 H.264 손실 압축이다([영상_무손실_보관.md](영상_무손실_보관.md)). CFR(Constant Frame Rate) 기반이므로 `fps` 파라미터가 실제 입력 frame rate 와 일치해야 한다.

### Sidecar 파일 (`.jsonl`)

매 프레임이 recorder 에 성공적으로 기록될 때마다 한 줄씩 append 되는
JSON Lines 파일. mp4 의 N번째 프레임과 sidecar 의 N번째 라인이 1:1 매치된다.

**스키마 (한 줄)**
```json
{"frame_index": 0, "stamp": {"sec": 1713340800, "nanosec": 123456789}}
```

| 필드 | 타입 | 설명 |
|------|------|------|
| `frame_index` | int | 0부터 시작하는 순번. mp4 프레임 인덱스와 동일 |
| `stamp.sec` | int | `header.stamp.sec` (ROS 원본) |
| `stamp.nanosec` | int | `header.stamp.nanosec` (ROS 원본) |

`recorder.write()` 가 실패한 프레임은 sidecar 에도 기록되지 않으므로
1:1 매치 불변식이 유지된다.

### Recording metadata 파일 (`.json`)

녹화 종료(`_handle_stop`) 시 1 회 생성되는 요약 JSON.

**스키마**
```json
{
  "episode_key": {"sec": 1713340800, "nanosec": 0},
  "mp4": "session_20260918-225901.200.mp4",
  "sidecar": "session_20260918-225901.200.jsonl",
  "topic": "camera/image_raw",
  "codec": "libx264",
  "lossless": false,
  "fps": 10,
  "input_format": "rawvideo",
  "resolution": "640x480",
  "width": 640,
  "height": 480,
  "encoding": "bgr8",
  "pixel_format": "bgr8",
  "frame_id": "camera_color_optical_frame",
  "is_bigendian": false,
  "nframe": 450,
  "start_ts": {"sec": 1713340800, "nanosec": 123456789},
  "end_ts":   {"sec": 1713340844, "nanosec": 987654321},
  "drained_after_stop": 0
}
```

| 필드 | 타입 | 출처 | 설명 |
|------|------|------|------|
| `episode_key` | object | `/session` IN_EPISODE 의 `header.stamp` | **적재가 에피소드를 이 값으로 식별한다**(`sessions` 의 UNIQUE 키). ⚠️ **파일 이름의 `<start_ts>` 와 다르다** — 이름은 벽시계, 이 값은 스택 시계다. `use_sim_time` 스택에서는 둘이 아예 무관하다 |
| `mp4` · `sidecar` | string | — | 같은 묶음의 파일 이름. 적재가 이름 규칙을 다시 조립하지 않게 한다 |
| `topic` | string | 파라미터 (`image_topic`) | `image_streams` 가 topic_id 를 붙이는 근거 |
| `codec` | string | ffmpeg 이 **실제로 고른** 값 | 요청값이 아니다 — 하드웨어 인코더가 없으면 `libx264` 로 떨어진다. 무손실이면 raw 는 `libx264rgb`(흑백 `libx264`), `mjpeg` 는 `mjpeg` 다 |
| `lossless` | bool | 파라미터 | 받은 이미지를 추가 손실 없이 담았는가. 이 키가 없으면 이 기능 이전의 손실 녹화본이다 |
| `fps` | int | 파라미터 | 컨테이너 fps. 프레임 stamp 간격과 달라도 된다 |
| `input_format` | string | 파라미터 | `rawvideo` / `mjpeg`. 우리가 디코드했는지가 갈린다 |
| `resolution` | string | 파라미터 | `"WIDTHxHEIGHT"` |
| `width` · `height` | int | 파라미터 | 문자열을 다시 쪼개지 않게 숫자로도 둔다 |
| `encoding` | string | `pixel_format`, mjpeg 이면 **압축 형식** | `bgr8`/`rgb8`/`jpeg` 등 |
| `pixel_format` | string | 파라미터 | ffmpeg 에 넘긴 픽셀 포맷. `encoding` 과 갈릴 수 있다 |
| `frame_id` | string | 첫 유효 이미지의 `header.frame_id` | TF 좌표계 이름 |
| `qos_reliability` | string | 이미지를 구독한 reliability | `reliable` / `best_effort`. `best_effort` 면 큰 프레임이 빠졌을 수 있다 |
| `is_bigendian` | bool | 첫 유효 이미지의 `is_bigendian` | 8-bit encoding 에서는 거의 항상 `false` |
| `nframe` | int | 실제 기록된 프레임 수 | sidecar 라인 수와 동일 |
| `start_ts` | object | **첫 프레임** stamp | `{sec, nanosec}`. **에피소드 시작이 아니다** — 그것은 `episode_key` 다. 프레임 0 개면 생략 |
| `end_ts` | object | 마지막 프레임 stamp | `{sec, nanosec}`. 프레임 0 개면 생략 |
| `drained_after_stop` | int | 정지 뒤 정리 중에 기록한 프레임 수 | 정지 메시지보다 늦게 처리된 창 안 프레임 — 정리 대기가 없었다면 버려졌다. 커지면 이미지 콜백이 밀리고 있다. 이 키가 없으면 2026-12-15 이전 녹화본이다 |

### 원본 메시지 복원 가능 범위

| 항목 | 복원 가능? | 출처 |
|------|-----------|------|
| `header.stamp` | ✅ | sidecar `stamp` |
| `header.frame_id` | ✅ | metadata `frame_id` |
| `width`, `height` | ✅ | metadata `resolution` |
| `encoding` | ✅ | metadata `encoding` |
| `is_bigendian` | ✅ | metadata `is_bigendian` |
| `step` | ⚠️ | `width × channels` 로 재계산 (원본 padding 유실) |
| `data` (픽셀) | ✅ / ⚠️ | `lossless: true` 면 raw 는 비트 단위로 같은 픽셀, `mjpeg` 는 받은 JPEG 바이트 그대로다. `lossless: false` 면 손실 압축이라 시각적으로 거의 같지만 비트 단위로는 다르다 |

---

## 8. 토픽 연결

### 구독 토픽

| 토픽 | 타입 | QoS | 연결 방법 |
|------|------|-----|-----------|
| `image_topic` (기본 `camera/image_raw`) | `sensor_msgs/Image` **또는** `sensor_msgs/CompressedImage` | KEEP_LAST(`image_queue_depth`, 기본 50) · VOLATILE, reliability 는 `image_reliability`(기본: 발행자를 따른다) | **`-p image_topic:=/<topic>`** — remap 이 아니다 |
| `session` | `rdfp_msgs/SessionCommand` | `TRANSIENT_LOCAL / RELIABLE / KEEP_LAST(1)` | 기본 `/session` (remap 필요 시 `-r session:=/<topic>`) |

### 이미지 구독의 reliability 는 발행자를 따른다

`image_reliability: auto`(기본)면 구독을 걸 때 발행자의 QoS 를 보고 정한다. 발행자가 모두 RELIABLE 이면 RELIABLE 로, 하나라도 BEST_EFFORT 이거나 알 수 없으면 BEST_EFFORT 로 받는다. 고른 값은 기동 로그(`reliability=reliable (auto; publishers: reliable)`)와 metadata 의 `qos_reliability` 에 남는다.

- **큰 raw 이미지를 BEST_EFFORT 로 받으면 프레임이 통째로 사라진다.** 640×480 RGB 한 장(0.9 MB)은 같은 호스트의 FastDDS 공유 메모리 세그먼트(약 0.5 MB)보다 커서, BEST_EFFORT 로는 전송 중 빠지는 조각을 되찾지 못한다. UDP 로 강제해도 수신 버퍼 넘침으로 비슷하게 잃는다(실측). Isaac 카메라(RELIABLE 발행, 10 Hz)를 같은 30초 동안 두 레코더로 받았을 때 BEST_EFFORT 는 20 %(최대 공백 1.9 초), RELIABLE 은 100 %(공백 없음)를 담았다. 버려진 프레임은 레코더에 도착하지 않으므로 `frames_dropped` 는 0 이고, 증상은 sidecar 의 timestamp 간격이 100 ms 의 배수로 벌어지는 것뿐이다.
- **RELIABLE 이어도 큐가 짧으면 빠진다.** 구독 큐는 KEEP_LAST 라, 레코더 콜백이 큐 길이만큼 밀리면 RELIABLE 에서도 오래된 프레임이 덮여 사라진다. 큐가 5(10 Hz 에서 0.5초)였을 때 시스템 부하가 겹친 회차에서 수신률이 77 % 까지 떨어졌다(최대 공백 0.6초). 그래서 기본 깊이를 50(5초 분량, 640×480 RGB 로 약 45 MB)으로 둔다. 수집 중에는 영상 재생 같은 무거운 작업을 피한다.
- 조사 경위와 실측 전체: [isaac_카메라_프레임_손실_조사.md](../backends/isaac/isaac_카메라_프레임_손실_조사.md).
- **RELIABLE 로 일괄 고정하지 않는 이유** — BEST_EFFORT 로 발행하는 카메라(`camera_node` · `rdfp_camera_node`)에 RELIABLE 로 구독하면 QoS 가 맞지 않아 연결 자체가 되지 않는다. 오류 없이 0 프레임이 된다.

### 이미지 타입은 발행자가 정한다

노드는 `image_topic` 의 **발행자를 조회해** `Image` 인지 `CompressedImage` 인지 알아낸
뒤 그 타입으로 구독한다. 발행자가 아직 없으면 0.5 초마다 다시 보고, 10 초가 지나도
없으면 경고를 낸다 — 레코더가 카메라보다 먼저 뜨는 것은 정상이므로 한 번 보고
포기하지 않는다.

> ⚠️ **두 타입을 같은 이름으로 함께 구독할 수는 없다.** RMW 가 두 번째 구독을
> 거부하는데, 그때 rclpy 가 내놓는 말은 *"invalid allocator"* 라 원인을 가리키지
> 않는다 (진짜 메시지는 *"existing topic name … with incompatible type"* 이다).
> 그래서 타입을 먼저 알아내고 하나만 건다.

**`image` remap 은 더 이상 듣지 않는다.** 구독 이름을 노드가 파라미터로 갖기 때문이며,
remap 으로 되돌리면 노드는 기본 토픽을 보고 **조용히 0 프레임**을 담는다.

### `input_format` — 디코드할 것인가, 그대로 넘길 것인가

| 받은 메시지 | `input_format` | 처리 |
|---|---|---|
| `Image` | `rawvideo` | ndarray 그대로 |
| `CompressedImage` | `rawvideo` | **내부에서 디코드** (`cv2.imdecode`) 후 ndarray |
| `CompressedImage` | `mjpeg` | 디코드 없이 JPEG 바이트를 ffmpeg 으로 |
| `Image` | `mjpeg` | **거부** (경고) — raw 를 JPEG 으로 넘길 수 없다 |

압축 토픽에서는 **`mjpeg` 가 기본 선택지다** — 디코드 비용이 없고 결과 파일도 작다.
`rawvideo` 로 디코드하는 것은 픽셀이 필요한 경로(해상도 검증 등)를 압축 토픽에서도
그대로 쓰고 싶을 때다.

> ⚠️ **`cv2.imdecode` 는 BGR 로 푼다.** `pixel_format: rgb8` 이면 노드가 뒤집어 주지만,
> 직접 다루는 코드에서 그대로 넘기면 오류 없이 **색이 뒤바뀐 영상**이 나온다.

`session` 토픽 QoS 는 `SessionControlNode` 발행 QoS 와 동일하게 내부 고정되어
있어, 퍼블리셔가 먼저 기동되고 레코더가 나중에 떠도 직전 상태를 즉시 수신한다.

### 서비스

이 노드는 서비스를 제공하지 않는다. 녹화 제어는 세션 토픽 구독으로 자동 수행된다.

---

## 9. 에러 처리

| 상황 | 동작 |
|------|------|
| 필수 파라미터 누락 | `[FATAL]` → 노드 종료 |
| GPU 인코더 미사용 가능 (`encoder_mode=gpu`) | `[FATAL]` → 노드 종료 |
| `output_dir` 생성 실패 | `[FATAL]` → 노드 종료 |
| encoding/해상도 불일치 이미지 | WARNING (5초 throttle) + drop |
| `recorder.write()` 예외 | WARNING + drop (sidecar 에도 미기록 → 1:1 매치 유지) |
| `recorder.start()`/`stop()` 예외 | ERROR 로그 |
| 정지 뒤 정리 중에 온 창 안 프레임 | 기록 (`drained_after_stop` 로 센다) |
| 파일을 닫은 뒤 온 창 안 프레임 | WARNING(누적 개수, 5초 throttle) + drop |
| 큐 overflow 경계 정밀도 손실 | WARNING |
| sidecar open/write 실패 | ERROR/WARNING 로그 (녹화는 계속 진행, metadata 만 비기록) |
| metadata 작성 실패 | ERROR 로그 (mp4/sidecar 는 정상 유지) |
| SIGINT/SIGTERM | 큐 flush → `recorder.stop()` → sidecar close + metadata 작성 → `recorder.shutdown()` |

---

## 10. 실전 예제

### 기본 사용

```bash
ros2 run rdfp rdfp_image_recorder --ros-args \
  -r image:=/camera_node/image_raw \
  -p output_dir:=/data/rdfp/recordings \
  -p fps:=30 \
  -p resolution:=640x480
```

### GPU 인코딩

```bash
ros2 run rdfp rdfp_image_recorder --ros-args \
  -r image:=/camera_node/image_raw \
  -p output_dir:=/data/rdfp/recordings \
  -p fps:=30 \
  -p resolution:=1920x1080 \
  -p encoder_mode:=auto \
  -p bitrate:=8M
```

### 통합 Launch (`rdfp_collect.launch.py`)

session_control + `rdfp_image_viewer_node` + **이 레코더**를 한 번에 띄우는
[rdfp_collect.launch.py](../../src/rdfp/launch/rdfp_collect.launch.py) 사용.
`RdfpImageRecorderNode` 가 이 launch 의 **유일한 레코더**다. `enable_image_recorder`
로 켜고 끈다.

**카메라는 띄우지 않는다** — 이미 떠 있는 로봇 스택(`panda_*`)이나 시뮬레이터가
발행하는 이미지를 받는다.

```bash
# 기본 구성 — 세션 토픽 기반으로 자동 녹화
ros2 launch rdfp rdfp_collect.launch.py

# 녹화 안 하고 뷰어만
ros2 launch rdfp rdfp_collect.launch.py enable_image_recorder:=false

# 출력 디렉터리 변경 + fps 맞추기 (카메라 fps 와 반드시 일치)
ros2 launch rdfp rdfp_collect.launch.py \
  image_recorder_output_dir:=/data/recordings \
  image_recorder_fps:=30 \
  camera_resolution:=1280x720

# 백엔드 하나로 카메라 토픽·형식까지 맞춘다 (압축이면 자동으로 mjpeg)
ros2 launch rdfp rdfp_collect.launch.py backend:=panda_functionbay
```

launch 인자:

| 인자 | 기본값 | 설명 |
|------|--------|------|
| `enable_image_recorder` | `true` | 레코더 기동 여부 |
| `image_recorder_fps` | `10` | 레코더 `fps` 파라미터 — 카메라 fps 와 일치시켜야 한다 |
| `image_recorder_output_dir` | `/data/rdfp/recordings` | MP4 / sidecar / metadata 저장 경로 |

> resolution 은 `camera_resolution` 인자를 레코더에 그대로 넘겨 카메라/
> 레코더 해상도 불일치로 인한 프레임 drop 을 방지한다. 이미지 토픽은
> `camera_image_topic` (기본 `/camera/image_raw`) 으로 remap 된다.

### 직접 Launch 파일 작성

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rdfp',
            executable='session_control_node',
            name='session_control',
        ),
        Node(
            package='rdfp',
            executable='camera_node',
            parameters=[{
                'camera_id': '0',
                'fps': 30.0,
                'resolution': '640x480',
            }],
            remappings=[('image', '/camera_node/image_raw')],
        ),
        Node(
            package='rdfp',
            executable='rdfp_image_recorder',
            parameters=[{
                'output_dir': '/data/rdfp/recordings',
                'fps': 30,                 # 카메라 fps 와 반드시 일치
                'resolution': '640x480',
                'encoder_mode': 'auto',
                'pending_queue_length': 60,
                # **remap 이 아니라 파라미터다** — 노드가 발행자의 타입을 보고
                # 구독을 걸므로 구독 이름을 자기가 갖는다.
                'image_topic': '/camera_node/image_raw',
            }],
            # session 토픽은 기본이 /session 이므로 remap 불필요
        ),
    ])
```

---

## 11. 트러블슈팅

### 1. 녹화가 시작되지 않음

**확인:**
```bash
# 세션 토픽이 발행되는지 확인 (TRANSIENT_LOCAL QoS)
ros2 topic echo /session --qos-durability transient_local --qos-reliability reliable

# 세션 토픽 publisher / subscriber 엔드포인트 확인
ros2 topic info /session -v

# 이미지 토픽이 발행되는지 확인
ros2 topic hz /camera_node/image_raw
```

- `start_episode` 가 호출되었는지 확인 (세션 토픽에 `IN_EPISODE` 상태가 나타나야 함)
- 이미지 토픽 remap 이 올바르게 설정되었는지 확인
- 세션 토픽은 기본이 `/session` — 다른 이름을 쓴다면 레코더에 remap 필요

### 2. 0프레임 MP4

**원인**: 이미지 토픽의 encoding/해상도가 파라미터와 불일치.

```bash
# 실제 이미지 정보 확인
ros2 topic echo /camera_node/image_raw --field encoding --once
ros2 topic echo /camera_node/image_raw --field width --once
ros2 topic echo /camera_node/image_raw --field height --once
```

`pixel_format`, `resolution` 파라미터가 실제 값과 정확히 일치해야 한다.

### 3. 프레임 드롭

`FFMpegMp4Recorder` 내부 큐(`queue_size`)가 가득 차면 오래된 프레임을 버린다.

**해결:**
- `encoder_mode:=auto`로 GPU 인코더 사용
- `queue_size` 증가
- `preset:=fast` 또는 `ultrafast`

### 4. 경계 정밀도 문제

`pending_queue_length`가 짧으면 start/stop 경계 근처 프레임이 누락되거나 초과될 수 있다.

```
[WARN] late frame after stop: frame_ts < stop_ts, dropping (dropped N since the last stop)
```

이 경고는 **파일을 닫은 뒤** 창 안 프레임이 왔다는 뜻이다. 정리 대기(§6)가 있으므로
`stop_drain_timeout_sec` 을 넘겨 밀린 경우다 — 이미지 콜백이 그만큼 밀리고 있다.

**해결:** 이미지 콜백이 밀리는 원인(부하 · `queue_size`)을 먼저 보고, 필요하면
`stop_drain_timeout_sec` 을 늘린다. 시작 쪽 경계는 `pending_queue_length`(기본 60)가 보상한다.

### 5. `start received but already recording, ignoring`

`TRANSIENT_LOCAL` QoS로 인해 세션 토픽의 직전 상태가 구독 시점에 즉시
전달되어 발생할 수 있다. 정상 동작이며 무시해도 안전하다.

---

## 12. 관련 문서

- [ImageRecorderNode Guide](image_recorder_node_guide.md) — 서비스 기반 레코더 (세션 비의존)
- [FFMpegMp4Recorder Guide](ffmpeg_mp4_recorder_guide.md) — 녹화 엔진 상세
- [SessionControlNode Guide](session_control_guide.md) — 세션 제어 노드
- [CameraNode Guide](../control/camera_nodes_guide.md) — 이미지 토픽 발행자
- [RdfpImageViewerNode Guide](session_camera_nodes_guide.md) — 세션 상태 오버레이 뷰어
- [rdfp_collect.launch.py](../../src/rdfp/launch/rdfp_collect.launch.py) — session_control + viewer + **이 레코더** 통합 launch (`enable_image_recorder` 로 켜고 끈다)
