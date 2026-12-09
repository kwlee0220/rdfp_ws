# 카메라 노드 가이드 — `camera_node` · `image_capture_node` · `image_viewer_node`

`robot_control` 의 카메라 노드 둘과 이미지 뷰어를 다룬다. 카메라 노드 둘의 하드웨어 추상화는 [`OpenCvCamera`](opencv_camera_guide.md) 하나다(§C 뷰어는 토픽을 받아 창에 띄운다). **세션에 맞춰 켜고 끄는 노드는 여기 없다** — `rdfp_camera_node` · `rdfp_image_viewer_node` 는 수집 계층이라 [../collect/session_camera_nodes_guide.md](../collect/session_camera_nodes_guide.md) 가 갖는다.

---

## 목차

- [0. 어느 노드를 쓸까](#0-어느-노드를-쓸까)
- [A. `camera_node` — raw `Image` + `CameraInfo` + 상태 토픽](#a-camera_node--raw-image--camerainfo--상태-토픽)
  - [A.1 개요](#a1-개요)
  - [A.2 사전 요구사항](#a2-사전-요구사항)
  - [A.3 Quick Start](#a3-quick-start)
  - [A.4 파라미터](#a4-파라미터)
  - [A.5 `camera_id` 입력 형태](#a5-camera_id-입력-형태)
  - [A.6 토픽 연결](#a6-토픽-연결)
  - [A.7 이미지 발행 모드](#a7-이미지-발행-모드)
  - [A.8 동작 흐름](#a8-동작-흐름)
  - [A.9 에러 처리](#a9-에러-처리)
  - [A.10 실전 예제](#a10-실전-예제)
  - [A.11 트러블슈팅](#a11-트러블슈팅)
- [B. `image_capture_node` — JPEG `CompressedImage` 전용](#b-image_capture_node--jpeg-compressedimage-전용)
  - [B.1 개요](#b1-개요)
  - [B.2 Quick Start](#b2-quick-start)
  - [B.3 파라미터](#b3-파라미터)
  - [B.4 토픽](#b4-토픽)
  - [B.5 동작 흐름](#b5-동작-흐름)
  - [B.6 재연결 동작](#b6-재연결-동작)
  - [B.7 에러 처리](#b7-에러-처리)
  - [B.8 트러블슈팅](#b8-트러블슈팅)
- [C. `image_viewer_node` — 이미지 토픽 미리보기](#c-image_viewer_node--이미지-토픽-미리보기)
  - [C.1 개요](#c1-개요)
  - [C.2 사전 요구사항](#c2-사전-요구사항)
  - [C.3 Quick Start](#c3-quick-start)
  - [C.4 파라미터](#c4-파라미터)
  - [C.5 토픽 연결](#c5-토픽-연결)
  - [C.6 동작 흐름](#c6-동작-흐름)
  - [C.7 에러 처리](#c7-에러-처리)
  - [C.8 실전 예제](#c8-실전-예제)
  - [C.9 개발자 확장](#c9-개발자-확장)
  - [C.10 트러블슈팅](#c10-트러블슈팅)
- [관련 문서](#관련-문서)

---

## 0. 어느 노드를 쓸까

카메라 노드가 **셋**이다. 이름이 비슷해 고르기 어려우므로 여기서 먼저 가른다.

| | `camera_node` (§A) | `image_capture_node` (§B) | [`rdfp_camera_node`](../collect/session_camera_nodes_guide.md) |
|---|---|---|---|
| 패키지 | `robot_control` | `robot_control` | **`rdfp`** |
| 세션에 맞춰 켜고 끄는가 | ❌ 항상 발행 | ❌ 항상 발행 | ✅ `IN_SESSION` 에 열고 `IN_EPISODE` 에 발행 |
| 내보내는 것 | raw `Image` (+ 선택적 JPEG) | **JPEG `CompressedImage` 전용** | raw `Image` |
| 끊기면 누가 복구하나 | **supervisor** (`exit 1` → `respawn`) | 자체 (`ReconnectingCamera`) | 자체 (`reconnect_interval_sec`) |

**고르는 법은 세 질문이다.**

1. **세션에 맞춰 켜고 꺼야 하는가** → `rdfp_camera_node`. 수집 계층 전용이고, 에피소드 밖에서는 이미지가 나가지 않으므로 rosbag 이 깨끗하다.
2. **JPEG 만 필요한가** (대역폭이 문제이거나 저장이 목적) → `image_capture_node`.
3. 그 밖 — 제어 스택의 일반 카메라 입력, 뷰어 확인, 단독 시험 → `camera_node`.

발행된 이미지 토픽을 **창에 띄워 확인**만 할 때는 카메라 노드가 아니라 구독자인 `image_viewer_node`(§C)를 쓴다.

> **`ros2 run` 의 패키지를 틀리기 쉽다.** `rdfp_camera_node` 만 `rdfp` 소속이고 나머지 둘은 `robot_control` 이다. 반대로 부르면 실행 파일을 못 찾는다.

시뮬레이터가 압축(JPEG)으로 발행할 때 뷰어·레코더를 어떻게 잇는지는 [compressed_image_pipeline_design.md](compressed_image_pipeline_design.md) 가 갖는다.

## A. `camera_node` — raw `Image` + `CameraInfo` + 상태 토픽

OpenCV `VideoCapture` 로 카메라·비디오 스트림·파일을 열어 `sensor_msgs/Image` (또는 `CompressedImage`) 와 `CameraInfo`, 상태 토픽을 함께 발행하는 ROS2 노드 사용 가이드.

### A.1 개요

`CameraNode` 는 OpenCV `VideoCapture` 로 영상 소스를 열어, 지정한 FPS 에 맞춰 프레임을 읽고 ROS2 토픽으로 발행한다. USB / 내장 카메라, RTSP·HTTP 스트림, 비디오 파일까지 동일 인터페이스로 다룬다.

**세션도 재연결도 얹지 않은 것이 이 노드의 성격이다.** 노드가 살아 있는 동안 계속 발행하고, 끊기면 `exit 1` 로 끝내 supervisor 에 재기동을 맡긴다. 다른 성격이 필요하면 카메라 노드가 더 있다 — 선택 표는 [README](README.md) 에 있다.

**핵심 특징:**
- 정수 인덱스·비디오 파일·RTSP/HTTP URL 을 단일 파라미터(`camera_id`) 로 수용
- 요청 `fps` / `resolution` 이 카메라 미지원 시 가장 가까운 값으로 자동 조정, **실제 값** 을 `CameraInfo` 및 타이머 주기에 반영
- 연결 끊김 감지 시 `status` 토픽에 `DISCONNECTED` → `ERROR` 후 프로세스 종료(`exit 1`) — 외부 supervisor(launch `Restart`, systemd) 재기동에 위임
- `sensor_msgs/Image` 또는 `sensor_msgs/CompressedImage`(JPEG) 발행 선택 가능
- `status` 토픽은 `TRANSIENT_LOCAL` 이라 late-join 구독자도 마지막 상태 즉시 수신

---

### A.2 사전 요구사항

```bash
# cv_bridge + OpenCV
sudo apt install ros-humble-cv-bridge python3-opencv

# (선택) compress_image=true 사용 시
sudo apt install libturbojpeg
pip install PyTurboJPEG

# 빌드
colcon build --packages-select robot_control
source install/setup.bash
```

`camera_id` 가 정수 디바이스 인덱스인 경우 `/dev/video*` 에 접근 가능한 사용자 권한이 필요하다 (일반적으로 `video` 그룹).

---

### A.3 Quick Start

```bash
# USB 웹캠(/dev/video0) 을 30fps 640x480 로 기본 토픽(/camera_node/image_raw) 에 발행
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=0 \
  -p fps:=30 \
  -p resolution:=640x480

# 다른 터미널에서 확인 (노드 이름이 camera_node 이므로 private 토픽은 /camera_node/* 로 resolve)
ros2 topic hz /camera_node/image_raw              # 실제 발행 rate
ros2 topic echo /camera_node/camera_status        # CONNECTED / DISCONNECTED 상태
ros2 run rqt_image_view rqt_image_view /camera_node/image_raw

# 외부 토픽명으로 remap 하려면 (예: /camera/image_raw)
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=0 \
  -r ~/image_raw:=/camera/image_raw
```

---

### A.4 파라미터

#### 필수 파라미터

없음. 토픽 이름은 파라미터가 아니라 ROS2 **remap** 으로 지정한다.

#### 선택 파라미터

| 파라미터 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `camera_id` | `int` \| `string` | `'0'` | 디바이스 인덱스 또는 영상 소스 문자열. 아래 §`camera_id` 입력 형태 참조 |
| `fps` | `float` | (없음) | 목표 FPS. 미지정 시 카메라 기본값. 미지원 시 가장 가까운 값으로 조정 |
| `resolution` | `string` | (없음) | `"WIDTHxHEIGHT"` 형식. 미지정 시 카메라 기본 해상도 |
| `frame_id` | `string` | `"camera_link"` | `Image` / `CameraInfo` 의 `header.frame_id` 값 |
| `encoding` | `string` | `"bgr8"` | 비압축 모드의 `sensor_msgs/Image.encoding` (`bgr8`/`rgb8`/`mono8`) |
| `compress_image` | `bool` | `false` | `true` 이면 JPEG 압축 `CompressedImage` 로 발행 (`PyTurboJPEG` 필요) |
| `use_sim_time` | `bool` | `false` | ROS2 표준 sim time 플래그 |

> 💡 요청한 `fps` / `resolution` 과 실제 설정값이 다르면 WARNING 로그가 출력되며 **실제 값** 이 반영된다. 다른 노드(예: 레코더)에서 동일한 값을 쓸 때는 `ros2 topic hz` 로 실제 값을 먼저 확인한다.

---

### A.5 `camera_id` 입력 형태

정수 인덱스 또는 문자열을 받으며, 형태에 따라 OpenCV 백엔드가 자동 결정된다.

| 형태 | 예 | 비고 |
|---|---|---|
| 정수 인덱스 | `-p camera_id:=0` | `/dev/video0`. `'0'` 같은 숫자 문자열도 자동 int 변환 |
| 비디오 파일 | `-p camera_id:=/home/user/samples/sample.mp4` | 파일 끝에서 **처음으로 되감아 계속 재생** |
| RTSP/HTTP URL | `-p camera_id:=rtsp://user:pass@192.168.1.10:554/stream` | 자격증명은 로그에 `user:***@host` 로 마스킹 |

---

### A.6 토픽 연결

#### 발행 토픽

토픽은 모두 **private namespace(`~/`)** 로 선언되어 있어 노드 이름이 자동으로 prepend 된다. 기본 노드 이름 `camera_node` 기준 resolve 결과는 아래 "기본 경로" 열에 표기한다.

| 토픽(선언) | 기본 경로 | 타입 | QoS | 용도 |
|---|---|---|---|---|
| `~/image_raw` | `/camera_node/image_raw` | `sensor_msgs/Image` | sensor (BEST_EFFORT, VOLATILE, depth=1) | 비압축 프레임 이미지 |
| `~/image_compressed` | `/camera_node/image_compressed` | `sensor_msgs/CompressedImage` | sensor | `compress_image:=true` 시 JPEG 프레임 |
| `~/camera_info` | `/camera_node/camera_info` | `sensor_msgs/CameraInfo` | sensor | 해상도·기본 K/P 매트릭스 |
| `~/camera_status` | `/camera_node/camera_status` | `std_msgs/String` | reliable (RELIABLE, TRANSIENT_LOCAL, depth=1) | `CONNECTED` / `DISCONNECTED` / `ERROR` |

#### CameraInfo 내용

본 노드는 **캘리브레이션을 수행하지 않는다.** 기본 CameraInfo 는 다음과 같이 채워진다:

- `width`, `height`: 실제 카메라 해상도
- `distortion_model = "plumb_bob"`, `d = [0,0,0,0,0]` (왜곡 없음)
- `k`: `fx = fy = max(W, H)`, `cx = W/2`, `cy = H/2`
- `r`: 단위 행렬, `p`: `k` 확장형

정확한 내/외부 파라미터가 필요하면 `camera_calibration` 으로 캘리브레이션한 뒤 별도 `camera_info_manager` 기반 퍼블리셔를 사용하거나 본 노드를 포크해 확장한다.

#### `status` 토픽 활용

```bash
ros2 topic echo /camera_node/camera_status
```

| 값 | 발행 시점 |
|---|---|
| `CONNECTED` | 카메라를 성공적으로 열어 타이머를 시작했을 때 |
| `DISCONNECTED` | 프레임 읽기 실패로 연결 상실 판정 시 |
| `ERROR` | 복구 불가 에러로 노드가 종료되기 직전 |

`TRANSIENT_LOCAL` durability 이므로 구독자가 **나중에 붙어도 마지막 상태** 를 즉시 받는다.

---

### A.7 이미지 발행 모드

#### Raw (기본)

```bash
ros2 run robot_control camera_node --ros-args \
  -p encoding:=bgr8
# → /camera_node/image_raw 에 발행 (remap 필요 시 -r ~/image_raw:=<new>)
```

- `sensor_msgs/Image` 로 발행
- `encoding` 값이 `cv_bridge.cv2_to_imgmsg()` 에 그대로 전달됨
- 원본 데이터량이 크므로(1080p@30fps ≈ 180 MB/s) 같은 호스트 내 소비 권장

#### JPEG 압축

```bash
ros2 run robot_control camera_node --ros-args \
  -p compress_image:=true
# → /camera_node/image_compressed 에 발행 (remap 필요 시 -r ~/image_compressed:=<new>)
```

- `sensor_msgs/CompressedImage` 로 발행 (`format='jpeg'`)
- 네트워크 배포 / 녹화 대상에 적합
- **전제**: `libturbojpeg` + `PyTurboJPEG`
- JPEG 압축은 항상 `BGR` 픽셀 포맷을 가정 (OpenCV 기본과 일치)

---

### A.8 동작 흐름

```mermaid
sequenceDiagram
    autonumber
    participant Cam as OpenCvCamera
    participant Node as CameraNode
    participant Topic as ROS2 Topics

    Note over Node: 파라미터 검증<br/>(frame_id / encoding 필수)
    Node->>Cam: open()
    Cam-->>Node: 실제 fps / 해상도
    Node->>Topic: status = "CONNECTED"<br/>/camera_node/camera_status
    Note over Node: 타이머 시작 (1/fps 주기)

    loop 매 tick
        Node->>Cam: read()
        alt 프레임 획득
            Cam-->>Node: frame
            Node->>Topic: Image — cv_bridge → imgmsg<br/>/camera_node/image_raw
            Node->>Topic: CameraInfo<br/>/camera_node/camera_info
        else read() 실패 · is_opened = true
            Cam-->>Node: None
            Node->>Node: WARNING 만 남기고 다음 tick
        else read() 실패 · is_opened = false
            Cam-->>Node: None
            Node->>Topic: status = "DISCONNECTED"
            Node->>Topic: status = "ERROR"
            Node->>Node: sys.exit(1) — supervisor 재시작에 위임
        end
    end

    Note over Node: 사용자 Ctrl-C
    Node->>Cam: release() — _cleanup()
```

- **기동 순서**: 파라미터 검증 → 카메라 open → 실제 fps 조회 → 퍼블리셔 3종 생성 → `CONNECTED` 발행 → 타이머 시작
- **프레임 드롭 허용**: `is_opened == True` 이면 단일 빈 프레임은 WARNING 만 남기고 다음 tick 으로 넘어감
- **자동 재연결 없음**: `DISCONNECTED` 판정 시 `sys.exit(1)` — 재시작은 외부 supervisor 담당

---

### A.9 에러 처리

| 상황 | 동작 |
|---|---|
| `frame_id` / `encoding` 이 빈 문자열 | `RuntimeError` → 기동 실패 |
| `OpenCvCamera.open()` 실패 | `RuntimeError` → 기동 실패 + 진단 로그 |
| `compress_image=true` 인데 `PyTurboJPEG` 미설치 | `RuntimeError` → 기동 실패 |
| 요청 fps/해상도 ≠ 실제값 | WARNING + **실제값** 사용 |
| 단일 빈 프레임(`is_opened=True`) | WARNING + 다음 tick 진행 |
| 프레임 읽기 실패(`is_opened=False`) | ERROR + `status=DISCONNECTED` → `ERROR` → `sys.exit(1)` |
| 파일 소스 EOF | INFO + **되감아 계속** (끊김이 아니다) |
| SIGINT/SIGTERM | `_cleanup()` → 카메라 release + 타이머 취소 |

---

### A.10 실전 예제

#### 기본 USB 카메라

```bash
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=0 \
  -p fps:=30 \
  -p resolution:=640x480 \
  -p frame_id:=camera_link
# 기본 발행 경로: /camera_node/image_raw
```

#### RTSP 스트림 + JPEG 압축

```bash
ros2 run robot_control camera_node --ros-args \
  -p camera_id:='rtsp://user:pass@192.168.1.10:554/stream' \
  -p compress_image:=true \
  -p frame_id:=ipcam_link \
  -r ~/image_compressed:=/ipcam/image_compressed
```

#### 비디오 파일 재생 (일회성)

```bash
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=/home/$USER/samples/sample.mp4 \
  -p fps:=30 \
  -p frame_id:=video_link \
  -r ~/image_raw:=/video/image
```

**파일 끝은 연결 끊김이 아니다 — 처음으로 되감아 계속 재생한다.** OpenCV 는 EOF 에서도 `isOpened()` 를 참으로 두므로, 되감지 않으면 노드가 살아 있는 채 아무것도 못 내고 초당 fps 회의 경고만 남긴다. 증상이 "카메라가 조용하다"뿐이라 원인이 안 보여서 되감기를 넣었다 (`OpenCvCamera._rewind_if_file_ended`). 한 프레임도 못 읽은 소스는 되감지 않으며 (깨진 파일에서 무한 반복이 된다), 장치·RTSP 는 프레임 수가 0 이라 대상이 아니다.

#### 명시적 `camera_info` 토픽 지정

```bash
ros2 run robot_control camera_node --ros-args \
  -r ~/camera_info:=/calibration/camera_info
```

#### Launch 파일

재사용 가능한 헬퍼가 준비되어 있다.

```python
# my_launch.py
from launch import LaunchDescription
from robot_control.launch_helpers.camera import declare_camera_arguments, create_camera_node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        *declare_camera_arguments(),
        create_camera_node(),
    ])
```

직접 `Node` 로 구성하는 경우:

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='robot_control',
            executable='camera_node',
            parameters=[{
                'camera_id': 0,
                'fps': 30.0,
                'resolution': '1280x720',
                'frame_id': 'camera_link',
                'compress_image': False,
            }],
            remappings=[
                ('~/image_raw', '/camera/image_raw'),
                ('~/camera_info', '/camera/camera_info'),
                ('~/camera_status', '/camera/camera_status'),
            ],
            # 연결 끊김 → sys.exit(1) 이후 자동 재시작이 필요하면:
            # respawn=True, respawn_delay=2.0,
        ),
    ])
```

---

### A.11 트러블슈팅

#### A.1 `Failed to open camera`

원인이 다양하므로 기동 로그의 후속 INFO 진단 줄을 참고한다.

- **정수 index**: 장치 미연결, 다른 프로세스 점유, 번호 오류

  ```bash
  v4l2-ctl --list-devices
  fuser /dev/video0
  ```

- **URI 스트림**: 네트워크·자격증명·스트림 가용성 점검

  ```bash
  ffprobe rtsp://...    # ffmpeg 으로 먼저 연결 테스트
  ```

- **파일 경로**: 존재 여부 / 읽기 권한 / OpenCV 의 해당 코덱 지원 여부

#### A.2 `compress_image=true requires PyTurboJPEG`

```bash
sudo apt install libturbojpeg
pip install PyTurboJPEG
```

두 가지 모두 필요하다.

#### A.3 `Requested resolution ... differs from actual resolution`

카메라가 요청 해상도를 미지원한다. 지원 해상도를 확인하고 맞추거나 실제 값을 그대로 사용한다 (CameraInfo 는 실제 값으로 발행됨).

```bash
v4l2-ctl --list-formats-ext -d /dev/video0
```

#### A.4 `Requested FPS ... differs from actual FPS`

동일 원인. 로그에 표시된 실제 FPS 를 다른 노드(레코더 등) 파라미터의 기준으로 삼는다.

#### A.5 `frame_id cannot be empty`

`frame_id` 가 빈 문자열이면 기동 실패한다.

```bash
-p frame_id:=camera_link
```

#### A.6 `DISCONNECTED` → `ERROR` 로 끝나며 노드가 종료

**의도된 동작.** 자동 재연결 로직이 없으므로 외부 supervisor 재시작에 맡긴다. Launch 의 `respawn=True` 또는 systemd `Restart=on-failure` 유닛으로 복구한다.

#### A.7 CameraInfo 의 K 매트릭스가 부정확

기본 CameraInfo 는 캘리브레이션이 아닌 **더미값** 이다. 정확한 내부 파라미터가 필요하면 `ros2 run camera_calibration cameracalibrator` 로 캘리브레이션한 뒤 `camera_info_manager` 기반 퍼블리셔로 대체하거나 본 노드를 확장한다.

#### A.8 RTSP URL 의 비밀번호가 로그에 노출되지 않았는가

로그에는 `user:***@host` 형태로 마스킹되어 출력된다. 원문 URL 이 보인다면 버그이므로 재현 로그와 함께 리포트한다.

---

## B. `image_capture_node` — JPEG `CompressedImage` 전용

USB 카메라에서 프레임을 캡처해 **JPEG 압축 이미지(`sensor_msgs/CompressedImage`)** 로 발행하는 노드 사용 가이드.

### B.1 개요

`ImageCaptureNode` 는 `ReconnectingCamera` 로 카메라를 열고, 타이머 주기마다 프레임을 읽어 `cv2.imencode('.jpg', ...)` 로 압축한 뒤 `CompressedImage` 로 발행한다. 소속 패키지는 **`robot_control`** (`src/robot_control/robot_control/camera/image_capture.py`) 이며, 세션 상태를 구독하지 않는 순수 제어 계층 노드다.

**`CameraNode` 와의 차이:**

| 항목 | `CameraNode` | `ImageCaptureNode` |
|---|---|---|
| 발행 타입 | `Image` (+ `compress_image` 시 `CompressedImage`) + `CameraInfo` + status | `CompressedImage` 단일 |
| 카메라 래퍼 | `OpenCvCamera` (재연결 없음) | `ReconnectingCamera` (백그라운드 재연결 스레드) |
| QoS | `qos_profile_sensor_data` | BEST_EFFORT / KEEP_LAST(10) |
| 토픽명 | `~/image_raw` (private, remap 전제) | `topic` 파라미터로 지정하는 **절대 경로** |
| 용도 | 표준 카메라 파이프라인 | 대역폭이 제한된 경로로 JPEG 만 밀어 넣는 경우 |

---

### B.2 Quick Start

```bash
colcon build --packages-select robot_control
source install/setup.bash

# 기본값(camera_id=0, 5fps, /stor/real/image/jpeg)으로 실행
ros2 run robot_control image_capture_node

# 파라미터 지정
ros2 run robot_control image_capture_node --ros-args \
    -p camera_id:=0 \
    -p resolution:=1280x720 \
    -p fps:=10 \
    -p topic:=/camera/image/compressed \
    -p jpeg_quality:=90

# 발행 확인
ros2 topic hz /stor/real/image/jpeg
```

---

### B.3 파라미터

| 파라미터 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `camera_id` | int \| str | `0` | 카메라 디바이스 ID 또는 영상 소스 경로 |
| `resolution` | str | None | `"WIDTHxHEIGHT"` 형식. None 이면 카메라 기본값 |
| `fps` | float | `5` | 캡처·발행 주기. 타이머 주기는 `1/fps` |
| `topic` | str | `/stor/real/image/jpeg` | 발행 토픽 이름 (절대 경로) |
| `frame_id` | str | `camera` | 메시지의 `header.frame_id` |
| `jpeg_quality` | int | `80` | JPEG 품질 0~100. 범위를 벗어나면 `ValueError` 로 기동 실패 |

`resolution` 을 지정하면 캡처한 프레임 크기가 다를 때 `cv2.resize` 로 맞춘다.

---

### B.4 토픽

| 토픽 | 타입 | QoS | 방향 |
|---|---|---|---|
| `topic` 파라미터 값 (기본 `/stor/real/image/jpeg`) | `sensor_msgs/CompressedImage` (`format='jpeg'`) | BEST_EFFORT / KEEP_LAST / depth 10 | 발행 |

구독 토픽·서비스는 없다.

---

### B.5 동작 흐름

```mermaid
sequenceDiagram
    autonumber
    participant RC as ReconnectingCamera
    participant Node as ImageCaptureNode
    participant Topic as CompressedImage topic

    Node->>RC: ReconnectingCamera(camera_id, resolution, fps,<br/>reconnect_interval=5.0, max_attempts=0)
    alt 초기 연결 성공
        RC-->>Node: CONNECTED
    else 초기 연결 실패
        RC-->>Node: CONNECTING — 백그라운드 재연결 스레드 시작
    end
    Note over Node: 타이머 시작 (1/fps 주기)

    loop 매 tick
        Node->>RC: is_available?
        alt CONNECTED
            Node->>RC: read(timeout_sec=0)
            RC-->>Node: frame
            Node->>Node: resize (resolution 지정 + 크기 불일치 시)
            Node->>Node: cv2.imencode('.jpg', frame, jpeg_quality)
            Node->>Topic: CompressedImage (format='jpeg')
        else CONNECTING
            Node->>Node: 즉시 반환 — 발행 없음
        else CLOSED
            RC-->>Node: ConnectionError
            Node->>Node: 타이머 취소 → SystemExit(1)
        end
    end

    Note over Node: 사용자 Ctrl-C
    Node->>RC: close() — destroy_node()
```

- **발행은 `is_available` 이 `True` 일 때만** 일어난다. `CONNECTING` 구간에서는 타이머가 계속 돌지만 아무것도 발행하지 않는다.
- **`read(timeout_sec=0)`** 이므로 연결 대기로 타이머 콜백이 막히지 않는다.
- **JPEG 인코딩은 콜백 스레드에서 동기 수행**한다. 고해상도 + 높은 fps 조합에서는 인코딩 시간이 타이머 주기를 넘길 수 있다.

---

### B.6 재연결 동작

재연결은 `ReconnectingCamera` 가 담당하며, 노드는 상수로 고정된 값을 넘긴다 (`reconnect_interval=5.0`, `max_attempts=0`). **파라미터로 노출돼 있지 않다.**

```mermaid
stateDiagram-v2
    [*] --> CONNECTED: 기동 시 open() 성공
    [*] --> CONNECTING: 기동 시 open() 실패
    CONNECTING --> CONNECTING: 5초 대기 후 재시도 (max_attempts=0 이면 무한)
    CONNECTING --> CONNECTED: 재연결 성공
    CONNECTED --> CLOSED: 사용 중 끊김 (max_attempts=0 이면 즉시)
    CLOSED --> [*]: read() 가 ConnectionError → 노드 SystemExit(1)
```

`max_attempts=0` 의 의미가 경로에 따라 다르다는 점에 주의한다:

| 상황 | 동작 |
|---|---|
| 기동 시 카메라가 없음 | `CONNECTING` 상태로 5초 주기 **무한 재시도**. 노드는 살아 있고 발행만 하지 않는다 |
| 연결된 뒤 카메라가 빠짐 | **즉시 `CLOSED`** 로 전이. 다음 `read()` 가 `ConnectionError` → 타이머 취소 후 `SystemExit(1)` 로 노드 종료 |

즉 "처음부터 없으면 기다리고, 쓰다가 빠지면 죽는다". 두 경로가 비대칭이므로 장시간 무인 운용에는 supervisor(런치의 `respawn=True` 등)를 함께 두는 것이 좋다.

---

### B.7 에러 처리

| 상황 | 동작 |
|---|---|
| `jpeg_quality` 범위 초과 | ERROR 로그 + `ValueError` 로 기동 실패 |
| `read()` 가 None (일시적 실패) | ERROR 로그 (5초 throttle) 후 다음 주기 대기 |
| 카메라 CLOSED (`ConnectionError`) | 타이머 취소 + ERROR 로그 + `SystemExit(1)` |
| JPEG 인코딩 실패 | ERROR 로그 (5초 throttle) 후 다음 주기 대기 |
| 기타 예외 | ERROR 로그 후 계속 동작 |
| SIGINT / SIGTERM | `destroy_node()` → `camera.close()` → `rclpy.try_shutdown()` (traceback 없이 종료) |

---

### B.8 트러블슈팅

**1. 노드는 떠 있는데 토픽이 비어 있다**

```bash
# 로그에 'Initial connection failed. Starting reconnect loop.' 가 있는지 확인
ls -l /dev/video*      # 디바이스 존재 여부
```
카메라를 못 연 채 재연결 루프를 도는 중이다. `camera_id` 를 확인한다.

**2. 구독자가 메시지를 못 받는다**

발행 QoS 가 **BEST_EFFORT** 다. RELIABLE 구독자와는 매칭되지 않는다.

```bash
ros2 topic echo --qos-reliability best_effort /stor/real/image/jpeg --field format
```

**3. 사용 중 카메라를 뽑았더니 노드가 죽었다**

의도된 동작이다 — 위 [재연결 동작](#b6-재연결-동작) 참고.

---

## C. `image_viewer_node` — 이미지 토픽 미리보기

### C.1 개요

`ImageViewerNode`는 ROS2 이미지 토픽을 구독하여 OpenCV 윈도우(`cv2.imshow`)로 표시하는 단순 뷰어 노드다. 디버깅/미리보기 용도에 최적화되어 있으며, 세션 제어나 타이머 기반 출력 같은 부가 기능은 없다. 서브클래스 확장을 위한 `_decorate_frame` 훅을 제공하여 오버레이 추가 등이 용이하다.

**`RdfpImageViewerNode`와의 관계:**

`RdfpImageViewerNode`는 이 클래스를 **상속**하여 세션 토픽 (`rdfp_msgs/msg/SessionCommand`) 상태를 프레임 좌상단에 오버레이한다. 이미지 구독·표시·해상도 처리·GUI 방어 로직은 이 클래스 그대로이며, `_decorate_frame` 훅 오버라이드와 세션 구독만 추가된다. 자세한 내용은 [C.9 개발자 확장](#c9-개발자-확장)과 [세션 카메라 · 뷰어 가이드](../collect/session_camera_nodes_guide.md) 참조.

**핵심 특징:**
- `cv_bridge`로 `bgr8`/`rgb8`/`mono8` 등 일반 인코딩을 bgr8 로 자동 변환
- 기동 시 GUI 백엔드 동작 여부를 선(先)검증하여 headless 환경에서 fail-fast
- 런타임 `cv2.error`를 rate-limited 경고로 흡수해 노드 crash 방지
- 인코딩 변환 실패는 **인코딩당 1회**만 ERROR 로그 (30fps 로그 폭주 방지)
- 서브클래스가 프레임을 가공할 수 있는 `_decorate_frame` 확장 훅 제공

---

### C.2 사전 요구사항

```bash
# cv_bridge + OpenCV
sudo apt install ros-humble-cv-bridge python3-opencv

# 빌드
colcon build --packages-select robot_control
source install/setup.bash
```

X/Wayland 세션이 있어야 한다. SSH 접속 시 `DISPLAY` 환경 변수 설정 또는 `ssh -X` 가 필요하다.

---

### C.3 Quick Start

```bash
# 터미널 1: 카메라 노드 (예시)
ros2 run robot_control camera_node --ros-args \
  -p camera_id:=0 -p fps:=30 -p resolution:=640x480

# 터미널 2: 뷰어 노드
ros2 run robot_control image_viewer_node --ros-args -r image:=/camera_node/image_raw
```

`image` 기본 토픽을 실제 퍼블리셔 토픽(`/camera_node/image_raw` 등)으로 remap 한다.

---

### C.4 파라미터

#### 선택 파라미터

| 파라미터 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `resolution` | string | (없음) | `"WIDTHxHEIGHT"` 형식. 표시할 윈도우 크기. 미지정 시 첫 수신 이미지 크기 사용 |
| `image_reliability` | string | `auto` | 이미지 구독의 reliability. `auto` 는 발행자가 모두 RELIABLE 이면 RELIABLE, 아니면 BEST_EFFORT 로 받고, 발행자가 나타날 때까지 구독을 미룬다. `reliable` · `best_effort` 로 고정할 수 있다 |
| `image_queue_depth` | int | `1` | 이미지 구독 큐 깊이(KEEP_LAST). 화면은 최신 한 장이면 된다 |

#### `resolution` 동작 방식

- **미지정**: 첫 수신 프레임의 크기를 표시 해상도로 고정하고 INFO 로그 남김. 이후 publisher가 해상도를 바꿔도 첫 크기 유지 (다르면 resize).
- **지정**: 모든 입력을 해당 크기로 `cv2.INTER_AREA` 보간으로 resize.
- 윈도우는 `WINDOW_AUTOSIZE`로 생성되어 프레임 크기에 따라 자동 조절된다.

---

### C.5 토픽 연결

#### 구독 토픽

| 토픽 | 타입 | QoS | 연결 방법 |
|------|------|-----|-----------|
| `image` | `sensor_msgs/Image` | KEEP_LAST(`image_queue_depth`, 기본 1) · VOLATILE, reliability 는 `image_reliability`(기본: 발행자를 따른다) | `-r image:=/<publisher_topic>` |

**큰 raw 이미지는 BEST_EFFORT 로 받으면 화면이 끊긴다.** Isaac 카메라(640×480 RGB, 0.9 MB)를 BEST_EFFORT 로 받으면 절반 넘게 사라져 초당 2~5 장으로 보이고 1~2 초씩 멈췄다. 그래서 발행자를 따른다 — 반대로 RELIABLE 로 고정하면 BEST_EFFORT 로 발행하는 카메라 노드와 연결 자체가 안 된다. 경위: [isaac_카메라_프레임_손실_조사.md](../backends/isaac/isaac_카메라_프레임_손실_조사.md).

이 노드는 이미지 토픽 하나만 구독하며, 서비스·퍼블리셔는 제공하지 않는다.

> ⚠️ **`sensor_msgs/CompressedImage` 는 받지 못한다 — 그리고 그것이 조용하다.** ROS 2 는 타입이 다르면 **연결만 하지 않고 오류를 내지 않으므로** 증상이 "빈 창"뿐이다. 압축으로 발행하는 소스(예: 펑션베이 시뮬레이터의 `/camera_image/compressed`)는 앞에 변환 노드를 둔다:
>
> ```bash
> ros2 run image_transport republish compressed raw \ --ros-args -r in/compressed:=/camera_image/compressed -r out:=/camera_image
> ```
>
> **remap 대상은 `in/compressed` 다 — `in` 만 remap 하면 한 장도 받지 못한다** (구독 플러그인이 base 토픽에 transport 접미사를 붙인 완성된 이름으로 구독하기 때문). `panda_functionbay` 는 이 노드를 `enable_image_viewer` 로 뷰어와 함께 띄우므로 따로 실행할 필요가 없다.

#### 자동 변환되는 인코딩

`cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')` 으로 변환된다:

- `bgr8`, `rgb8`, `rgba8`, `bgra8`
- `mono8` → BGR 그레이스케일
- 기타 cv_bridge 가 지원하는 스칼라/다채널 인코딩

Bayer pattern·`mono16`·depth(`16UC1`/`32FC1`) 등 특수 인코딩은 보통 변환에 실패한다. 이런 경우 publisher 쪽에서 `bgr8` 로 발행하도록 조정하거나, 별도로 인코딩 처리 로직을 가진 뷰어를 구성한다.

---

### C.6 동작 흐름

```mermaid
sequenceDiagram
    autonumber
    participant Topic as Image topic
    participant Node as ImageViewerNode
    participant GUI as OpenCV HighGUI

    Note over Node: 기동 시 cv2.namedWindow + waitKey(1) 로<br/>GUI 백엔드 선검증 (실패하면 RuntimeError)

    Topic->>Node: Image msg (encoding=XYZ)
    activate Node
    Node->>Node: cv_bridge → bgr8
    Note right of Node: 변환 실패 시 encoding 별 1회 ERROR 후 drop
    Node->>Node: 첫 프레임이면 display_resolution 고정
    Node->>Node: resize (크기 불일치 시)
    Node->>Node: _decorate_frame(frame) — 서브클래스 훅
    Node->>GUI: cv2.imshow
    Node->>GUI: cv2.waitKey(1) — GUI 이벤트 펌프
    deactivate Node

    Note over Node: 사용자 Ctrl-C → destroy_node()
    Node->>GUI: cv2.destroyWindow(window_name)
    Node->>GUI: waitKey × 4 — 이벤트 큐 펌프
```

- **기동 시 fail-fast**: `cv2.namedWindow` + `cv2.waitKey(1)` 로 GUI 백엔드를 선검증. headless 환경이면 `RuntimeError` 로 즉시 종료.
- **런타임 GUI 에러 방어**: `cv2.imshow`/`waitKey`/`resize` 호출을 `try/except cv2.error`로 감싸 노드 crash 방지. 실패는 5초 throttle WARNING.
- **서브클래스 훅**: 프레임은 `cv2.imshow` 직전 `_decorate_frame()` 을 통과한다 (기본 구현은 pass-through). 오버레이·마킹 등은 이 훅에서 수행한다.
- **종료 시 GUI 정리**: Qt/GTK 백엔드는 `destroyWindow` 만으로 창이 닫히지 않을 수 있어 `waitKey`를 수회 호출해 이벤트 큐를 펌프한다. 동일 프로세스 내 다른 OpenCV 윈도우에는 영향을 주지 않기 위해 `destroyAllWindows()` 는 호출하지 않는다.

---

### C.7 에러 처리

| 상황 | 동작 |
|------|------|
| GUI 백엔드 초기화 실패 (기동 시) | `RuntimeError` → `[FATAL]` → 노드 즉시 종료 |
| 지원하지 않는 encoding | `CvBridgeError` → encoding별 ERROR 1회 + 이후 drop |
| 런타임 `cv2.error` (imshow/waitKey/resize) | WARNING (5초 throttle) + 프레임 drop |
| `destroyWindow` 시 `cv2.error` | 조용히 무시 |
| SIGINT/SIGTERM, `ExternalShutdownException` | 큐 없음 → 윈도우 정리 → `rclpy.try_shutdown()` |

---

### C.8 실전 예제

#### 기본 사용 (카메라 미리보기)

```bash
ros2 run robot_control image_viewer_node --ros-args -r image:=/camera_node/image_raw
```

#### 고정 해상도로 표시

```bash
ros2 run robot_control image_viewer_node --ros-args \
  -r image:=/camera/image_raw \
  -p resolution:=800x600
```

#### Launch 파일

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_control',
            executable='camera_node',
            parameters=[{
                'camera_id': '0',
                'fps': 30.0,
                'resolution': '640x480',
            }],
        ),
        Node(
            package='robot_control',
            executable='image_viewer_node',
            parameters=[{
                'resolution': '800x600',
            }],
            remappings=[
                ('image', '/camera_node/image_raw'),
            ],
        ),
    ])
```

#### 여러 토픽 동시 미리보기

**프로세스를 나누어** 인스턴스당 별개의 OS 프로세스로 실행하는 것을 권장한다.

```bash
ros2 run robot_control image_viewer_node --ros-args \
  -r image:=/camera/image_raw \
  -r __node:=viewer_cam0 &

ros2 run robot_control image_viewer_node --ros-args \
  -r image:=/recorder/preview \
  -r __node:=viewer_recorder &
```

> ⚠️ OpenCV 윈도우 이름은 내부 상수(`image_viewer`) 로 고정되어 있어 CLI 에서 변경할 수 없다. **같은 프로세스 안**에서 여러 인스턴스를 생성하면 같은 윈도우를 공유해 화면이 덮어써지므로, 반드시 프로세스를 분리하거나 Python API 로 `ImageViewerNode(window_name='...')` 를 전달해 구분해야 한다 (서브클래스도 생성자 인자로 고유 윈도우명을 넘길 수 있다).

---

### C.9 개발자 확장

이 클래스는 상속을 통한 기능 확장을 공식적으로 지원한다.

#### 생성자 인자

| 인자 | 타입 | 기본값 | 용도 |
|---|---|---|---|
| `node_name` | `str` | `'image_viewer_node'` | ROS2 노드 이름 |
| `window_name` | `str` | `'image_viewer'` | OpenCV 윈도우 이름 |
| `**node_kwargs` | — | — | `rclpy.node.Node.__init__` 전달 (테스트에서 `parameter_overrides` 등) |

서브클래스는 `super().__init__(node_name='...', window_name='...')` 형태로 이름을 재정의한다.

#### `_decorate_frame(frame)` 훅

`cv2.imshow` 직전에 호출되는 확장 포인트다. 기본 구현은 프레임을 그대로 반환하며, 서브클래스는 텍스트 오버레이·도형·마스킹 등 추가 렌더링 결과를 반환하면 된다.

```python
def _decorate_frame(self, frame: np.ndarray) -> np.ndarray:
    # frame: np.ndarray (BGR, uint8), resize 가 적용된 상태
    overlay = frame.copy()         # 원본 보존을 원하면 copy 권장
    cv2.putText(overlay, 'HELLO', (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return overlay
```

구현 가이드라인:
- **예외는 훅 안에서 흡수**한다. 부모 `_on_image` 는 `cv2.error` 만 rate-limit 로그로 방어하므로, 훅에서 예상치 못한 예외가 전파되면 콜백 전체가 실패해 다음 프레임도 영향을 받을 수 있다. 실패 시 원본 프레임 반환이 권장 패턴이다.
- **성능**: 프레임당 매번 호출되므로 연산을 가볍게 유지한다 (30fps 기준).
- **in-place 수정**: 허용되지만 원본을 다른 용도로 공유한다면 `frame.copy()` 로 복사한 뒤 수정하는 편이 안전하다.

#### 서브클래스 스켈레톤

```python
from robot_control.camera.image_viewer_node import ImageViewerNode

class MyViewerNode(ImageViewerNode):
    def __init__(self, **node_kwargs):
        super().__init__(
            node_name='my_viewer_node',
            window_name='my_viewer',
            **node_kwargs,
        )
        # 추가 구독/퍼블리셔/상태 초기화

    def _decorate_frame(self, frame):
        # 프레임 가공 후 반환
        return frame
```

참고 구현: [`RdfpImageViewerNode`](../../src/rdfp/rdfp/camera/rdfp_image_viewer_node.py) — 세션 상태 구독 + 오버레이 예시.

---

### C.10 트러블슈팅

#### 1. 윈도우가 뜨지 않음

**원인 1**: `DISPLAY` 미설정 또는 X/Wayland 연결 불가 (SSH headless 등).

```
[FATAL] ImageViewerNode init failed: OpenCV GUI backend is not available
        (headless environment or missing display): ...
```

→ GUI 세션에서 실행하거나 `ssh -X` 로 재접속한다.

**원인 2**: 입력 토픽에 publisher 가 없음.

```bash
ros2 topic info -v /camera_node/image_raw   # Publisher count: 0 이면 미연결
```

→ 퍼블리셔가 실행 중인지, remap 경로가 올바른지 확인한다.

#### 2. 이미지가 이상한 색으로 표시됨

**원인**: publisher 가 사용하는 인코딩이 `cv_bridge` 자동 변환과 맞지 않음.

```bash
ros2 topic echo /camera_node/image_raw --field encoding --once
```

→ `bgr8`/`rgb8`/`mono8` 등 일반 인코딩이 아니면 publisher 쪽에서 `bgr8` 로 발행하도록 조정한다(`RdfpImageViewerNode` 도 같은 변환을 쓰므로 해결책이 아니다).

#### 3. `cv_bridge conversion failed (encoding=...)` 로그가 한 번 뜨고 아무 이미지도 안 보임

**원인**: 해당 인코딩은 자동 변환 대상이 아니며, 이후 프레임은 encoding별 로그 중복 방지를 위해 조용히 drop 된다.

→ publisher 인코딩을 확인하고 `bgr8` / `rgb8` / `mono8` 중 하나로 바꾼다.

#### 4. 첫 프레임 이후 `resolution` 이 바뀌지 않음

**의도된 동작이다.** 첫 수신 프레임 크기를 고정해 중간에 publisher 해상도가 바뀌어도 표시 크기를 유지한다. 런타임 변경을 원하면 노드를 재시작한다.

#### 5. 로그에 `OpenCV HighGUI failure` 가 반복됨

**원인**: 실행 중 X/Wayland 연결 단절 또는 리모트 세션 disconnect.

`WARN`은 5초에 1회로 rate-limit 되며 노드는 crash 하지 않는다. 디스플레이 세션을 복구하거나 노드를 재시작한다.

#### 6. Ctrl-C 후 윈도우가 남음

일부 OpenCV 빌드/백엔드에서 드물게 발생할 수 있다. `destroy_node()` 는 자신이 생성한 윈도우만 `cv2.destroyWindow(self._window_name)` + `waitKey × 4` 로 정리하므로 대부분 해소된다 (다른 뷰어에 영향을 주지 않기 위해 `destroyAllWindows()` 는 의도적으로 호출하지 않는다). 그래도 잔존하면 창 관리자(window manager) 문제로 의심한다.

---

## 관련 문서

- [README.md](README.md) — 제어 계층 문서 진입점 (어느 카메라 노드를 쓸지 고르는 표)
- [../collect/session_camera_nodes_guide.md](../collect/session_camera_nodes_guide.md) — 세션 인지 카메라·뷰어 (수집 계층)
- [OpenCvCamera Guide](opencv_camera_guide.md) — `ReconnectingCamera` 가 감싸는 하위 래퍼
- [launch_helpers/camera.py](../../src/robot_control/robot_control/launch_helpers/camera.py) — 재사용 가능한 launch 헬퍼
