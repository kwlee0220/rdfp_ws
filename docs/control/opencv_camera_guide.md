# OpenCvCamera · ReconnectingCamera — 카메라 래퍼

ROS 노드가 아닌 파이썬 래퍼 두 개를 다룬다. `OpenCvCamera` 는 `cv2.VideoCapture` 를 감싸 장치 · 파일 · 스트림을 같은 방식으로 열고, `ReconnectingCamera` 는 그 위에 끊김 감지와 백그라운드 재연결을 얹는다. ROS 노드(`camera_node` · `image_capture_node`)가 무엇을 어떻게 발행하는지는 [camera_nodes_guide.md](camera_nodes_guide.md) 가 갖는다 — 이 문서는 그 아래 계층의 계약이다.

| | `OpenCvCamera` | `ReconnectingCamera` |
|---|---|---|
| 소스 | [opencv_camera.py](../../src/robot_control/robot_control/camera/opencv_camera.py) | [reconnecting_camera.py](../../src/robot_control/robot_control/camera/reconnecting_camera.py) |
| 쓰는 곳 | `camera_node` · `rdfp_camera_node`(수집 계층) · `OpenCvImageSource` | `image_capture_node` |
| 열기 | 명시적 `open()` 또는 `with` | 생성자에서 시도, 실패하면 재연결 스레드 |
| 읽기 실패 | `None` (5 s 간격 경고) | `None` · `TimeoutError` · `ConnectionError` |
| 스레드 | 없음 — 호출자 스레드에서 돈다 | 재연결용 백그라운드 스레드 하나 |

둘 다 노드를 만들거나 토픽을 쓰지 않지만 **import 에는 ROS 환경이 필요하다** — `opencv_camera` 가 `robot_control.ros2_utils.log_periodic`(→ `rclpy`)을, `robot_control.types` 가 `builtin_interfaces` 를 끌어오므로 `install/setup.bash` 를 source 하지 않은 셸에서는 `ModuleNotFoundError` 다. 프레임을 `sensor_msgs/Image` 로 바꾸는 것은 `OpenCvImageSource`(`cv_bridge`, `header.stamp` 는 노드 시계)다.

---

## 1. `OpenCvCamera`

### 1.1 생성 — 값 검증만 하고 열지 않는다

```python
from robot_control.camera.opencv_camera import OpenCvCamera
from robot_control.types import Fps, Resolution   # 선택 — 문자열 · 튜플 · 숫자로도 준다

camera = OpenCvCamera(0, resolution='1280x720', fps=30.0)
```

| 인자 | 받는 값 | 생략하면 |
|---|---|---|
| `camera_id` | 0 이상의 정수(장치 번호), 비어 있지 않은 문자열(경로 · URI · GStreamer 파이프라인). 숫자만 있는 문자열(`"2"`)은 정수로 바꾼다 | — (필수) |
| `resolution` | `Resolution`, `(width, height)` 정수 튜플, `"WIDTHxHEIGHT"` 문자열 | 장치 기본값 |
| `fps` | 0 보다 큰 수 또는 `Fps` | 장치 기본값 |

잘못된 값은 **생성자에서** `ValueError` 로 거부한다 — 음수 · 빈 문자열 `camera_id`, 0 이하나 정수가 아닌 해상도, `"1920-1080"` 같은 형식, 0 이하 fps. 장치를 실제로 열어 보는 것은 `open()` 이다.

### 1.2 소스 — `cv2.VideoCapture` 가 여는 것이면 된다

| 형태 | 예 | 비고 |
|---|---|---|
| 장치 번호 | `0`, `2` | Linux 는 `/dev/video<N>` 에 대응 |
| 장치 경로 | `'/dev/video2'` | |
| 파일 | `'/data/sample.mp4'` | **끝에 닿으면 처음으로 되감는다**(§1.4) |
| 스트림 URI | `'rtsp://user:pw@host:554/stream'`, `'http://host:8080/video'` | 로그에는 `mask_camera_id_for_log()` 로 비밀번호를 가린다(노드 쪽) |
| GStreamer | `'v4l2src device=/dev/video0 ! videoconvert ! appsink'` | OpenCV 가 GStreamer 로 빌드됐을 때만 |

어떤 백엔드로 열지는 OpenCV 가 정한다 — 래퍼가 `apiPreference` 를 넘기지 않는다.

### 1.3 열기 — 요청값과 실제값은 다를 수 있다

```python
with OpenCvCamera(0, resolution='1280x720', fps=30.0) as camera:   # __enter__ 가 open()
    frame = camera.read()
```

`open()` 은 `(실제 해상도, 실제 fps)` 를 돌려준다. 장치가 요청을 지원하지 않으면 OpenCV 가 가까운 값으로 맞추고, 래퍼는 **예외 없이 경고만 남긴다**(`Requested resolution … differs from actual …`, fps 는 0.5 넘게 다를 때). 실제값이 중요하면 반환값을 본다 — `camera.resolution` · `camera.fps` 프로퍼티는 **요청한 값**이다.

| 상황 | 결과 |
|---|---|
| 열기 실패 | `RuntimeError("Failed to open camera (camera_id=…): <진단>")` |
| 이미 열려 있다 | `RuntimeError("Camera is already opened")` |
| 닫힌 채 남은 핸들 | 정리하고 다시 연다 |

진단 문구는 소스 형태로 고른다 — 정수면 `device not connected, already in use by another process, or invalid device number`, `://` 가 있으면 `check network connectivity, credentials, or stream availability`, 그 밖에는 파일로 보고 `path does not exist` · `no read permission` · `file exists but failed to open` 중 하나다.

### 1.4 읽기 — 실패는 `None` 이고 파일은 되감는다

`read()` 는 BGR `numpy.ndarray` 를 돌려주고, 못 읽으면 `None` 이다. 실패 경고(`Frame read failed (camera_id=…)`)는 **5 s 에 한 번만** 남기므로 호출자가 따로 로그를 찍을 필요가 없다. 열리지 않은 상태에서 부르면 매번 `read() called but camera is not opened` 경고를 남긴다.

**파일 소스는 끝에 닿으면 처음으로 되감아 계속 읽는다.** OpenCV 는 파일 끝에서도 `isOpened()` 를 참으로 두므로, 되감지 않으면 노드가 살아 있는 채 아무것도 못 내고 경고만 쌓인다 — mock 스택이 mp4 를 카메라로 쓰므로(`config/image_pipeline.yaml`) 영상 길이가 곧 스택의 수명이 되던 문제다. 되감는 조건은 둘이다.

- 한 프레임이라도 읽은 적이 있다 — 처음부터 못 읽는 깨진 파일에서 되감기와 실패를 무한히 반복하지 않으려고.
- `CAP_PROP_FRAME_COUNT > 0` — 장치 · RTSP 같은 라이브 소스는 0 이하로 와서 되감지 않는다.

### 1.5 해제

`release()` 를 부르거나 `with` 를 빠져나오면 닫힌다. `__del__` 도 `release()` 를 부르지만 가비지 컬렉션 시점에 기대지 않는다 — 장치는 다른 프로세스가 열 수 없게 점유되기 때문이다.

### 1.6 동작 확인

```bash
source install/setup.bash
python3 -m robot_control.camera.opencv_camera --camera-id 0 --resolution 640x480 --fps 30 --duration 10
```

창에 영상을 띄우고 `q` 로 끝난다(X/Wayland 세션 필요). 종료 코드는 정상 0, 열기 실패 1, 인자 오류 2 다.

---

## 2. `ReconnectingCamera`

```python
from robot_control.camera.reconnecting_camera import ReconnectingCamera, Status

camera = ReconnectingCamera(0, Resolution(1280, 720), Fps(30.0),
                            reconnect_interval=5.0, max_attempts=12)
try:
    frame = camera.read(timeout_sec=0)      # 연결 안 됐으면 바로 None
finally:
    camera.close()
```

### 2.1 상태

| 상태 | 뜻 | `read()` |
|---|---|---|
| `CONNECTED` | 장치가 열려 있다 | 프레임 또는 `None`(일시 실패) |
| `CONNECTING` | 재연결 스레드가 시도 중이다 | `timeout_sec` 에 따라 — 아래 |
| `CLOSED` | `close()` 했거나 재연결을 포기했다 | `ConnectionError` |

생성자가 한 번 열어 본다. 성공하면 `CONNECTED`, 실패하면 `CONNECTING` 으로 두고 재연결 스레드를 띄운 뒤 **바로 돌아온다** — 장치가 없어도 생성은 성공한다. `status` · `is_available` 로 지금 상태를 본다.

### 2.2 끊김 감지와 재연결

`CONNECTED` 에서 읽기가 `None` 이고 **장치가 닫혔다고 보고되면** 끊김으로 본다. 읽기만 실패하고 `isOpened()` 가 참이면(일시 실패) 상태를 바꾸지 않고 `None` 을 돌려준다.

재연결 스레드는 `reconnect_interval` 초마다 `open()` 을 시도한다. `max_attempts` 의 뜻은 경로마다 다르다:

| `max_attempts` | 기동 때 못 열었다 | 쓰다가 끊겼다 |
|---|---|---|
| 양수 N | N 번 실패하면 `CLOSED` | 같다 — N 번 실패하면 `CLOSED` |
| `0` | **무한히 재시도**(포기하는 분기가 양수일 때만 돈다) | **즉시 `CLOSED`** — 재연결하지 않는다 |
| 음수 | 무한히 재시도 | 무한히 재시도 |

`image_capture_node` 는 `max_attempts=0` 이라 "처음부터 없으면 기다리고, 쓰다가 빠지면 죽는다"가 된다 — 노드 쪽 결과는 [camera_nodes_guide.md](camera_nodes_guide.md) §B.6.

### 2.3 `read(timeout_sec)`

| `timeout_sec` | `CONNECTING` 일 때 |
|---|---|
| `0` (기본) | 즉시 `None` |
| `None` | 연결될 때까지 기다린다 |
| 양수 | 그 안에 연결되지 않으면 `TimeoutError` |

**`read()` 는 내부 락을 쥔 채 장치에서 읽는다** — 상태 확인과 I/O 를 원자적으로 하려는 것이다. 그래서 한 프레임 읽는 동안 다른 스레드의 `read()` · `status` 조회도 기다린다. 읽기는 한 스레드에서 한다.

### 2.4 `close()`

상태를 `CLOSED` 로 바꾸고, 기다리던 `read()` 와 재연결 스레드를 깨운 뒤 스레드를 최대 `reconnect_interval + 1` 초 기다리고 장치를 놓는다. 재연결이 막 성공한 순간에 `close()` 가 겹쳐도 장치를 남기지 않는다(스레드가 `CLOSED` 를 보고 스스로 놓는다). 한 번 닫으면 다시 열 수 없다 — 새로 만든다.

---

## 3. 문제 해결

| 증상 | 볼 것 |
|---|---|
| `Failed to open camera (camera_id=N): device not connected, already in use…` | `ls /dev/video*` · `v4l2-ctl --list-devices` 로 번호를 확인한다. 점유는 `sudo lsof /dev/videoN` 또는 `sudo fuser /dev/videoN` |
| `… no read permission …` (파일) 또는 장치 권한 거부 | `ls -l /dev/videoN`, 사용자를 `video` 그룹에 넣고(`sudo usermod -aG video $USER`) 다시 로그인한다 |
| `… check network connectivity, credentials, or stream availability` | URL · 포트 · 인증 정보 · 방화벽 |
| `Requested resolution … differs from actual …` | 장치가 지원하는 모드가 아니다. `v4l2-ctl --list-formats-ext -d /dev/videoN` 으로 지원 해상도 · fps 를 보고, USB 2.0 대역폭도 의심한다 |
| `Frame read failed` 가 5 s 마다 | 케이블 · 스트림 대역폭. 파일 소스라면 한 프레임도 못 읽은 깨진 파일이다(되감지 않는다) |
| mp4 소스가 처음으로 돌아간다 | 정상이다 — `End of file reached; looping` 이 INFO 로 남는다(§1.4) |
| `ReconnectingCamera` 가 끊긴 뒤 다시 붙지 않는다 | `max_attempts=0` 이면 쓰다가 끊긴 경우 재연결하지 않는다(§2.2) |

OpenCV 가 어떤 백엔드로 빌드됐는지는 `python3 -c "import cv2; print(cv2.getBuildInformation())"` 의 `Video I/O` 절에서 본다(GStreamer · FFMPEG · V4L 지원 여부).

---

## 4. 관련 문서

- [camera_nodes_guide.md](camera_nodes_guide.md) — 이 래퍼를 쓰는 ROS 노드(`camera_node` · `image_capture_node`)
- [../collect/session_camera_nodes_guide.md](../collect/session_camera_nodes_guide.md) — 세션 인지 카메라(`rdfp_camera_node`, 수집 계층)
- [compressed_image_pipeline_design.md](compressed_image_pipeline_design.md) — 시뮬레이터 압축 이미지 배선(이 래퍼를 쓰지 않는 경로)
