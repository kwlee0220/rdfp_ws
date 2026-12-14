# 백엔드 프로파일

**백엔드 하나 = 파일 하나.** 그 백엔드에서만 달라지는 설정을 여기 모은다.

새 백엔드를 붙일 때는 가장 가까운 기존 파일을 복사해 값만 바꾼다. 파일 이름(확장자
제외)이 곧 `backend` 이름이며, `backend: <이름>` 으로 참조된다.

    ros2 run rdfp teleop_keyboard --ros-args -p backend:=panda_isaac
    # robot_twin YAML:  moveit: { backend: panda_isaac }

**이름은 `<로봇>_<환경>` 이다** — `panda_mock` · `panda_mock_jgpc` · `panda_isaac` · `panda_functionbay`
(2026-10-21). 프로파일의 값(관절 이름 · 컨트롤러 · 프레임 · 그리퍼 · 중력 모델)은 환경만이 아니라 로봇에도
묶여 있어서, 환경 이름(`isaac`)만 쓰면 두 번째 로봇이 올 때 한 이름이 두 조합을 가리킨다. Isaac 위의 UR3 는
`ur3_isaac.yaml` 을 더한다. 옛 이름(`mock` · `mock_jgpc` · `isaac` · `functionbay`)은 한동안 받는다 — 입구에서
`FutureWarning` 을 내고 지금 이름으로 바꾼다(`backend_profiles.LEGACY_BACKEND_NAMES`). 새 코드 · 문서는 지금
이름만 쓴다.

**이 표가 "어느 스택이 무엇인가"의 정본이다.** 같은 사실을 launch·노드·트윈 설정에
각각 적으면 백엔드가 바뀔 때 한쪽만 뒤처지고, 그 어긋남은 에러가 아니라 "명령이 안
먹는다"로 나타난다 — Isaac 이 bridge → ros2_control 로 바뀔 때 실제로 그랬다.

## 블록

| 블록 | 내용 | `null` 이면 |
|---|---|---|
| `arm_command` | **MoveGroup 클라이언트**가 팔에 명령을 보내는 채널 (`mode`/`topic`/`format`/`joint_names`) | — |
| `ros2_control` | controller_manager 배선 (`hardware_type`/`controllers_file`/`joint_commands_topic`/`gripper_commands_topic`/`joint_states_topic`) | ros2_control 을 안 쓴다 (펑션베이) |
| `simulator` | ros2_control 없는 백엔드가 시뮬레이터와 직접 주고받는 채널 (**servo 출력은 여기 없다** — 아래 참조) | — |
| `motion` | 팔 이동의 **전역 기본** `velocity_scaling` · 중력 보상 `gravity_compensation` · 트윈의 정착 판정 기준 `settle` | 이 백엔드만의 값이 없다 (코드 기본값 — 속도 1.0, 정착은 기다리지 않음) |
| `servo` | `linear_scale` / `joint_source` / `command_out_type` / `command_out_topic` | — |
| `frames` | 팔 끝을 가리키는 **두 프레임** `ee` · `tip` (아래 참조) | 코드 기본값 |
| `gripper` | 그리퍼 **명령 규약** 파일 `profile_file` (아래 참조) | 규약이 따로 필요 없다 |
| `camera` | `source` (`device`/`compressed`/`native`) · `image_topic` (raw) · `compressed_topic` · `resolution`/`fps` (아래) | 카메라가 없다 |
| `scene` | 움직이는 물체 정의 `file` · **안 움직이는** 물체 정의 `fixtures_file` | 정의 파일이 없다 (mock 은 `/scene/reset` 이 놓은 것만) |
| `use_sim_time` | 시계 출처 | — |

블록 밖의 최상위 키는 `name` · `description` · `factory` · **`solver`** · **`sim_scene`** · **`sim_scenes`** 다
(아래 참조).

**`null` 은 "빠뜨렸다" 가 아니라 "이 백엔드에는 없다" 는 뜻이다.** 모르는 키는 거부한다
— 조용히 무시하면 "설정했는데 안 먹는다" 가 되고, 그 증상은 원인을 안 가리킨다.

### ⚠️ `arm_command.topic` 과 `ros2_control.joint_commands_topic` 은 다른 것이다

앞은 **MoveGroup 클라이언트**가 쓰는 채널, 뒤는 **하드웨어 인터페이스**가 시뮬레이터와
주고받는 채널이다. 옛 bridge 시절 Isaac 이 이 둘을 섞어 `arm_command.topic:
/isaac/arm_command` 로 두었더니, 클라이언트가 **컨트롤러를 우회해** 같은 채널에 끼어들어
서로 싸웠다. JTC 백엔드는 `arm_command` 에 채널을 갖지 않는다.

### `frames` — `ee` 와 `tip` 은 같지 않다

`tip` 은 MoveIt 계획 그룹의 끝 링크라 **데카르트 목표가 해석되는 기준**이고, `ee` 는
`/ee_pose` 가 발행하는 **작업 기준점**이다. 둘은 떨어져 있다 — 펑션베이의 `grasp_center`
는 149 mm, mock 의 `panda_hand` 는 107 mm. 그래서 `/ee_pose` 를 읽어 그대로 데카르트
목표로 넣으면 에러가 아니라 **그만큼 엉뚱한 곳으로 간다.**

이름을 프로파일에 두는 이유는 소비자가 둘이기 때문이다 — launch 의 `ee_pose_node` 와
트윈의 `move_linear` 프레임 변환. 각자 적으면 한쪽만 뒤처진다.

> ⚠️ **mock · Isaac 에는 `ee` 가 일부러 없다.** `panda_link8 → panda_hand` 는 평행이동
> 0 에 z 축 45° 회전뿐인데, 그 45° 는 MCP 클라이언트의 `to_arm_command()` 가 이미
> 곱한다 — 적으면 **90° 이중 회전**이 된다. 없는 것이 결락이 아니라 값이다.

### 시뮬레이터 씬 — `sim_scene` 한 줄로 고른다 (펑션베이)

펑션베이 한 빌드가 씬을 둘 담고 있고, 씬마다 **솔버 · 그리퍼 명령 규약 · 중력 보상 주체**가
다르다 — `r2`(RecurDyn)는 **2축·도(degree)·관절당 `(p, v, f)`** 에 벤더가 중력을 보상하고,
`t1`(Crisp)은 **6축·라디안·위치 나열**에 우리가 보상한다(`kp` 20000). 그래서 씬에 딸린 값만
`sim_scenes.<씬>` 에 모으고 **`sim_scene` 한 줄로 고른다** (2026-10-20 — 그 전에는 세 곳을 손으로 고쳤다).

| 키 (`sim_scenes.<씬>`) | `r2` | `t1` |
|---|---|---|
| `solver` | `RecurDyn` | `Crisp` |
| `gripper.profile_file` | `config/functionbay_gripper_recurdyn.json` | `config/functionbay_gripper_crisp.json` |
| `motion.gravity_compensation` | `null` | 블록 (`kp: 20000.0`) |
| `motion.settle` | `{ quiet_sec: 0.6 }` | `{ quiet_sec: 2.5 }` — A-17 정지(최대 2.18 s)보다 길게 |

로더(`backend_profiles._apply_sim_scene`)가 고른 씬의 값을 공통 블록 위에 키 단위로 얹는다. 지키는 규칙:
**모든 씬이 같은 키를 정한다**('없다' 는 `null`), **같은 키를 공통 블록과 씬 양쪽에 적지 않는다**,
`sim_scene` 은 `sim_scenes` 에 있는 이름이어야 한다 — 어기면 로드 시점에 `ValueError` 다.

**씬 이름과 솔버를 그리퍼 규약 파일과 대조한다.** 규약 파일도 자기 `solver` · `scene` 을 들고 있어 로더가 대조하고,
어긋나면 **로드 시점에** `ValueError` 로 세운다 (`gripper/profile.py` 의
`_verify_solver`). 런타임까지 가면 증상이 **"그리퍼가 거의 안 움직인다"** 뿐이라
원인에 도달하기 어렵기 때문이다 — 도로 읽는 씬에 라디안을 보내면 `π/180` = **1.7 %** 만
움직이고 `effort` 도 안 올라 접촉으로도 안 잡힌다. ⚠️ **2026-10-20 까지 이 대조는 작동하지 않았다** —
로더가 `solver` 를 프로파일에 싣지 않아 늘 `None` 을 보고 건너뛰었다.

**시뮬레이터 씬과의 대조는 기동 시점에 한다** — 로봇 스택의 `readiness_gate` 가 시뮬레이터의 그리퍼
보고 축 수를 `sim_scene` 의 규약(`axis_count`)과 맞춰 보고, 다르면 종료 코드 2 로 끝나 launch 가 내려간다.

씬을 바꿀 때는 그 씬의 `kp` 와 `scene.*` 도 함께 본다. `Kp` 는 씬 · 빌드마다 다르다 —
`MMR-Build_260929` 에서 `t1` 20000 · `r2` 2000 이고, **`r1` 은 200** 이다. 지금 떠 있는 씬과 우리 선언이 맞는지는
`./scripts/functionbay/fb_gains.py` 가 `SolverConfig.json` 을 읽어 대조한다 (불일치면
종료 코드 1). 규약의 실측 근거:
[펑션베이_백엔드_설계.md](../../../../docs/backends/functionbay/펑션베이_백엔드_설계.md) §6.1a.

### `scene.file` 과 `scene.fixtures_file` 은 다른 것이다

| | 무엇이 들어 있나 | pose 는 어디서 | 발행 채널 |
|---|---|---|---|
| `file` | **움직이는** 물체의 이름·종류·크기 | 시뮬레이터 `/tf` | `/scene/objects` |
| `fixtures_file` | **안 움직이는** 물체 (구멍·트레이) — pose 까지 | **이 파일** | 없음 (라이브러리로 읽는다) |

벤더가 `static="false"` 인 body 만 TF 로 내보내므로 고정물은 **조회할 프레임이 아예
없다.** 그래서 pose 를 파일이 갖는다.

**`/scene/objects` 로 발행하지 않는다.** 그 채널은 조작 대상 전용이고 `SceneObject` 에는
고정물을 구분할 필드가 없다 (`fixture` 는 2026-09-01 에 삭제됐다) — 실으면 모든 소비자에게
peg 과 똑같이 보인다. 값이 상수라 에피소드마다 기록할 이유도 없다.

```python
from robot_control.scene.fixtures import load_fixtures
hole = load_fixtures('panda_functionbay')['peg_hole']
x, y, z = hole.entry_point()          # 구멍 입구 (panda_link0 기준)
```

명령줄로는 `./scripts/functionbay/fb_fixtures.py` (`--json` 지원). **ROS 도 시뮬레이터도
필요 없다.**

### `motion.velocity_scaling` — 아무것도 안 줬을 때의 바닥값

팔 이동 속도의 **전역 기본값**이다. 우선순위는 이렇다.

    이동 메서드의 인자  >  create_move_group_client(velocity_scaling=…)  >  프로파일  >  1.0

`create_move_group_client(node, backend='panda_functionbay')` 만 해도 프로파일 값이 실린다.
**블록을 생략하면 키를 아예 안 넘기므로** 코드 기본값(1.0)이 산다 — `0.0` 이나 `1.0` 을
돌려주면 "프로파일이 정했다"와 "안 정했다"를 구별할 수 없다.

> ⚠️ **트윈은 `backend=` 를 팩토리에 넘기지 않는다** — 설정 단계에서 값으로 펼친다
> (`MoveItConfig._expand_backend` → `client_kwargs()`). 새 `motion` 키를 더할 때는
> 그쪽도 함께 이어야 하며, 안 그러면 **프로파일에 적어도 트윈에만 안 먹는다.**

> ⚠️ **관절공간 계획에는 거의 안 먹는다.** MoveIt 이 스케일하는 것은 관절 속도이고 EE
> 경로 길이와 선형 관계가 아니다 — 실측(펑션베이 `ready` 복귀 430 mm): 1.0 → 0.2 로
> 5배 줄여도 EE 속도는 243 → 154 mm/s (1.6배)였다. 데카르트 구간은 267 → 54 mm/s 로
> 비례한다.

### `motion.gravity_compensation` — 처짐을 우리가 상쇄한다

중력 보상이 없는 백엔드(펑션베이)는 `실제 − 지령 = τ_g(q)/Kp` 로 처진다. `Kp` 를 씬
XML 이 알려 주므로(`<씬>__Manipulator_1_vm.xml`, t1·r2 모두 2000) **스트리밍하는 모든
명령점에 `−τ_g(q)/Kp` 를 더해** 상쇄한다.

```yaml
motion:
  gravity_compensation:
    urdf_package: panda_ftsensor_robotiq          # 벤더가 준 대상 로봇 기술
    urdf_relative_path: urdf/panda_ftsensor_robotiq.urdf
    kp: 2000.0
    # scale: 0.5        # 시뮬레이터가 일부만 보상할 때
```

**키가 없으면 보상하지 않는다** — mock·Isaac 은 컨트롤러가 중력을 잡으므로 없다.
**JGPC 전용**이며(스트리밍 경로에만 얹는다) `create_move_group_client()` 가 자동으로
구성한다.

> **벤더가 A-1 을 반영하면 이 블록을 지운다** — 안 지우면 이중 보정이다. 판별·절차:
> [gravity_compensation](../../../../docs/backends/functionbay/펑션베이_중력_보상.md) §5.

### `motion.settle` — 트윈이 이동 뒤 정착을 판정하는 기준

트윈의 이동 연산은 입력 `settle_timeout_sec` 를 받으면 실행 뒤 `ee_pose` 가 멈출 때까지 기다리고 결과에 `settled` · `goal_error` 를 싣는다. 그 판정 기준이 이 블록이다 — 지터 대역과 시뮬레이터의 멈춤은 백엔드의 성질이라 연산 입력으로 받지 않는다. 해석은 트윈 설정(`robot_twin.config.SettleConfig`)이 한다.

```yaml
motion:
  settle:
    timeout_sec: 0            # 입력을 생략했을 때의 대기 시간 (0 = 기다리지 않음)
    position_tol_m: 0.0002
    orientation_tol_rad: 0.002
    quiet_sec: 0.6            # 허용량 안에 머물러야 하는 시간
```

적은 키만 바꾸고 나머지는 코드 기본값(위 값)이다. **`quiet_sec` 는 시뮬레이터가 멈추는 시간보다 길어야 한다** — 짧으면 이동 중간의 멈춤을 정착으로 오판한다. 펑션베이 `t1` 은 A-17 정지가 최대 2.18 s 라 2.5 를 쓴다. 상세: [로봇_트윈_설계서.md](../../../../docs/twin/로봇_트윈_설계서.md) 6.7 "정착 대기".

> **~~`motion.sag_calibration_file`~~ 은 2026-09-11 에 삭제됐다.** 지점별로 잰 처짐
> 계수를 지령에 얹던 방식인데, 잰 지점 ±20 mm 에서만 유효했고 자세를 바꾸면 무효였다.
> 위 중력 보상이 작업 영역 전체를 덮으므로 대체했다 — **둘을 함께 켜면 이중 보정이다.**

### ⚠️ servo 출력 채널은 `servo.command_out_topic` 하나다

ros2_control 이 없는 백엔드는 servo 출력을 `servo_command_bridge` 가 받아 시뮬레이터로
옮긴다. 그 **다리의 입력은 정의상 servo 의 출력**이므로 키가 하나여야 한다.

한때 `simulator.servo_command_topic` 에 같은 값을 한 번 더 적어 두었다. launch 는 다리의
remap 을 그쪽에서, servo 파라미터를 `servo.command_out_topic` 에서 읽었으므로 **둘이
갈리면 servo 는 발행하고 다리는 못 받는다** — 증상은 "모션 키가 아무것도 안 한다" 뿐이고,
그것이 정확히 이 백엔드가 예전에 겪은 증상이라 원인을 못 가린다. 같은지 검사하는 곳도
없었다. 그래서 `simulator` 블록에서 뺐다.

**Isaac 도 이 키를 쓴다** (2026-12-11, teleop 레이블 통일 P1a) — 다만 뜻이 다르다. servo 가 JTC 입력
(`/panda_arm_controller/joint_trajectory`)에 직접 쓰지 않고 `/servo_node/joint_trajectory` 로 내며,
`servo_setpoint_recorder` 가 그것을 JTC 로 **relay** 하면서 `/servo_setpoints` 에 기록한다. JTC 입력은
재생 GUI · 추론기도 쓰므로 거기서 엿들으면 기록에 비-servo 명령이 섞이기 때문이다. 펑션베이는 다리
앞의 전용 토픽이 이미 있어 같은 노드가 구독만 더한다(탭).

### 값으로 표현 안 되는 것은 클래스에 둔다

`factory: <module>:<Class>` 를 적으면 그 클래스가 만들어진다. 없으면 값만 읽는
`Backend` 기본 구현이다 — **빈 하위 클래스를 만들지 않는다.**

| 백엔드 | 클래스 | 클래스가 하는 일 |
|---|---|---|
| `panda_isaac` | `IsaacBackend` | `servo.joint_source: commanded` 를 servo 의 `joint_topic` 으로 옮긴다 |
| `panda_functionbay` · `panda_mock` · `panda_mock_jgpc` | (기본) | 값만 다르다 |

한때 `FunctionbayBackend` 가 있었다 — servo 출력 형식을 바꾸고 `publish_joint_velocities`
를 끄는 클래스였다. 지금 그 둘은 **값에서 파생된다**: 형식은 `servo.command_out_type` 이
갖고, 딸려 오는 `publish_joint_*` 는 `_float64_multi_array_rule` 이 넣는다. 남은 코드가
없어 빈 하위 클래스가 되므로 지웠다.

**값 하나가 파라미터 하나로 안 갈 때**가 클래스의 자리다. 프로파일은 "무엇을 기준으로
삼는가"를 말하고 servo 는 "어느 토픽을 읽는가"를 받는데, 그 사이 변환은 값으로 적을 수
없다.

```python
from robot_control.backends import get_backend

backend = get_backend('panda_isaac')
client = backend.create_move_group_client(node)
params = backend.apply_servo_parameters(load_servo_params(...))
```

### `camera.source` — raw 를 어떻게 얻는가

| 값 | 뜻 | 뜨는 노드 | 백엔드 |
|---|---|---|---|
| `device` | 장치/파일에서 우리가 캡처한다 | `camera_node` (OpenCV) | `panda_mock` · `panda_mock_jgpc` |
| `compressed` | 시뮬레이터가 **압축만** 준다 | `image_transport/republish` | `panda_functionbay` |
| `native` | 시뮬레이터가 **raw 를 직접** 준다 | 없다 | `panda_isaac` |

launch 는 `create_raw_image_source_node(backend)` 하나만 부르고, **소비자는 어느 쪽이
떴는지 모른다** — `camera_image_topic` 만 구독한다. 스위치도 `enable_camera` 하나이며
그 기본값은 그 launch 의 **raw 소비자**에서 파생된다(뷰어를 켜면 디코더가 함께 뜬다).

**키 유무로 추론하지 않는 이유**는 `device` 와 `native` 가 둘 다 `image_topic` 만 갖기
때문이다. 설계: [docs/control/compressed_image_pipeline_design.md](../../../../docs/control/compressed_image_pipeline_design.md).

### 압축 카메라는 이름이 둘이다

펑션베이처럼 시뮬레이터가 **압축으로 발행**하면 `compressed_topic` 과 `image_topic` 이
모두 필요하다. 소비자가 갈리기 때문이다.

| 소비자 | 구독 | 근거 |
|---|---|---|
| 세션 구동 레코더 (`rdfp_image_recorder`) | **압축** | `input_format: mjpeg` 으로 JPEG 를 디코드 없이 ffmpeg 에 넘긴다 |
| 뷰어 (`image_viewer_node`) | raw | `sensor_msgs/Image` 만 구독한다 |

raw 는 `image_transport/republish` 가 **뷰어를 켤 때만** 만든다 — 되살리는 순간 압축으로
아낀 대역폭이 돌아오기 때문이다(0.27 → 9.2 MB/s, 36배).

**두 이름 다 이 파일에서만 온다.** 제어 계열 `panda_functionbay` 와 수집 계열
`rdfp_collect backend:=panda_functionbay` 가 같은 프로파일을 읽는다. 한때 제어 쪽이 `image_pipeline.yaml`
(OpenCV 카메라용)에서 `camera_image_topic` 을 가져와, 프로파일은 `/camera_image` 라고
적혀 있는데 실효값은 `/camera/image_raw` 였다 — 각 launch 안에서는 republish 출력과 뷰어
구독이 같은 값을 써서 **동작은 했고, 그래서 안 드러났다.**

> ⚠️ **서비스 구동 `image_recorder_node` 는 압축을 못 받는다.** 그것을 쓰는 launch 에서
> 뷰어를 끄면 raw 발행자가 사라져 **레코더가 조용히 0 프레임을 담는다.**
> 옛 `rdfp_panda_functionbay` 가 2026-09-08 까지 그 상태였다.

### `camera.resolution` / `camera.fps` — **정본이 없을 때만 적는다**

레코더는 CFR 이라 이 값이 곧 **영상의 시간축**이다. 어긋나면 오류가 아니라 재생
속도가 밀리므로 정본은 한 곳이어야 한다. 그래서 이 두 키는 **다른 곳에 정본이 없는
백엔드만** 갖는다.

| 백엔드 | 정본 | 프로파일에 적나 |
|---|---|:-:|
| `panda_mock` · `panda_mock_jgpc` | `image_pipeline.yaml` (OpenCV 카메라라 그 값이 카메라를 *정한다*) | ❌ |
| `panda_isaac` | `scene.file` = `isaac_scene.json` 의 `camera` 블록 (**시뮬레이터도 그것을 읽는다**) | ❌ |
| `panda_functionbay` | **여기** — 공유 정의 파일이 없다 | ✅ |

`rdfp_collect` 가 이 순서로 찾는다: `scene.file` 의 `camera` 블록 → 프로파일 →
`image_pipeline.yaml`. 계약은 `rdfp/recorder/tests/test_functionbay_recorder_wiring.py`
가 고정한다 (Isaac 은 프로파일에 **없어야** 한다는 것까지).

> ⚠️ **fps 는 소스 주기와 같아야 한다** — 레코더가 CFR 이라 어긋나면 오류 없이 재생 속도만
> 틀어진다. 2026-09-17 에 두 백엔드 모두 10 으로 맞췄다: 펑션베이 `fps: 10`(카메라 XML
> `Publish_Frequency` 10, 실측 9.54~9.60 Hz), Isaac `isaac_scene.json` `fps: 10`(시뮬레이터가
> 같은 값으로 `frameSkipCount` 5 를 쓴다). 펑션베이는 5 로 두었다가 영상이 1.9배 느리게 재생됐다.

### 경로는 패키지 share 기준이다

`controllers_file` / `scene.file` 은 `robot_control` 패키지 안의 상대 경로다. 설치본에서
해석되므로 **패키지 밖 파일은 넣을 수 없다.**

그래서 녹화 토픽 목록(`config/recording_topics*.list`)은 여기 없다 — 워크스페이스 루트에
있고 `record_rosbag.sh` 가 `RECORDING_TOPICS_FILE` 로, `dataset_config.yaml` 이
`topics_file` 로 읽는다. 옮기려면 파일 위치와 그 두 소비자를 함께 고쳐야 한다.

## 주의

**고친 뒤에는 `colcon build` 를 다시 돌린다.** 이 파일들은
`share/robot_control/config/backends/` 로 설치된 사본이 읽힌다 — 소스만 고치면
설치본이 낡은 채로 남아 "고쳤는데 안 바뀐다"가 된다.

**파일을 지웠을 때는 재빌드로 부족하다.** colcon 은 복사만 하고 없어진 파일을 치우지
않으므로 설치본에 그대로 남아 **지운 백엔드가 계속 보인다.** 설치본 쪽도 함께 지운다.

```bash
rm install/robot_control/share/robot_control/config/backends/<이름>.yaml
colcon build --packages-select robot_control
```

## `auto` 는 없다 — 백엔드에도, 모드에도

모든 프로파일은 **확정 모드**(`jtc` / `jgpc`)를 갖는다. 표가 있는 이유가 런타임 판별의
조용한 오판을 없애는 것인데, 표 안에 판별로 되돌아가는 항목을 두면 앞뒤가 안 맞기
때문이다. mock 계열이 스택 둘이라 예전엔 `auto` 였지만, 지금은 `panda_mock`(JTC)과
`panda_mock_jgpc`(JGPC)로 나뉘어 있다.

**`mode='auto'` 도 없다.** 프로파일에 없는 스택을 붙일 때는 `backend` 없이
`mode='jtc'`/`'jgpc'` 를 **명시한다.** `backend` 와 `mode` 를 둘 다 생략하면
`ValueError` 다.

`arm_command.mode` 에는 **폴백이 없다.** 프로파일이 빠뜨리면 짐작하지 않고 그 사실을
말한다.
