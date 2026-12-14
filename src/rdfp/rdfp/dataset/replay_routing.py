"""시뮬레이터 재생에서 녹화 토픽을 어디로 보낼지 정하는 순수 함수들.

``replay-gui`` 가 쓴다. ROS 를 import 하지 않아 그대로 시험한다.

* **카메라** — 녹화 토픽 이름으로 다시 내면 라이브 시뮬레이터 카메라와 겹친다(펑션베이는
  타입까지 달라 연결도 안 된다). 그래서 접두사 아래 다른 이름으로 낸다.
* **관절** — 녹화된 ``/joint_states`` 는 *측정값*이라 라이브 스택의 ``/joint_states`` 에
  섞으면 상태 추정을 망친다. 팔 명령 채널로 돌린다(``JointCommandSink``). 관절-계획을
  고르면 실측 대신 학습 레이블과 같은 ``plan(τ)`` 로 몬다(``PlanReplayer``). ``plan-exec`` 는
  연산마다 실행 궤적(L2)을 수집 때의 실행기에 통째로 넘긴다(``PlanExecReplayer``).
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np


#: 팔 명령으로 돌리는 녹화 토픽.
JOINT_STATES_TOPIC = '/joint_states'

#: 재생 카메라를 낼 접두사.
DEFAULT_REPLAY_IMAGE_PREFIX = '/replay'

_TRANSPORT_SUFFIXES = ('/compressed', '/compressedDepth', '/theora')


def replay_image_topic(topic: str, prefix: str = DEFAULT_REPLAY_IMAGE_PREFIX) -> str:
    """녹화 카메라 토픽을 재생 토픽 이름으로 바꾼다.

    image_transport 접미사(``/compressed`` 등)는 떼어 낸다 — 재생은 ``sensor_msgs/Image``
    로 나가므로 이름에 ``compressed`` 가 남으면 타입을 오해하게 된다.

    >>> replay_image_topic('/camera_image_aligned/compressed')
    '/replay/camera_image_aligned'
    >>> replay_image_topic('/isaac/camera/image_raw')
    '/replay/isaac/camera/image_raw'
    """
    name = '/' + topic.strip().strip('/')
    for suffix in _TRANSPORT_SUFFIXES:
        if name.endswith(suffix) and len(name) > len(suffix):
            name = name[:-len(suffix)]
            break
    prefix = prefix.strip().rstrip('/')
    if not prefix:
        return name
    if not prefix.startswith('/'):
        prefix = '/' + prefix
    return prefix + name


def to_bgr(pixels: np.ndarray, pixel_format: str) -> np.ndarray:
    """디코드된 픽셀 배열을 화면용 BGR 로 바꾼다.

    Raises:
        ValueError: 모르는 ``pixel_format``.
    """
    if pixel_format == 'bgr8':
        return pixels
    if pixel_format == 'rgb8':
        return np.ascontiguousarray(pixels[..., ::-1])
    if pixel_format == 'bgra8':
        return np.ascontiguousarray(pixels[..., :3])
    if pixel_format == 'rgba8':
        return np.ascontiguousarray(pixels[..., 2::-1])
    if pixel_format == 'mono8':
        gray = pixels if pixels.ndim == 2 else pixels[..., 0]
        return np.ascontiguousarray(np.repeat(gray[..., None], 3, axis=2))
    raise ValueError(f'unsupported pixel_format {pixel_format!r}')


def joint_goal(names: Sequence[str], positions: Sequence[float],
               arm_joints: Sequence[str]) -> Optional[dict[str, float]]:
    """``{팔 관절: 값}`` — 시작 자세로 옮길 때 MoveGroup 에 줄 목표. 하나라도 없으면 ``None``.

    팔 관절만 넣는다 — 그룹 밖 관절(손가락)을 섞으면 계획이 실패한다.
    """
    if len(names) != len(positions):
        return None
    index = {str(n): i for i, n in enumerate(names)}
    if any(j not in index for j in arm_joints):
        return None
    return {j: float(positions[index[j]]) for j in arm_joints}


#: 팔을 무엇으로 모는가 — 끔(토픽을 그대로 발행) / 실측(``/joint_states``) / 관절-계획을
#: 50 Hz 로 평가 / 관절-계획의 실행 궤적을 수집 때 실행기로.
ARM_SOURCE_OFF = 'off'
ARM_SOURCE_MEASURED = 'measured'
ARM_SOURCE_PLAN = 'plan'
ARM_SOURCE_PLAN_EXEC = 'plan-exec'
ARM_SOURCES = (ARM_SOURCE_OFF, ARM_SOURCE_MEASURED, ARM_SOURCE_PLAN, ARM_SOURCE_PLAN_EXEC)


def arm_from_plan(arm_source: str) -> bool:
    """팔 명령이 DB 의 실행 궤적에서 오는가 (``plan`` · ``plan-exec``) — 토픽 선택과 무관하다."""
    return arm_source in (ARM_SOURCE_PLAN, ARM_SOURCE_PLAN_EXEC)


def arm_is_driven(arm_source: str, topics: Sequence[str]) -> bool:
    """이 재생이 팔 명령 채널로 팔을 모는가.

    실측은 ``/joint_states`` 를 골랐을 때만이고, 관절-계획은 토픽 선택과 무관하다(DB 의
    실행 궤적에서 온다). 팔을 모는 동안에는 **servo 를 켜지 않는다** — servo 는 명령이
    없어도 팔을 끌고 가며(Isaac 실측 분당 10°) 같은 컨트롤러 토픽을 두고 싸운다.

    Raises:
        ValueError: 모르는 ``arm_source``.
    """
    if arm_source not in ARM_SOURCES:
        raise ValueError(f'arm_source must be one of {list(ARM_SOURCES)}, got {arm_source!r}')
    if arm_from_plan(arm_source):
        return True
    return arm_source == ARM_SOURCE_MEASURED and JOINT_STATES_TOPIC in topics


__all__ = ['ARM_SOURCES', 'ARM_SOURCE_MEASURED', 'ARM_SOURCE_OFF', 'ARM_SOURCE_PLAN',
           'ARM_SOURCE_PLAN_EXEC', 'DEFAULT_REPLAY_IMAGE_PREFIX', 'JOINT_STATES_TOPIC',
           'arm_from_plan', 'arm_is_driven', 'joint_goal',
           'replay_image_topic', 'to_bgr']
