"""이미지 구독 QoS — 발행자의 reliability 를 따른다.

레코더(`rdfp_image_recorder`)와 뷰어(`image_viewer_node` · `rdfp_image_viewer`)가 함께 쓴다.
제어 계층에 두는 것은 뷰어가 여기 있고 상위 계층(`rdfp`)을 import 할 수 없기 때문이다.

**왜 발행자를 따르는가** (상세: docs/backends/isaac/isaac_카메라_프레임_손실_조사.md):

1. 큰 raw 이미지를 BEST_EFFORT 로 받으면 전송 중에 빠진 샘플을 되찾지 못한다. Isaac 640x480 RGB
   (0.9 MB)를 BEST_EFFORT 로 받으니 16~50 %, RELIABLE 로 받으니 100 % 였다 (2026-12-01~02 실측).
2. 그렇다고 RELIABLE 로 일괄 고정하면 BEST_EFFORT 로 발행하는 카메라(`camera_node` ·
   `rdfp_camera_node`)와 QoS 가 맞지 않아 연결 자체가 안 된다 — 오류 없이 0 프레임이 된다.
"""
from __future__ import annotations

from typing import Any

from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

RELIABILITY_AUTO = 'auto'
RELIABILITY_RELIABLE = 'reliable'
RELIABILITY_BEST_EFFORT = 'best_effort'
RELIABILITY_SETTINGS = (RELIABILITY_AUTO, RELIABILITY_RELIABLE, RELIABILITY_BEST_EFFORT)


def choose_reliability(setting: str, publishers: list) -> str:
    """구독 reliability 를 정한다 — `reliable` 또는 `best_effort`.

    `auto` 는 **발행자가 모두 RELIABLE 일 때만** RELIABLE 로 받는다. 하나라도 BEST_EFFORT 이거나
    알 수 없거나 발행자가 없으면 BEST_EFFORT 다. 명시값은 그대로 쓴다.
    """
    if setting != RELIABILITY_AUTO:
        return setting
    if publishers and all(p == RELIABILITY_RELIABLE for p in publishers):
        return RELIABILITY_RELIABLE
    return RELIABILITY_BEST_EFFORT


def ready_to_subscribe(setting: str, publishers: list) -> bool:
    """지금 구독을 걸어도 되는가.

    명시값(`reliable` · `best_effort`)은 발행자와 무관하므로 바로 건다. `auto` 는 **발행자가 보일
    때까지** 미룬다 — 발행자 없이 정하면 `choose_reliability` 가 BEST_EFFORT 를 골라 그대로 굳는다.
    구독 뒤에 RELIABLE 발행자가 나타나도 다시 정하지 않기 때문이다(2026-12-07, 레코더가 타입을
    미리 아는 `mjpeg` 경로에서 실제로 그렇게 BEST_EFFORT 로 굳었다).
    """
    return setting != RELIABILITY_AUTO or bool(publishers)


def image_qos(reliability: str, depth: int) -> QoSProfile:
    """KEEP_LAST(`depth`) · VOLATILE 에 reliability 를 정한 이미지 구독 프로파일."""
    profile = QoSProfile(depth=depth)
    profile.history = qos_profile_sensor_data.history
    profile.durability = qos_profile_sensor_data.durability
    profile.reliability = (ReliabilityPolicy.RELIABLE if reliability == RELIABILITY_RELIABLE
                           else ReliabilityPolicy.BEST_EFFORT)
    return profile


def publisher_reliabilities(node: Any, topic: str) -> list:
    """`topic`(상대 이름이면 노드 기준으로 푼다) 발행자들의 reliability 이름 목록."""
    out = []
    for info in node.get_publishers_info_by_topic(node.resolve_topic_name(topic)):
        policy = getattr(getattr(info, 'qos_profile', None), 'reliability', None)
        if policy == ReliabilityPolicy.RELIABLE:
            out.append(RELIABILITY_RELIABLE)
        elif policy == ReliabilityPolicy.BEST_EFFORT:
            out.append(RELIABILITY_BEST_EFFORT)
        else:
            out.append('unknown')
    return out


def validate_setting(setting: str) -> str:
    """`image_reliability` 파라미터 값을 검사한다."""
    if setting not in RELIABILITY_SETTINGS:
        raise ValueError(f'image_reliability must be one of {RELIABILITY_SETTINGS}, got {setting!r}')
    return setting


__all__ = ['RELIABILITY_AUTO', 'RELIABILITY_BEST_EFFORT', 'RELIABILITY_RELIABLE', 'RELIABILITY_SETTINGS',
           'choose_reliability', 'image_qos', 'publisher_reliabilities', 'ready_to_subscribe',
           'validate_setting']
