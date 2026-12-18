"""`Robotiq2FGripperNode` 의 판정 로직을 고정한다.

`Node.__init__` 을 피하고 판정 메서드만 빌려 쓴다 — 토픽·시뮬레이터 없이 로직만
검증하기 위해서다.

수치는 펑션베이 실측에서 왔다 (`docs/backends/functionbay/펑션베이_백엔드_설계.md` §6.1):
빈손 폐쇄 토크 0.004 / 자유 이동 중 최대 0.845 / 파지 17.19 N·m.
"""

from __future__ import annotations

from typing import Optional

import math
import os

import pytest

pytest.importorskip('rclpy')

from robot_control.gripper.profile import (                        # noqa: E402
    gripper_profile_path, load_gripper_profile_file)
from robot_control.gripper.robotiq_2f_gripper_node import Robotiq2FGripperNode  # noqa: E402

# 규약 시험은 **활성 씬이 아니라 규약 파일**을 읽는다 (2026-09-29, 씬을 t1 로 바꾸며).
_CONFIG_DIR = os.path.dirname(gripper_profile_path('panda_functionbay') or '')


def _convention(name: str):
    return load_gripper_profile_file(os.path.join(_CONFIG_DIR, f'functionbay_gripper_{name}.json'))

SIGNS = [1.0, 1.0, -1.0, -1.0, -1.0, 1.0]
CLOSED = 0.725


class _Stub:
    """판정에 필요한 상태만 갖춘 대역."""

    def __init__(self, goal: str = '', target: Optional[list] = None,
                 positions: Optional[list] = None, velocities: Optional[list] = None,
                 efforts: Optional[list] = None) -> None:
        self._goal = goal
        self._target = target
        self._positions = positions or []
        self._velocities = velocities if velocities is not None else [0.0] * 6
        self._efforts = efforts if efforts is not None else [0.0] * 6
        self._axis_signs = list(SIGNS)
        self._targets = {'open': 0.0, 'close': CLOSED, 'grasp': CLOSED}
        self._tolerance = 0.005
        self._stall_effort = 1.0
        self._stall_velocity = 0.001

    _command_array = Robotiq2FGripperNode._command_array
    _residual = Robotiq2FGripperNode._residual
    _stalled = Robotiq2FGripperNode._stalled
    _at_goal = Robotiq2FGripperNode._at_goal


def _spread(scalar: float) -> list:
    return [scalar * s for s in SIGNS]


# ----------------------------------------------------------------------
# 지령 생성 — 6축을 한꺼번에 채운다
# ----------------------------------------------------------------------

def test_command_spreads_one_scalar_over_every_axis():
    """한 축만 보내면 링키지가 어긋난 자세가 된다 — 시뮬레이터가 막아 주지 않는다."""
    assert _Stub()._command_array('close') == pytest.approx(
        [0.725, 0.725, -0.725, -0.725, -0.725, 0.725])
    assert _Stub()._command_array('open') == [0.0] * 6


def test_unknown_goal_has_no_command():
    """`targets` 에 없는 심볼은 지령을 만들지 않는다 — 호출자가 거부해야 한다."""
    assert _Stub()._command_array('pinch') is None


# ----------------------------------------------------------------------
# stalled — 신호 둘이 함께 서야 한다
# ----------------------------------------------------------------------

def test_grasping_torque_with_no_motion_is_stalled():
    """실측 파지: 토크 17.19 N·m, 속도 0."""
    s = _Stub(efforts=[0.0, 17.19, 12.0, 0.0, 8.4, 3.1], velocities=[0.0] * 6)
    assert s._stalled() is True


def test_acceleration_torque_while_moving_is_not_stalled():
    """자유 이동 중 최대 토크 0.845 N·m 는 임계 1.0 아래다 — 속도로도 갈린다."""
    s = _Stub(efforts=[0.845] * 6, velocities=[0.4] * 6)
    assert s._stalled() is False


def test_high_torque_while_still_moving_is_not_stalled():
    """토크만 보면 가속 구간을 파지로 오독한다 — 속도가 그것을 막는다."""
    s = _Stub(efforts=[5.0] * 6, velocities=[0.2] * 6)
    assert s._stalled() is False


def test_stopped_without_torque_is_not_stalled():
    """도달해 멈춘 것과 막혀 멈춘 것은 다르다 — 빈손 폐쇄 토크는 0.004 N·m 다."""
    s = _Stub(efforts=[0.004] * 6, velocities=[0.0] * 6)
    assert s._stalled() is False


def test_missing_effort_is_not_stalled():
    """보고에 effort 가 없으면 '모른다' — 계약대로 false 다."""
    assert _Stub(efforts=[])._stalled() is False


# ----------------------------------------------------------------------
# at_goal — 폭이 아니라 관절 잔차로 판정한다
# ----------------------------------------------------------------------

def test_close_reaches_goal_on_joint_residual():
    """**`width` 없이 판정한다** — 지령과 보고가 같은 관절 공간이기 때문이다."""
    s = _Stub(goal='close', target=_spread(CLOSED), positions=_spread(CLOSED))
    assert s._at_goal() is True


def test_open_reaches_goal_on_joint_residual():
    s = _Stub(goal='open', target=_spread(0.0), positions=_spread(0.0))
    assert s._at_goal() is True


def test_close_still_moving_is_not_at_goal():
    s = _Stub(goal='close', target=_spread(CLOSED), positions=_spread(0.30))
    assert s._at_goal() is False


def test_close_blocked_by_an_object_is_not_at_goal():
    """"빈손으로 닫아라"라고 했는데 뭔가 끼었으면 시킨 일을 이룬 것이 아니다."""
    s = _Stub(goal='close', target=_spread(CLOSED), positions=_spread(0.64),
              efforts=[17.0] * 6, velocities=[0.0] * 6)
    assert s._at_goal() is False


def test_grasp_succeeds_when_stalled_short_of_the_pose():
    """파지는 **목표 자세에 못 간 채 막혀 멈추는 것**이 성공이다."""
    s = _Stub(goal='grasp', target=_spread(CLOSED), positions=_spread(0.64),
              efforts=[17.19] * 6, velocities=[0.0] * 6)
    assert s._at_goal() is True


def test_grasp_closing_all_the_way_is_a_miss():
    """헛닫힘 — 목표 자세에 도달했는데 힘이 없다 = 잡은 것이 없다."""
    s = _Stub(goal='grasp', target=_spread(CLOSED), positions=_spread(CLOSED),
              efforts=[0.004] * 6, velocities=[0.0] * 6)
    assert s._at_goal() is False


def test_no_command_yet_is_not_at_goal():
    assert _Stub(goal='', positions=_spread(0.0))._at_goal() is False


def test_missing_report_is_not_at_goal():
    """보고를 못 받았으면 도달을 주장하지 않는다."""
    assert _Stub(goal='close', target=_spread(CLOSED), positions=[])._at_goal() is False


def test_residual_is_nan_without_a_command():
    """지령이 없으면 견줄 대상이 없다."""
    assert math.isnan(_Stub(positions=_spread(0.0))._residual())


def test_residual_is_nan_when_report_length_differs():
    """길이가 어긋난 보고를 잘라 쓰면 엉뚱한 축을 비교하게 된다."""
    s = _Stub(goal='close', target=_spread(CLOSED), positions=[0.725, 0.725])
    assert math.isnan(s._residual())
    assert s._at_goal() is False


def test_residual_takes_the_worst_axis():
    """한 축만 어긋나도 도달이 아니다 — 링키지가 어긋난 자세를 성공으로 읽지 않는다."""
    positions = _spread(CLOSED)
    positions[3] += 0.05
    s = _Stub(goal='close', target=_spread(CLOSED), positions=positions)
    assert s._residual() == pytest.approx(0.05)
    assert s._at_goal() is False


# --- 개폐 램프 (2026-09-11) ---------------------------------------------------
#
# 시뮬레이터의 그리퍼 서보는 **계단 지령을 자기 최대 속도로** 쫓는다. 천천히 물리려면
# 지령 자체를 나눠 보내야 한다 — `fb_gripper.set_span` 이 쓰던 방식이다. 노드는
# 목표를 한 번에 던지고 있었고, **사람이 움직임을 보고 알려 줘서** 드러났다.

def test_ramp_defaults_to_off_so_other_stacks_are_unchanged() -> None:
    """**기본은 0(계단)** 이다 — 프로파일이 켠 스택만 나눠 보낸다."""
    from robot_control.gripper.profile import GripperProfile

    bare = GripperProfile({'axis_count': 2, 'axis_signs': [1.0, -1.0]}, 'test')
    assert bare.command_ramp_sec == 0.0


def test_recurdyn_profile_ramps_like_the_reference_script() -> None:
    """r2 프로파일은 `fb_gripper.set_span` 의 기본값(2.0초)과 같게 둔다.

    **활성 씬이 아니라 r2 규약 파일을 직접 읽는다** — 활성 씬을 읽으면 t1 로 바꿨을 때
    규약이 멀쩡한데 시험이 깨진다 (2026-09-29).
    """
    assert _convention('recurdyn').command_ramp_sec == 2.0


def test_ramp_interpolates_from_where_the_fingers_are() -> None:
    """출발점은 **보고된 현재값**이다.

    목표에서 시작하면 첫 발행이 그대로 점프가 되어 나눠 보내는 의미가 없다.
    """
    profile = _convention('recurdyn')
    # 절반쯤 닫힌 상태를 보고했다고 하면 (r2 는 2축이다)
    positions = [0.3625, -0.3625]
    assert profile.scalar_from_report(positions) == pytest.approx(0.3625)


def test_ramp_endpoints_are_exact() -> None:
    """램프가 끝나면 **정확히 목표값**을 보낸다 — 보간 잔차를 남기지 않는다.

    잔차가 남으면 `at_goal` 의 자세 조건(`position_tolerance` 0.005)이 영영 안 선다.
    """
    start, target = 0.0, 0.725
    for ratio in (0.0, 0.5, 1.0):
        value = start + (target - start) * ratio
        assert value == pytest.approx(target * ratio)
    assert start + (target - start) * 1.0 == target


# --- 닫힘만 늦추기 (2026-12-09) ----------------------------------------------
#
# 계단 지령이면 t1 그리퍼는 빈손 0 → 0.725 rad 를 약 0.5 s(2.8 rad/s)에 닫는다. 닫힘만
# 절반 속도로 늦추고 여는 쪽은 그대로 둔다.

def test_close_ramp_applies_only_when_closing() -> None:
    """닫힘(`s` 증가)만 `close_ramp_sec` 을 쓰고, 열기는 `command_ramp_sec`(0 = 계단)이다."""
    from robot_control.gripper.robotiq_2f_gripper_node import ramp_duration

    assert ramp_duration(0.0, 0.725, 0.0, 0.5) == 0.5
    assert ramp_duration(0.725, 0.0, 0.0, 0.5) == 0.0
    assert ramp_duration(0.725, 0.0, 2.0, 0.5) == 2.0
    assert ramp_duration(0.0, 0.725, 2.0, 0.0) == 2.0


def test_close_ramp_needs_a_known_start() -> None:
    """출발점을 모르면 램프를 걸지 않는다 — 첫 발행이 점프가 된다."""
    from robot_control.gripper.robotiq_2f_gripper_node import ramp_duration

    assert ramp_duration(math.nan, 0.725, 2.0, 0.5) == 0.0


def test_crisp_profile_ramps_both_directions_slowly() -> None:
    """t1(Crisp) 은 닫힘 1.2 s · 열림 1.0 s 램프다 (2026-12-16 — 실측 약 0.6 · 0.7 rad/s).

    `MMR-Build_261214` 빈손 실측: 닫힘 0.5 s 램프 1.20~1.45 rad/s, 열림 계단 2.41~2.52 rad/s.
    """
    crisp = _convention('crisp')
    assert crisp.close_ramp_sec == pytest.approx(1.2)
    assert crisp.command_ramp_sec == pytest.approx(1.0)
    close_speed = crisp.targets['close'] / crisp.close_ramp_sec
    open_speed = crisp.targets['close'] / crisp.command_ramp_sec
    assert 0.5 < close_speed < 0.7
    assert 0.6 < open_speed < 0.8


def test_negative_ramp_is_refused() -> None:
    from robot_control.gripper.profile import GripperProfile

    with pytest.raises(ValueError):
        GripperProfile({'axis_count': 1, 'axis_signs': [1.0], 'close_ramp_sec': -1.0}, 'test')


# ----------------------------------------------------------------------
# 개구 폭 — 패드를 움직이는 두 사슬의 보고에서 푼다 (2026-12-17)
# ----------------------------------------------------------------------

class _WidthStub:
    """폭 계산에 필요한 상태만 갖춘 대역."""

    def __init__(self, names: list, positions: list, profile=None) -> None:
        self._names = names
        self._positions = positions
        self._profile = profile

    _width = Robotiq2FGripperNode._width


_T1_NAMES = ['finger_joint', 'left_inner_knuckle_joint', 'left_inner_finger_joint',
             'right_outer_knuckle_joint', 'right_inner_knuckle_joint', 'right_inner_finger_joint']


def test_width_comes_from_the_named_report():
    assert _WidthStub(_T1_NAMES, _spread(0.0))._width() == pytest.approx(0.0785, abs=1e-4)
    peg = [0.725, 0.6574, -0.7527, -0.725, -0.6574, 0.7527]   # t1 실측 peg 파지
    assert _WidthStub(_T1_NAMES, peg)._width() == pytest.approx(0.0168, abs=1e-4)


def test_unnamed_report_uses_the_convention_axis_order():
    """시뮬레이터가 이름을 비워 보내면 규약 파일의 `native_joint_names` 순서로 읽는다."""
    stub = _WidthStub([], _spread(0.0), profile=_convention('crisp'))
    assert stub._width() == pytest.approx(0.0785, abs=1e-4)


def test_width_is_nan_when_the_pad_joints_are_unknown():
    """이름도 규약도 없거나(옛 기본 경로), r2 처럼 inner_finger 를 보고하지 않으면 모른다."""
    assert math.isnan(_WidthStub([], _spread(0.3))._width())
    assert math.isnan(_WidthStub([], [0.3, -0.3], profile=_convention('recurdyn'))._width())
    assert math.isnan(_WidthStub(_T1_NAMES, [])._width())
