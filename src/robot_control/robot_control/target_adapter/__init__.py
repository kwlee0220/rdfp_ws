"""목표 timestamp 가 붙은 관절 목표 열을 컨트롤러 명령으로 바꾸는 어댑터 (추론기 P2).

* :mod:`.core` — ROS 없이 시험하는 순수 계산(지난 점 제외 · 관절 한계 클램핑 · 속도 상한 ·
  직전 명령 기억).
* :mod:`.node` — ``joint_target_adapter_node``. 입력을 JTC 다점 궤적으로 넘기고, 비활성이 되면
  팔을 세운다.

설계: docs/learning/추론기_배치_스택_구성.md §4.
"""
