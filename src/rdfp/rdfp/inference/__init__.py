"""inference — 학습한 ACT 정책을 로봇 스택에서 돌리는 추론 노드(P1).

설계: docs/learning/추론기_배치_스택_구성.md, 앙상블: docs/learning/Temporal_Ensembling_설명.md.

모듈 경계:

- ``planner`` · ``observation`` · ``checkpoint`` 는 **ROS 도 torch 도 import 하지 않는다** —
  시스템 파이썬에서 시험이 돈다.
- ``policy_runner`` 만 torch · lerobot 을 쓴다. 학습 venv(rdfp-train)의 site-packages 를
  ``PYTHONPATH`` 끝에 붙여야 import 된다(``scripts/run_act_inference.sh``).
- ``act_inference_node`` 가 ROS 쪽이다.
"""
