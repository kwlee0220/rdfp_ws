# GripperNode 설계 — 2026-09-02 전환 기록

> **이력 문서다 — 갱신하지 않는다.** 현행 정본: [../../control/gripper_node_design.md](../../control/gripper_node_design.md). 2026-12-09 에 정본의 §7 「현행 구현과 무엇이 다른가」와 §8 「반영 범위」를 그대로 옮겼다. 여기서 "현행"은 2026-09-02 전환 **이전** 구현(`label` · `position` · `GripperActionState` · `gripper_control_node`)을 가리킨다.

## 1. 전환 전 구현과 무엇이 다른가

| | 현행 | 이 설계 |
|---|---|---|
| 명령 필드 | `label` | **`goal`** |
| 상태 폭 | `position` | **`width`** (이름이 관절값처럼 보이던 문제) |
| 상태 목표 | 없음 | **`goal` 추가** — 상태가 자기 완결적이 된다 |
| 성공 여부 | 없음 (이벤트 메시지에만, 위치 기준) | **`at_goal`** — **의도** 기준, 매 주기 재평가 |
| 힘 | `GripperState.effort` | **제거** (§2.4) |
| 이벤트 메시지 | `GripperActionState` (표준) | **표준에서 제거.** 필요하면 구현 내부 사정으로 |
| 상태 발행자 | `gripper_state_publisher` (`/joint_states` 파생) | **`GripperNode` 가 직접** |

`GripperActionState` 를 표준에서 빼는 이유는 `GripperState` 와 **`status` 를 뺀 전부가 겹치기 때문**이다. 같은 사실을 다른 이름(`position`/`width`)으로 두 채널이 실으면 소비자가 어느 쪽을 믿을지 모르고, 하나는 이벤트·하나는 주기라 **값이 어긋나는 구간이 반드시 생긴다.**

---

## 2. 반영 범위

**코드·설정은 반영됐다 (2026-09-02).** 문서 일부가 남는다.

| 대상 | 할 일 |
|---|---|
| 메시지 | ✅ `GripperCommand.goal`, `GripperState` 재정의. `GripperActionState` 는 **삭제** |
| 노드 | ✅ `GripperActionNode` (`gripper_action_node`) — mock·Gazebo·Isaac. ✅ `Robotiq2FGripperNode` (`robotiq_2f_gripper_node`) — 펑션베이. 구 `gripper_control_node`·`gripper_state_publisher` 제거 |
| DB | ✅ `gripper_cmds.goal`, `gripper_states` 를 `goal`/`width`/`stalled`/`at_goal` 로 재정의. `gripper_action_states` 테이블 삭제 (`drop.sql` 은 구 DB 정리용으로 남겼다) |
| writer/reader | ✅ `gripper_command`·`gripper_state` 갱신, `gripper_action_state` 삭제 |
| 트윈 | ✅ `gripper_state`(`/gripper_states`) 로 이전. **완료 판정을 세대→`at_goal` 로 바꿨다** — 주기 발행 채널에서 "갱신됨"은 "끝남"이 아니다 |
| 설정 | ✅ `config/recording_topics.list` (`/gripper_cmds`·`/gripper_states`), 트윈 YAML 2개 |
| 문서 | ✅ 전 범위 반영. 구 `GripperControlNode_Guide.md` 는 **삭제**했다 — 설명하던 노드·메시지가 전부 없어졌고, 남은 소비자 관점은 §5 로 옮겼다 |

**전 구간이 breaking change 다.** 옛 bag·DB 는 이전 필드명으로 남으므로 reader 에 호환 경로를 둘지 결정해야 한다.
