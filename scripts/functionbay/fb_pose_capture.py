#!/usr/bin/env python3
"""실 로봇에서 기록한 **관절값을 시뮬레이터 팔에 그대로 보내고** 자세마다 카메라 사진을 찍는다.

카메라 보정 시연 설계 §9.6 의 4 — **같은 자세 재현 시험**이다. hand-eye 캘리브레이션
(`ETRI-Sim2Real_tools/hand_eye_calib.py`)으로 구한 카메라를 XML 에 넣고 앱을 다시 띄운
뒤 이 스크립트를 돌리면, 실 사진과 시뮬레이터 사진에서 **그리퍼가 같은 자리에 찍히는지**
로 "카메라가 로봇에 대해 맞았는가"를 본다. 판 · 탁자 같은 장면 모델과 무관하므로 남은
오차가 카메라 탓인지 장면 탓인지 가를 수 있다.

**입력은 `hand_eye_calib.py` 의 poses JSON 그대로다** — `poses[].joints`(7개, rad, 또는
`{"panda_joint1": ...}`)와 `poses[].image`(실 사진, 이 JSON 기준 상대경로)를 읽는다.
`flange_pose` 만 있는 자세는 IK 가 없어 건너뛴다.

**순서** (팔을 움직이는 스크립트의 공통 규칙 — `fb_ready.goto_ready()`)

1. 그리퍼를 열고 `ready` 로 간다. 시뮬레이터 그리퍼는 열린 채로 둔다 — 실 로봇은 표적을
   물고 있지만 시뮬레이터에는 표적이 없고, 닫으면 손가락이 이미지에서 다르게 보일 뿐
   비교 대상(그리퍼 몸체 · 손끝 위치)은 같다.
2. 자세마다: 관절공간 직선으로 램프(`--speed` rad/s, 최소 `--min-ramp` 초) → 같은 지령을
   계속 내며 **보고가 멈출 때까지** 기다림 → 그 뒤에 도착한 카메라 프레임 한 장을 저장.
3. 끝나면 `ready` 로 돌아간다(`--no-return` 으로 끈다).

**지령에는 중력 보상을 얹는다**(`fb_ready.compensated` — t1 씬). 기록하는 `joints_actual`
은 시뮬레이터 보고값이고, 지령과의 차이가 `error_max_rad` 다.

**정착 판정은 고정 대기가 아니다** — 보고가 `STILL_SEC` 동안 `STILL_RAD` 안에 머물러야
한다. 시뮬레이터 주기적 정지(체크리스트 A-17) 중에는 보고가 안 오므로, 최근 보고가 끊긴
구간은 멈춤으로 세지 않는다. 카메라 프레임도 정착 시점 **뒤에 받은** 것만 쓴다.

**안전 확인**(움직이기 전, 전 자세): URDF 관절 한계 밖이면 거부, `panda_joint6` 이 하한
(손목 특이점) 0.1 rad 안이면 경고, FK 로 구한 손끝(`panda_link7` + 0.30 m)이 탁자면
(베이스 z = 0) 아래면 거부, 30 mm 안이면 경고. 거부는 `--force` 로 넘긴다. 자기충돌 ·
물체 충돌은 보지 않는다 — 자세 사이 경로가 걱정되면 `--via-ready` 로 매번 `ready` 를
거친다.

    ./fb_pose_capture.py poses.json --dry-run            # ROS 없이 계획과 안전 확인만
    ./fb_pose_capture.py poses.json                      # 전 자세
    ./fb_pose_capture.py poses.json --indices 0,3,5-7 --via-ready

출력(`--out-dir`, 기본 `misc/fb_camera_calib/pose_replay_<timestamp>/`):
``sim_<번호>.jpg`` · 실 사진과 크기 비율이 같으면 ``blend_<번호>.jpg``(반반 겹침) ·
``pose_replay.json``(자세별 실 사진 · 시뮬레이터 사진 · 지령 · 실제 관절값 · 정착 여부).
Ctrl-C 로 멈춰도 그때까지 찍은 것은 기록한다.

**먼저 확인할 것**: 시뮬레이터 · 솔버 · `ros_tcp_endpoint` 가 떠 있고 `/scene/start` 뒤
차트가 끝났다(`fb_wait_chart.py`). 차트 도중에 지령을 보내면 차트가 끊긴다.
"""
from __future__ import annotations

from typing import Optional

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

WS = Path(__file__).resolve().parents[2]
ARM = [f'panda_joint{i}' for i in range(1, 8)]
# fb_ready.LIMITS 와 같다(그쪽은 rclpy 를 import 하므로 --dry-run 에서 쓰려고 복사한다).
LIMITS = {
    'panda_joint1': (-2.9671, 2.9671), 'panda_joint2': (-1.8326, 1.8326),
    'panda_joint3': (-2.9671, 2.9671), 'panda_joint4': (-3.1416, 0.0873),
    'panda_joint5': (-2.9671, 2.9671), 'panda_joint6': (-0.0873, 3.8223),
    'panda_joint7': (-2.9671, 2.9671)}
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
# Franka modified DH (a, d, alpha). panda_link7 까지 — 벤더 URDF 와 1e-11 m 안에서 같다.
PANDA_DH = [(0.0, 0.333, 0.0), (0.0, 0.0, -math.pi / 2), (0.0, 0.316, math.pi / 2),
            (0.0825, 0.0, math.pi / 2), (-0.0825, 0.384, -math.pi / 2),
            (0.0, 0.0, math.pi / 2), (0.088, 0.0, math.pi / 2)]
# panda_link7 z 축 위의 점(m). Robotiq 2F-85 장착면 0.130, 파지 중심(grasp_center) 0.256,
# 손끝은 파지 중심에서 약 44 mm 더 — grasp_center_frame.md.
TOOL_POINTS = {'flange': 0.107, 'gripper_base': 0.130, 'grasp_center': 0.256,
               'fingertip': 0.300}
TABLE_Z = 0.0
TABLE_WARN_M = 0.03
JOINT6_WARN_RAD = 0.1

RATE_HZ = 50.0
STILL_SEC = 1.0
STILL_RAD = 2e-4
REPORT_GAP_SEC = 0.2
DEFAULT_CAMERA_TOPIC = '/camera_image/compressed'


def _dh(a: float, d: float, alpha: float, theta: float) -> np.ndarray:
    """modified DH 한 마디: RotX(alpha) · TransX(a) · RotZ(theta) · TransZ(d)."""
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa],
                     [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1]])


def link7_pose(joints: list[float]) -> np.ndarray:
    """로봇 베이스(panda_link0) 기준 panda_link7 자세(4×4)."""
    transform = np.eye(4)
    for (a, d, alpha), q in zip(PANDA_DH, joints):
        transform = transform @ _dh(a, d, alpha, q)
    return transform


def tool_points(joints: list[float]) -> dict[str, list[float]]:
    """TOOL_POINTS 의 베이스 기준 위치."""
    transform = link7_pose(joints)
    return {name: (transform[:3, 3] + transform[:3, 2] * z).tolist()
            for name, z in TOOL_POINTS.items()}


def parse_joints(value) -> list[float]:
    """7개 리스트 또는 관절 이름 dict 를 ARM 순서 리스트로 바꾼다."""
    if isinstance(value, dict):
        missing = [j for j in ARM if j not in value]
        if missing:
            raise ValueError(f'missing joints: {missing}')
        value = [value[j] for j in ARM]
    joints = [float(v) for v in value]
    if len(joints) != 7 or not all(math.isfinite(v) for v in joints):
        raise ValueError(f'expected 7 finite joint values, got {value}')
    return joints


def parse_indices(text: Optional[str]) -> Optional[list[int]]:
    """'0,3,5-7' 을 [0, 3, 5, 6, 7] 로."""
    if not text:
        return None
    result: list[int] = []
    for part in text.split(','):
        part = part.strip()
        if '-' in part:
            lo, hi = (int(v) for v in part.split('-', 1))
            result.extend(range(lo, hi + 1))
        elif part:
            result.append(int(part))
    return result


def load_poses(path: Path, indices: Optional[list[int]]) -> tuple[list[dict], list[str]]:
    """poses JSON 에서 관절값이 있는 자세를 읽는다. 번호는 입력의 poses 순서(0부터)다."""
    document = json.loads(path.read_text(encoding='utf-8'))
    entries = document['poses'] if isinstance(document, dict) else document
    skipped: list[str] = []
    poses = []
    for index, entry in enumerate(entries):
        if indices is not None and index not in indices:
            continue
        if 'joints' not in entry:
            skipped.append(f'#{index}: no joints (flange_pose needs IK)')
            continue
        image = entry.get('image')
        real = (path.parent / image).resolve() if image else None
        name = entry.get('name') or (Path(image).stem if image else f'pose{index}')
        poses.append({'index': index, 'name': name,
                      'joints': parse_joints(entry['joints']),
                      'real_image': str(real) if real else None})
    if indices is not None:
        unknown = sorted(set(indices) - set(range(len(entries))))
        if unknown:
            raise ValueError(f'indices out of range (0..{len(entries) - 1}): {unknown}')
    return poses, skipped


def check_pose(joints: list[float]) -> tuple[list[str], list[str]]:
    """(거부 사유, 경고) — 관절 한계, joint6 특이점, 손끝 높이."""
    errors, warnings = [], []
    for joint, value in zip(ARM, joints):
        lo, hi = LIMITS[joint]
        if not lo <= value <= hi:
            errors.append(f'{joint} {value:+.4f} outside [{lo}, {hi}]')
    lower6 = LIMITS['panda_joint6'][0]
    if joints[5] - lower6 < JOINT6_WARN_RAD:
        warnings.append(f'panda_joint6 {joints[5]:+.4f} within {JOINT6_WARN_RAD} rad of the '
                        'lower limit (wrist singularity — servo/MoveIt cannot recover there)')
    if joints[6] > 1.6:
        warnings.append(f'panda_joint7 {joints[6]:+.4f} — the simulator was seen to stop near '
                        '1.64 rad')
    points = tool_points(joints)
    low = min(points.items(), key=lambda kv: kv[1][2])
    if low[1][2] < TABLE_Z:
        errors.append(f'{low[0]} z {low[1][2] * 1000:+.0f} mm is below the table')
    elif low[1][2] < TABLE_Z + TABLE_WARN_M:
        warnings.append(f'{low[0]} z {low[1][2] * 1000:+.0f} mm is close to the table')
    return errors, warnings


def ramp_seconds(start: list[float], target: list[float], speed: float,
                 min_ramp: float) -> float:
    return max(min_ramp, max(abs(t - s) for s, t in zip(start, target)) / speed)


def describe(poses: list[dict], force: bool) -> bool:
    """자세별 확인 결과를 출력하고, 거부가 있으면(그리고 --force 가 아니면) False."""
    ok = True
    for pose in poses:
        errors, warnings = check_pose(pose['joints'])
        tip = tool_points(pose['joints'])['fingertip']
        print(f'#{pose["index"]:<3} {pose["name"]:<20} fingertip '
              f'({tip[0]:+.3f}, {tip[1]:+.3f}, {tip[2]:+.3f}) m')
        for message in errors:
            print(f'      거부: {message}')
        for message in warnings:
            print(f'      경고: {message}')
        pose['checks'] = {'errors': errors, 'warnings': warnings}
        if errors and not force:
            ok = False
    return ok


def blend(real_path: Optional[str], sim_path: Path, out_path: Path) -> Optional[str]:
    """실 사진을 시뮬레이터 크기로 맞춰 반반 겹친다. 가로세로 비율이 다르면 만들지 않는다."""
    import cv2

    if not real_path or not Path(real_path).is_file():
        return None
    real, sim = cv2.imread(real_path), cv2.imread(str(sim_path))
    if real is None or sim is None:
        return None
    (rh, rw), (sh, sw) = real.shape[:2], sim.shape[:2]
    if abs(rw / rh - sw / sh) > 0.01:
        return None
    if (rw, rh) != (sw, sh):
        real = cv2.resize(real, (sw, sh), interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(out_path), cv2.addWeighted(real, 0.5, sim, 0.5, 0))
    return str(out_path)


class Runner:
    """ROS 쪽 — 구독 · 발행 · 램프 · 정착 · 촬영."""

    def __init__(self, camera_topic: str):
        import rclpy
        from sensor_msgs.msg import CompressedImage, JointState

        import fb_ready

        self.rclpy, self.fb_ready = rclpy, fb_ready
        rclpy.init()
        self.node = rclpy.create_node('fb_pose_capture')
        self.cur, self.pub = fb_ready.attach(self.node)
        self.history: list[tuple[float, list[float]]] = []
        self.node.create_subscription(JointState, fb_ready.REPORT_TOPIC, self._on_joints, 50)
        self.frame: Optional[tuple[float, object]] = None
        self.node.create_subscription(CompressedImage, camera_topic, self._on_image, 5)
        self.msg = JointState()
        self.msg.name = list(ARM)
        # velocity 를 비우면 시뮬레이터가 JointState 를 못 풀어 지령을 버린다 (2026-09-14).
        self.msg.velocity = [0.0] * 7

    def _on_joints(self, msg) -> None:
        values = dict(zip(msg.name or ARM, msg.position))
        if all(j in values for j in ARM):
            self.history.append((time.time(), [float(values[j]) for j in ARM]))
            if len(self.history) > 2000:
                del self.history[:1000]

    def _on_image(self, msg) -> None:
        self.frame = (time.time(), msg)

    def spin(self, timeout: float = 0.002) -> None:
        self.rclpy.spin_once(self.node, timeout_sec=timeout)

    def publish(self, positions: list[float]) -> None:
        self.msg.position = self.fb_ready.compensated(list(positions))
        self.msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(self.msg)

    def current(self) -> list[float]:
        return self.fb_ready.wait_for_state(self.node, self.cur)

    def ready(self, open_gripper: bool) -> None:
        self.fb_ready.goto_ready(self.node, self.cur, self.pub, open_gripper=open_gripper)

    def ramp(self, target: list[float], speed: float, min_ramp: float) -> float:
        start = self.current()
        duration = ramp_seconds(start, target, speed, min_ramp)
        started = time.time()
        next_publish = started
        while self.rclpy.ok():
            elapsed = time.time() - started
            if elapsed > duration:
                break
            if time.time() >= next_publish:
                alpha = min(elapsed / duration, 1.0)
                self.publish([s + (t - s) * alpha for s, t in zip(start, target)])
                next_publish += 1.0 / RATE_HZ
            self.spin()
        return duration

    def _still_since(self, now: float) -> bool:
        window = [(t, q) for t, q in self.history if t >= now - STILL_SEC]
        if len(window) < STILL_SEC * 20 or now - window[-1][0] > REPORT_GAP_SEC:
            return False
        # 창 안에 수신 공백(정지)이 있으면 멈춤으로 세지 않는다.
        gaps = [b[0] - a[0] for a, b in zip(window, window[1:])]
        if (window[0][0] - (now - STILL_SEC) > REPORT_GAP_SEC
                or max(gaps, default=0.0) > REPORT_GAP_SEC):
            return False
        spread = np.ptp(np.array([q for _, q in window]), axis=0)
        return bool(spread.max() < STILL_RAD)

    def hold_until_still(self, target: list[float], min_hold: float,
                         timeout: float) -> tuple[bool, float]:
        started = time.time()
        next_publish = started
        while self.rclpy.ok():
            now = time.time()
            if now >= next_publish:
                self.publish(target)
                next_publish += 1.0 / RATE_HZ
            if now - started >= min_hold and self._still_since(now):
                return True, now - started
            if now - started > timeout:
                return False, now - started
            self.spin()
        return False, time.time() - started

    def capture(self, target: list[float], after: float, timeout: float = 10.0):
        """`after` 뒤에 받은 프레임을 돌려준다. 기다리는 동안에도 지령을 낸다."""
        deadline = time.time() + timeout
        next_publish = time.time()
        while self.rclpy.ok() and time.time() < deadline:
            if time.time() >= next_publish:
                self.publish(target)
                next_publish += 1.0 / RATE_HZ
            if self.frame is not None and self.frame[0] > after:
                return self.frame[1]
            self.spin(0.01)
        return None

    def close(self) -> None:
        self.node.destroy_node()
        self.rclpy.shutdown()


def write_manifest(path: Path, document: dict) -> None:
    path.write_text(json.dumps(document, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description='Replay recorded Panda joint values on the FunctionBay arm and capture '
                    'one camera frame per pose.')
    parser.add_argument('poses', type=Path, help='hand_eye_calib poses JSON')
    parser.add_argument('--indices', help='poses to replay, e.g. 0,3,5-7 (default: all)')
    parser.add_argument('--out-dir', type=Path)
    parser.add_argument('--camera-topic', default=DEFAULT_CAMERA_TOPIC)
    parser.add_argument('--speed', type=float, default=0.3, help='max joint speed, rad/s')
    parser.add_argument('--min-ramp', type=float, default=3.0, help='minimum ramp time, s')
    parser.add_argument('--min-hold', type=float, default=1.5,
                        help='hold at least this long after the ramp, s')
    parser.add_argument('--settle-timeout', type=float, default=20.0)
    parser.add_argument('--via-ready', action='store_true', help='go through ready between poses')
    parser.add_argument('--no-return', action='store_true', help='stay at the last pose')
    parser.add_argument('--force', action='store_true', help='move even if a check refuses')
    parser.add_argument('--dry-run', action='store_true', help='checks only, no ROS')
    args = parser.parse_args(argv)

    poses, skipped = load_poses(args.poses, parse_indices(args.indices))
    for message in skipped:
        print(f'건너뜀 {message}')
    if not poses:
        print('재현할 자세가 없다', file=sys.stderr)
        return 2
    ok = describe(poses, args.force)
    previous = READY
    total = 0.0
    for pose in poses:
        if args.via_ready and previous is not READY:
            total += ramp_seconds(previous, READY, args.speed, args.min_ramp)
            previous = READY
        total += ramp_seconds(previous, pose['joints'], args.speed, args.min_ramp)
        total += args.min_hold + STILL_SEC
        previous = pose['joints']
    print(f'자세 {len(poses)}개, 이동 · 정착 최소 {total:.0f} 초 (ready 이동 · 촬영 제외)')
    if not ok:
        print('거부된 자세가 있다 — 빼거나(--indices) --force 로 넘긴다', file=sys.stderr)
        return 2
    if args.dry_run:
        return 0

    out_dir = args.out_dir or (WS / 'misc/fb_camera_calib'
                               / f'pose_replay_{datetime.now():%Y%m%d_%H%M%S}')
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / 'pose_replay.json'
    document = {'source': str(args.poses.resolve()), 'created': datetime.now().isoformat(),
                'camera_topic': args.camera_topic, 'gravity_compensation': None,
                'skipped': skipped, 'poses': []}

    runner = Runner(args.camera_topic)
    document['gravity_compensation'] = runner.fb_ready.GRAVITY is not None
    try:
        runner.ready(open_gripper=True)
        for pose in poses:
            if args.via_ready:
                print('[capture] ready 경유')
                runner.ready(open_gripper=False)
            print(f'[capture] #{pose["index"]} {pose["name"]} 이동')
            ramp = runner.ramp(pose['joints'], args.speed, args.min_ramp)
            settled, held = runner.hold_until_still(pose['joints'], args.min_hold,
                                                    args.settle_timeout)
            settled_at = time.time()
            frame = runner.capture(pose['joints'], settled_at)
            actual = runner.history[-1][1] if runner.history else None
            error = (max(abs(a - t) for a, t in zip(actual, pose['joints']))
                     if actual else None)
            record = {'index': pose['index'], 'name': pose['name'],
                      'real_image': pose['real_image'], 'joints_command': pose['joints'],
                      'joints_actual': actual, 'error_max_rad': error, 'settled': settled,
                      'ramp_sec': round(ramp, 2), 'hold_sec': round(held, 2),
                      'tool_points_command': tool_points(pose['joints']),
                      'warnings': pose['checks']['warnings'], 'sim_image': None,
                      'blend_image': None}
            if frame is None:
                print('[capture]   카메라 프레임이 안 온다 — 이 자세는 사진 없이 기록한다')
            else:
                suffix = '.png' if 'png' in frame.format.lower() else '.jpg'
                sim_path = out_dir / f'sim_{pose["index"]:02d}{suffix}'
                sim_path.write_bytes(bytes(frame.data))
                record['sim_image'] = str(sim_path)
                record['blend_image'] = blend(pose['real_image'], sim_path,
                                              out_dir / f'blend_{pose["index"]:02d}.jpg')
            state = '정착' if settled else f'정착 못 함({args.settle_timeout:.0f} s)'
            err_text = f'{error:.4f} rad' if error is not None else '?'
            print(f'[capture]   {state}, 최대 오차 {err_text}, 사진 '
                  f'{Path(record["sim_image"]).name if record["sim_image"] else "없음"}')
            document['poses'].append(record)
            write_manifest(manifest_path, document)
        if not args.no_return:
            print('[capture] ready 로 복귀')
            runner.ready(open_gripper=False)
    except KeyboardInterrupt:
        print('\n[capture] 중단 — 지령을 멈춘다(팔은 마지막 지령 자세에 선다)')
    finally:
        write_manifest(manifest_path, document)
        runner.close()
    unsettled = [p['index'] for p in document['poses'] if not p['settled']]
    print(f'기록: {manifest_path}  ({len(document["poses"])}/{len(poses)} 자세'
          + (f', 정착 못 함 {unsettled}' if unsettled else '') + ')')
    return 0 if len(document['poses']) == len(poses) else 1


if __name__ == '__main__':
    sys.exit(main())
