#!/usr/bin/env python3
"""적재된 teleop 에피소드의 servo 설정값 레이블을 점검한다 — teleop 레이블 통일 P1a 검증 1~3단계 중 오프라인 부분.

절차 전체는 ``docs/learning/teleop_P1a_검증_절차.md`` 다. 에피소드마다 다음을 본다.

    [A] 경계 (1단계)    `/servo_setpoints` 행이 전부 에피소드 창 [start, stop) 안인가,
                        첫 설정값이 시작에서 얼마나 늦는가(servo 주기 이하여야 한다)
    [B] 경유점 (2단계)  servo 연산만으로 만든 `PlanLabel.at()` 이 각 설정값의 목표 timestamp에서
                        그 관절값을 그대로 돌려주는가
    [C] 형식 (2단계)    --npz / --lerobot 을 주면 내보낸 action 이 export 와 같은 레이블 함수
                        (`writer._build_label`)를 그 형식의 평가 timestamp(NPZ τ_j, LeRobot t_i)에서
                        평가한 값과 같은가, 두 형식의 관절 순서가 같은가
    [D] L3 (3단계)      servo 연산 구간에서 `/target_joint_cmds` 와 레이블의 차이 — 판정하지 않는다
                        (JTC 보간 · L3 수신 timestamp 지연이 섞인다). 차이를 가장 줄이는 시간 이동도 낸다

사용법 (``.rdfprc`` 를 소싱한 셸 — ``rdfp`` 를 import 한다)::

    ./scripts/check_servo_labels.py --config "$CFG" --episodes 12-14
    ./scripts/check_servo_labels.py --config "$CFG" --episodes 12-14 --npz /data/rdfp/datasets/p1a_npz

LeRobot 산출물은 pyarrow 가 있는 파이썬(LeRobot export 와 같은 ``$RDFP_LEROBOT_PYTHON``)으로
돌린다 — ROS 파이썬에는 pyarrow 가 없다::

    PYTHONPATH="$PWD/src/rdfp:$PYTHONPATH" "$RDFP_LEROBOT_PYTHON" scripts/check_servo_labels.py \\
        --config "$CFG" --episodes 12-14 --lerobot /data/rdfp/datasets/p1a_lerobot

종료 코드: [A] · [B] · [C] 가 모두 통과하면 0, 하나라도 어긋나면 1, 점검을 못 하면 2.
"""
from __future__ import annotations

from typing import Optional

import argparse
import dataclasses
import glob
import json
import os
import statistics
import sys

NS = 1_000_000_000
# 같은 값이어야 하는 비교의 허용치. B 는 float64 계산이고 C 는 float32 로 저장된다.
TOL_WAYPOINT = 1e-9
TOL_EXPORTED = 1e-5


def _parse_ids(text: str) -> list:
    ids = []
    for part in text.split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-', 1)
            ids.extend(range(int(a), int(b) + 1))
        elif part:
            ids.append(int(part))
    return ids


def _episode_window(conn, episode_id: int) -> tuple:
    with conn.cursor() as cur:
        cur.execute('SELECT start_sec, start_nanosec, stop_sec, stop_nanosec FROM sessions '
                    'WHERE id = %s', (episode_id,))
        row = cur.fetchone()
    if row is None:
        raise LookupError(f'episode {episode_id} not found')
    return row[0] * NS + row[1], row[2] * NS + row[3]


def _fmt(values: list, unit: str = 'ms', scale: float = 1e3) -> str:
    if not values:
        return '(없음)'
    v = sorted(x * scale for x in values)
    return (f'median {statistics.median(v):.3f} p95 {v[int(0.95 * (len(v) - 1))]:.3f} '
            f'max {v[-1]:.3f} {unit}')


class EpisodeCheck:
    """한 에피소드의 점검. 실패 사유를 `failures` 에 모은다."""

    def __init__(self, conn, episode_id: int, camera_topic: str) -> None:
        from rdfp.dataset.export.frame_clock import load_frame_clock
        from rdfp.dataset.export.observation import load_joint_series
        from rdfp.dataset.export.servo_stream import (SERVO_SETPOINT_TOPIC, load_servo_operations,
                                                      servo_joint_names)
        from rdfp.dataset.export.writer import DEFAULT_JOINT_TOPIC, LABEL_PLAN, _build_label

        self.id = episode_id
        self.failures: list = []
        self.start_ns, self.stop_ns = _episode_window(conn, episode_id)
        self.arm = servo_joint_names(conn, episode_id)
        if not self.arm:
            raise LookupError(f'episode {episode_id} has no {SERVO_SETPOINT_TOPIC} rows')
        self.series = load_joint_series(conn, episode_id, SERVO_SETPOINT_TOPIC,
                                        joint_names=self.arm)
        self.servo_ops, self.stream = load_servo_operations(conn, episode_id,
                                                            joint_names=self.arm)
        # export 와 **같은 함수**로 레이블을 만든다 — [C] 는 내보낸 파일이 이것과 같은지 본다.
        clock = load_frame_clock(conn, episode_id, topic=camera_topic or None)
        joints = load_joint_series(conn, episode_id, DEFAULT_JOINT_TOPIC, joint_names=self.arm)
        self.built = _build_label(conn, episode_id, clock, joints, label=LABEL_PLAN,
                                  arm_joints=self.arm, command_topic='/target_joint_cmds')
        self.conn = conn

    def fail(self, message: str) -> None:
        self.failures.append(message)
        print(f'    ✗ {message}')

    # ----- [A] 경계 ----------------------------------------------------------

    def check_boundary(self) -> None:
        stamps = self.series.stamps_ns
        outside = [s for s in stamps if not self.start_ns <= s < self.stop_ns]
        first = (stamps[0] - self.start_ns) / NS
        last = (self.stop_ns - stamps[-1]) / NS
        print(f'  [A] 설정값 {len(stamps)}건, 창 밖 {len(outside)}건; 첫 설정값 시작 +{first:.3f} s, '
              f'마지막 설정값 종료 −{last:.3f} s; 연산 {self.stream.operations}개 '
              f'(주기 중앙값 {self.stream.period_sec * 1e3:.1f} ms, 공백 임계 '
              f'{self.stream.gap_sec * 1e3:.1f} ms)')
        if self.stream.superseded:
            print(f'      (목표 timestamp가 같아 뒤 값으로 대체된 설정값 {self.stream.superseded}건 — '
                  '레이블은 마지막 값을 쓴다; Isaac sim 시계 tick 안에 servo 메시지가 둘 온 것)')
        if outside:
            self.fail(f'{len(outside)} setpoint(s) outside the episode window')
        # 시작 경계: 첫 설정값까지는 시작 자세다. 키를 누른 채 에피소드를 시작했다면 servo
        # 주기 이하여야 한다 — 그렇지 않은 회차에서는 사람이 늦게 누른 것이라 판정하지 않는다.
        if self.stream.period_sec and first > self.stream.period_sec * 2:
            print(f'      (첫 설정값이 servo 주기의 {first / self.stream.period_sec:.1f}배 뒤 — '
                  '키를 누른 채 시작한 회차라면 경계 손실이다)')

    # ----- [B] 경유점 --------------------------------------------------------

    def check_waypoints(self) -> None:
        from rdfp.dataset.export.motion_label import PlanLabel

        if not self.servo_ops:
            self.fail('no servo operations')
            return
        from rdfp.dataset.export.servo_stream import stream_to_operations

        # 시간 원점을 첫 설정값으로 옮겨 연산을 다시 만든다. 펑션베이는 목표 timestamp가 벽시계(약
        # 1.8e9 s)라 float64 초로 바꾸면 약 2.4e-7 s 단위로 반올림되고, 관절이 움직이는 중이면 그
        # 반올림만으로 1e-8 rad 급 차이가 나 허용치 1e-9 를 넘는다(2026-12-12 실측 — 레이블 결함이
        # 아니다). `t0` · `end` 가 따로 반올림되므로 float 로 바꾼 뒤 옮기면 안 되고, **정수 ns 에서
        # 빼고** export 와 같은 함수로 다시 만든다. 공백 임계도 같게 준다.
        base_ns = self.series.stamps_ns[0]
        shifted = dataclasses.replace(self.series,
                                      stamps_ns=tuple(s - base_ns for s in self.series.stamps_ns))
        ops, _ = stream_to_operations(shifted, gap_sec=self.stream.gap_sec)
        first = ops[0].waypoints[0].positions
        plan = PlanLabel(ops, joint_names=self.arm, initial_positions=first)
        worst, n = 0.0, 0
        for op in ops:
            for wp in op.waypoints:
                got = plan.at(op.t0 + wp.t)
                worst = max(worst, max(abs(a - b) for a, b in zip(got, wp.positions)))
                n += 1
        print(f'  [B] 경유점 {n}개에서 at(target_stamp) − 설정값 최대 {worst:.3g} rad')
        if worst > TOL_WAYPOINT:
            self.fail(f'PlanLabel.at() differs from a setpoint by {worst:.3g} rad')
        b = self.built
        print(f'      export 레이블: 연산 twin {b.twin_operations} · servo {b.servo_operations}, '
              f'출처 간 겹침 {b.cross_source_overlap}')

    # ----- [C] 형식 ----------------------------------------------------------

    def check_npz(self, root: str, meta: dict) -> None:
        import numpy as np

        spec = meta['spec']
        path = os.path.join(root, 'episodes', f'{self.id}.npz')
        if not os.path.isfile(path):
            print(f'  [C] NPZ: {path} 없음 (제외된 에피소드인지 episodes.jsonl 을 본다)')
            return
        if list(spec['arm_joints']) != list(self.arm):
            self.fail(f"NPZ arm_joints {spec['arm_joints']} != setpoint order {list(self.arm)}")
        with np.load(path) as z:
            t, act, pad = z['t'], z['action_arm'], z['is_pad']
        label = self.built.fn
        worst = 0.0
        for i, ti in enumerate(t):
            for j in range(act.shape[1]):
                if pad[i, j]:
                    continue
                tau = float(ti) + spec['delta_sec'] + j * spec['step_sec']
                worst = max(worst, float(np.max(np.abs(act[i, j] - np.asarray(label.at(tau))))))
        print(f'  [C] NPZ: {act.shape[0]} 프레임 × {act.shape[1]} 스텝, 레이블과의 최대 차이 '
              f'{worst:.3g} rad')
        if worst > TOL_EXPORTED:
            self.fail(f'NPZ action differs from the label by {worst:.3g} rad')

    def check_lerobot(self, root: str, manifest: dict, table) -> None:
        import numpy as np

        if list(manifest['arm_joints']) != list(self.arm):
            self.fail(f"LeRobot arm_joints {manifest['arm_joints']} != setpoint order "
                      f'{list(self.arm)}')
        entry = next((e for e in manifest['episodes'] if e['source_episode_id'] == self.id), None)
        if entry is None:
            print('  [C] LeRobot: 이 에피소드가 없다 (manifest 의 excluded 를 본다)')
            return
        fps, n_arm = int(manifest['fps']), len(self.arm)
        rows = table[(table['index'] >= entry['first_index'])
                     & (table['index'] < entry['first_index'] + entry['frames'])]
        label = self.built.fn
        worst = 0.0
        for idx, action in zip(rows['index'], rows['action']):
            i = int(idx) - entry['first_index']
            # export 의 격자: start + (i·NS) // fps, origin_ns 가 그 start 다 (lerobot_v3.grid_frames).
            t = (entry['origin_ns'] + (i * NS) // fps) / NS
            got = np.asarray(action[:n_arm], dtype=np.float64)
            worst = max(worst, float(np.max(np.abs(got - np.asarray(label.at(t))))))
        print(f'  [C] LeRobot: {len(rows)} 프레임 ({fps} fps), 레이블과의 최대 차이 {worst:.3g} rad')
        if worst > TOL_EXPORTED:
            self.fail(f'LeRobot action differs from the label by {worst:.3g} rad')

    # ----- [D] L3 ------------------------------------------------------------

    def compare_l3(self) -> None:
        from rdfp.dataset.export.observation import ObservationError, load_joint_series

        try:
            cmd = load_joint_series(self.conn, self.id, '/target_joint_cmds', joint_names=self.arm)
        except ObservationError as exc:
            print(f'  [D] L3: 읽지 못했다 ({exc})')
            return
        spans = [(op.t0, op.end) for op in self.servo_ops]
        samples = [(s / NS, pos) for s, pos in zip(cmd.stamps_ns, cmd.positions)
                   if any(a <= s / NS <= b for a, b in spans)]
        if not samples:
            print('  [D] L3: servo 구간 안의 /target_joint_cmds 가 없다')
            return
        label = self.built.fn

        def errors(shift: float) -> list:
            return [max(abs(a - b) for a, b in zip(pos, label.at(t - shift))) for t, pos in samples]

        base = errors(0.0)
        # L3 의 stamp 가 레이블보다 늦으면(수신 timestamp + JTC) 양의 이동에서 차이가 준다.
        shifts = [k / 1000 for k in range(-100, 101, 2)]
        best = min(shifts, key=lambda s: statistics.median(errors(s)))
        print(f'  [D] L3 {len(samples)}건: 차이 {_fmt(base, "mrad")}; '
              f'중앙값을 가장 줄이는 이동 {best * 1e3:+.0f} ms → {_fmt(errors(best), "mrad")}')


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--config', required=True, help='적재에 쓴 dataset_config.yaml')
    ap.add_argument('--episodes', required=True, type=_parse_ids, help='예: 12-14,20')
    ap.add_argument('--camera-topic', default='', help='export 와 같은 frame clock 카메라')
    ap.add_argument('--npz', help='같은 에피소드를 NPZ 로 내보낸 디렉터리')
    ap.add_argument('--lerobot', help='같은 에피소드를 LeRobot v3 로 내보낸 디렉터리')
    args = ap.parse_args(argv)

    try:
        from rdfp.dataset.config import load_dataset_config
        from rdfp.dataset.db.connection import open_connection
        cfg = load_dataset_config(args.config)
    except Exception as exc:    # noqa: BLE001 — 환경 · 설정 문제는 점검 불가로 끝낸다
        print(f'cannot start: {exc}', file=sys.stderr)
        return 2

    npz_meta = None
    if args.npz:
        with open(os.path.join(args.npz, 'metadata.json'), encoding='utf-8') as fp:
            npz_meta = json.load(fp)
    lerobot_manifest, table = None, None
    if args.lerobot:
        try:
            import pyarrow.parquet as pq
        except ImportError:
            print('--lerobot needs pyarrow — run with $RDFP_LEROBOT_PYTHON (see the docstring)',
                  file=sys.stderr)
            return 2
        with open(os.path.join(args.lerobot, 'manifest.json'), encoding='utf-8') as fp:
            lerobot_manifest = json.load(fp)
        files = sorted(glob.glob(os.path.join(args.lerobot, 'dataset', 'data', '**', '*.parquet'),
                                 recursive=True))
        if not files:
            print(f'no parquet under {args.lerobot}/dataset/data', file=sys.stderr)
            return 2
        import pandas as pd
        table = pd.concat([pq.read_table(f, columns=['index', 'action']).to_pandas()
                           for f in files], ignore_index=True)
    camera = args.camera_topic or ((npz_meta or {}).get('spec', {}).get('camera_topic') or '')

    failed = []
    with open_connection(cfg.db) as conn:
        for episode_id in args.episodes:
            print(f'\n에피소드 {episode_id}')
            try:
                ep = EpisodeCheck(conn, episode_id, camera)
            except Exception as exc:    # noqa: BLE001 — 에피소드 하나를 못 읽어도 나머지는 본다
                print(f'    ✗ 점검 불가: {exc}')
                failed.append(episode_id)
                continue
            ep.check_boundary()
            ep.check_waypoints()
            if npz_meta is not None:
                ep.check_npz(args.npz, npz_meta)
            if lerobot_manifest is not None:
                ep.check_lerobot(args.lerobot, lerobot_manifest, table)
            ep.compare_l3()
            if ep.failures:
                failed.append(episode_id)

    print(f'\n판정: {len(args.episodes) - len(failed)}/{len(args.episodes)} 통과'
          + (f' — 어긋난 에피소드 {failed}' if failed else ''))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
