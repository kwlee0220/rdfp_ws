# -*- coding: utf-8 -*-
"""Isaac Sim **안에서** 실행하는 손가락 접촉 보고 스크립트.

파지할 때 두 손가락이 블록에 **언제 · 어디에 · 얼마의 힘으로** 닿는지 PhysX 접촉 보고로 잰다.

배경: Isaac 쌓기 수집에서 블록을 무는 동안 손이 손 x축 둘레로 약 1~2° 돌고 손가락 축(y)으로
밀렸으며, 놓으면 되돌아갔다(69 에피소드, 방향이 매번 같음). 쥐는 동안 손을 비트는 짝힘이 걸린다는
뜻이고, 원인 후보가 둘이다.

  1. 두 손가락이 비대칭이다 — 한쪽이 먼저 닿거나 힘이 다르다
     (ROS 쪽 ``scripts/isaac/is_grasp_symmetry.py`` 가 ``/isaac_joint_states`` 로 본다)
  2. 두 손가락 힘은 같은데 **접촉점 높이가 달라** 한 직선 위에 있지 않다 — 관절값으로는 안 보인다

이 스크립트는 2 를 직접 잰다. 파지 한 번(손가락이 물체에 처음 닿은 때부터 둘 다 떨어질 때까지)마다
손 좌표계로 다음을 남긴다.

  * 손가락별 첫 접촉 시점과 그 차이 (ms)
  * 손가락별 평균 접촉력 (N)과 힘 중심 위치 (mm) — 손 z 는 접근축, y 는 손가락 축
  * 두 힘 중심의 높이 차 Δz (mm)
  * 손가락 힘이 손 원점에 만드는 모멘트의 손 x 성분 (N·m) — 0 이 아니면 그것이 비트는 짝힘이다
  * 두 손가락 힘의 합 (N) — 공중에서 들고 있으면 0 에 가깝다

finger1 · finger2 는 ``panda_finger_joint1`` → ``panda_leftfinger``,
``panda_finger_joint2`` → ``panda_rightfinger`` 다.

사용법 — **Stop 상태에서 실행하고 Play 한다** (접촉 보고 API 를 링크에 붙이므로, 재생 중에 붙이면
다음 Play 부터 반영될 수 있다). 그 뒤 수집이나 트윈으로 파지를 몇 번 하고, **같은 명령을 한 번 더
실행하면 끈다**(로그를 쓰고 구독을 해제한다). 파지가 끝날 때마다 로그에 한 줄씩 남으므로 끄기 전에도
볼 수 있다.

    path = "//wsl.localhost/Ubuntu-22.04/home/kwlee/development/ros/rdfp_ws"
    exec(open(path + "/scripts/isaac/sim_side/probe_finger_contacts.py", encoding="utf-8").read())

결과:
    <LOG_DIR>/isaac_finger_contacts.log         파지마다 요약 한 줄 + 끝에 전체 중앙값
    <LOG_DIR>/isaac_finger_contacts_steps.csv   물리 스텝 · 손가락별 원자료 (``RAW_CSV = True`` 일 때)

손가락 링크에 붙인 ``PhysxContactReportAPI`` 는 끈 뒤에도 남는다 — 동작에는 영향이 없고 접촉
보고 비용만 조금 든다. 떼려면 ``REMOVE_API_ON_STOP = True`` 로 두고 끈다.
"""

import os as _os

_IS_WINDOWS = _os.name == "nt"
_DEFAULT_WORKSPACE = ("//wsl.localhost/Ubuntu-22.04/home/kwlee/development/ros/rdfp_ws"
                      if _IS_WINDOWS else "/home/kwlee/development/ros/rdfp_ws")
_DEFAULT_LOG_DIR = "//wsl.localhost/Ubuntu-22.04/tmp" if _IS_WINDOWS else "/tmp"
WORKSPACE = _os.environ.get("RDFP_WORKSPACE") or _DEFAULT_WORKSPACE
LOG_DIR = _os.environ.get("RDFP_LOG_DIR") or _DEFAULT_LOG_DIR
# 설치본을 읽는다 — ROS 쪽 scene 노드 · 트윈과 같은 파일이어야 한다 (check_colliders.py 와 같다).
SCENE_JSON = WORKSPACE + "/install/robot_control/share/robot_control/config/isaac_scene.json"
LOG_PATH = LOG_DIR + "/isaac_finger_contacts.log"
CSV_PATH = LOG_DIR + "/isaac_finger_contacts_steps.csv"

RAW_CSV = True
REMOVE_API_ON_STOP = False
# 두 손가락이 모두 이만큼 떨어져 있으면 파지 한 번이 끝난 것으로 본다 (접촉 깜박임을 견딘다).
END_GAP_S = 0.15
# 평균을 낼 '쥐고 있는' 구간: 두 손가락이 다 닿은 뒤 이만큼 지난 때부터 (닫히는 충격을 뺀다).
HOLD_DELAY_S = 0.2

FINGERS = {"panda_leftfinger": "finger1", "panda_rightfinger": "finger2"}
HAND_LINK = "panda_hand"
_STATE_KEY = "_rdfp_finger_contact_probe"


# ---------------------------------------------------------------------------
# 순수 계산 — Isaac 없이 시험할 수 있게 튜플만 쓴다.
# ---------------------------------------------------------------------------

def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _norm(a):
    return _dot(a, a) ** 0.5


def force_on_finger(position, normal, impulse, dt, object_center):
    """접촉점 하나가 손가락에 주는 힘(세계 좌표, N).

    PhysX 보고의 법선 · 충격량 부호 규약은 actor 순서에 달려 있어 믿지 않는다. 블록이 손가락을
    미는 힘은 **블록 중심에서 접촉점 쪽(바깥)** 을 향하므로 그 방향으로 맞춘다. 크기는 충격량의
    크기 / 스텝 시간이다.
    """
    magnitude = _norm(impulse) / dt if dt > 0 else 0.0
    n_len = _norm(normal)
    if n_len == 0 or magnitude == 0:
        return (0.0, 0.0, 0.0)
    direction = _scale(normal, 1.0 / n_len)
    if _dot(direction, _sub(position, object_center)) < 0:
        direction = _scale(direction, -1.0)
    return _scale(direction, magnitude)


def to_hand(point, hand_origin, hand_axes):
    """세계 좌표 점을 손 좌표계로 바꾼다. hand_axes 는 손 x · y · z 축(세계 좌표 단위벡터)이다."""
    d = _sub(point, hand_origin)
    return (_dot(d, hand_axes[0]), _dot(d, hand_axes[1]), _dot(d, hand_axes[2]))


def vec_to_hand(vector, hand_axes):
    return (_dot(vector, hand_axes[0]), _dot(vector, hand_axes[1]), _dot(vector, hand_axes[2]))


def _median(values):
    values = sorted(v for v in values if v is not None)
    if not values:
        return None
    mid = len(values) // 2
    return values[mid] if len(values) % 2 else (values[mid - 1] + values[mid]) / 2


def summarize(steps, first_contact):
    """파지 한 번의 스텝 기록을 요약한다.

    steps: [{'t': 초, 'finger': 'finger1'|'finger2', 'force': 손 좌표 힘(N), 'point': 손 좌표 힘 중심(m)}]
    first_contact: {'finger1': t, 'finger2': t} (없으면 키가 없다)
    """
    out = {"first1": first_contact.get("finger1"), "first2": first_contact.get("finger2")}
    if out["first1"] is not None and out["first2"] is not None:
        out["first_diff_ms"] = (out["first1"] - out["first2"]) * 1000
        hold_from = max(out["first1"], out["first2"]) + HOLD_DELAY_S
    else:
        out["first_diff_ms"] = None
        hold_from = None
    hold = [s for s in steps if hold_from is not None and s["t"] >= hold_from]
    out["hold_steps"] = len({s["t"] for s in hold})
    per = {}
    for name in ("finger1", "finger2"):
        rows = [s for s in hold if s["finger"] == name]
        if not rows:
            per[name] = None
            continue
        force = _scale(_sum(r["force"] for r in rows), 1.0 / len(rows))
        weights = [_norm(r["force"]) for r in rows]
        total = sum(weights)
        point = (_scale(_sum(_scale(r["point"], w) for r, w in zip(rows, weights)), 1.0 / total)
                 if total > 0 else _scale(_sum(r["point"] for r in rows), 1.0 / len(rows)))
        per[name] = {"force": force, "point": point}
    out["per"] = per
    if per.get("finger1") and per.get("finger2"):
        f1, f2 = per["finger1"], per["finger2"]
        out["dz_mm"] = (f1["point"][2] - f2["point"][2]) * 1000
        out["dx_mm"] = (f1["point"][0] - f2["point"][0]) * 1000
        moment = _add(_cross(f1["point"], f1["force"]), _cross(f2["point"], f2["force"]))
        out["moment_x"] = moment[0]
        out["moment_z"] = moment[2]
        out["net_force"] = _add(f1["force"], f2["force"])
    return out


def _sum(vectors):
    total = (0.0, 0.0, 0.0)
    for v in vectors:
        total = _add(total, v)
    return total


def format_summary(index, obj, s):
    def num(v, spec):
        return "-" if v is None else format(v, spec)
    line = (f"[grasp {index}] {obj}  first contact f1-f2 {num(s['first_diff_ms'], '+.1f')} ms  "
            f"hold steps {s['hold_steps']}")
    per = s["per"]
    for name in ("finger1", "finger2"):
        p = per.get(name)
        if p is None:
            line += f"  | {name} no hold contact"
            continue
        line += (f"  | {name} |F| {_norm(p['force']):.1f} N  F_hand ({p['force'][0]:+.1f},{p['force'][1]:+.1f},"
                 f"{p['force'][2]:+.1f})  at mm ({p['point'][0] * 1000:+.1f},{p['point'][1] * 1000:+.1f},"
                 f"{p['point'][2] * 1000:+.1f})")
    if "dz_mm" in s:
        net = s["net_force"]
        line += (f"  | dz(f1-f2) {s['dz_mm']:+.2f} mm  dx {s['dx_mm']:+.2f} mm  M_x {s['moment_x']:+.3f} N·m  "
                 f"M_z {s['moment_z']:+.3f} N·m  net F ({net[0]:+.1f},{net[1]:+.1f},{net[2]:+.1f}) N")
    return line


def overall(summaries):
    """전체 파지의 중앙값과 부호 일관성."""
    lines = [f"[all] {len(summaries)} grasp(s)"]
    for key, unit in (("first_diff_ms", "ms"), ("dz_mm", "mm"), ("dx_mm", "mm"), ("moment_x", "N·m")):
        values = [s.get(key) for s in summaries if s.get(key) is not None]
        if not values:
            continue
        positive = sum(v > 0 for v in values)
        lines.append(f"[all] {key:13s} median {_median(values):+.3f} {unit}  "
                     f"range {min(values):+.3f} ~ {max(values):+.3f}  positive {positive}/{len(values)}")
    return lines


# ---------------------------------------------------------------------------
# Isaac 쪽
# ---------------------------------------------------------------------------

class _Probe:
    def __init__(self):
        self.lines = []
        self.csv_rows = []
        self.sessions = {}       # 물체 경로 → 진행 중인 파지
        self.summaries = []
        self.count = 0
        self.sub = None
        self.step_sub = None
        self.errors = 0
        self.dt = 1.0 / 60.0
        self.finger_paths = {}   # 링크 경로 → finger1/2
        self.hand_path = None
        self.object_root = "/World/Scene"

    def log(self, message):
        print(message)
        self.lines.append(message)
        self._flush_log()

    def _flush_log(self):
        try:
            with open(LOG_PATH, "w", encoding="utf-8") as f:
                f.write("\n".join(self.lines) + "\n")
        except Exception as exc:
            print(f"[contact] could not write log: {type(exc).__name__}: {exc}")
        if RAW_CSV and self.csv_rows:
            try:
                with open(CSV_PATH, "w", encoding="utf-8") as f:
                    f.write("grasp,object,t,finger,fx,fy,fz,px_mm,py_mm,pz_mm\n")
                    for row in self.csv_rows:
                        f.write(",".join(str(v) for v in row) + "\n")
            except Exception as exc:
                print(f"[contact] could not write csv: {type(exc).__name__}: {exc}")

    # --- 준비 ---------------------------------------------------------------
    def setup(self, stage):
        import json

        from pxr import PhysxSchema, UsdPhysics

        try:
            with open(SCENE_JSON, encoding="utf-8") as f:
                self.object_root = json.load(f).get("root_prim", self.object_root)
        except Exception as exc:
            self.log(f"[contact] WARNING: could not read {SCENE_JSON} ({exc}); objects under {self.object_root}")

        for prim in stage.Traverse():
            name = prim.GetName()
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            if name in FINGERS and FINGERS[name] not in self.finger_paths.values():
                self.finger_paths[str(prim.GetPath())] = FINGERS[name]
                api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
                api.CreateThresholdAttr().Set(0.0)
            elif name == HAND_LINK and self.hand_path is None:
                self.hand_path = str(prim.GetPath())
        missing = sorted(set(FINGERS.values()) - set(self.finger_paths.values()))
        if missing or self.hand_path is None:
            raise RuntimeError(f"finger/hand rigid bodies not found: missing={missing} hand={self.hand_path}")

        for prim in stage.Traverse():
            if prim.IsA(UsdPhysics.Scene) and prim.HasAPI(PhysxSchema.PhysxSceneAPI):
                steps = PhysxSchema.PhysxSceneAPI(prim).GetTimeStepsPerSecondAttr().Get()
                if steps:
                    self.dt = 1.0 / float(steps)
                break
        self.log(f"[contact] fingers {self.finger_paths}  hand {self.hand_path}  objects under "
                 f"{self.object_root}  dt {self.dt * 1000:.2f} ms")

    def start(self):
        from omni.physx import get_physx_interface, get_physx_simulation_interface

        self.sub = get_physx_simulation_interface().subscribe_contact_report_events(self.on_contacts)
        self.step_sub = get_physx_interface().subscribe_physics_step_events(self.on_step)

    # --- 콜백 ---------------------------------------------------------------
    def on_contacts(self, headers, data):
        try:
            self._handle(headers, data)
        except Exception as exc:
            self.errors += 1
            if self.errors <= 3:
                self.log(f"[contact] ERROR in callback: {type(exc).__name__}: {exc}")

    def _handle(self, headers, data):
        import omni.timeline
        from pxr import PhysicsSchemaTools

        now = omni.timeline.get_timeline_interface().get_current_time()
        stage = None
        frames = {}
        touched = {}
        for header in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(header.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(header.actor1))
            if a0 in self.finger_paths and a1.startswith(self.object_root):
                finger, obj = self.finger_paths[a0], a1
            elif a1 in self.finger_paths and a0.startswith(self.object_root):
                finger, obj = self.finger_paths[a1], a0
            else:
                continue
            if stage is None:
                import omni.usd
                stage = omni.usd.get_context().get_stage()
                frames["hand"] = self._frame(stage, self.hand_path)
            if obj not in frames:
                frames[obj] = self._frame(stage, obj)
            hand_origin, hand_axes = frames["hand"]
            center = frames[obj][0]
            session = self.sessions.setdefault(obj, {"steps": [], "first": {}, "last": {}})
            force_w = (0.0, 0.0, 0.0)
            weighted = (0.0, 0.0, 0.0)
            weight = 0.0
            start = header.contact_data_offset
            for i in range(start, start + header.num_contact_data):
                d = data[i]
                position = tuple(d.position)
                f = force_on_finger(position, tuple(d.normal), tuple(d.impulse), self.dt, center)
                force_w = _add(force_w, f)
                w = _norm(f)
                weighted = _add(weighted, _scale(position, w))
                weight += w
            if header.num_contact_data == 0:
                continue
            session["first"].setdefault(finger, now)
            session["last"][finger] = now
            if weight == 0:
                continue
            key = (obj, finger)
            prev = touched.get(key)
            if prev:
                # 같은 스텝에 같은 쌍의 header 가 여럿이면 합친다.
                prev["force_w"] = _add(prev["force_w"], force_w)
                prev["weighted"] = _add(prev["weighted"], weighted)
                prev["weight"] += weight
            else:
                touched[key] = {"force_w": force_w, "weighted": weighted, "weight": weight,
                                "hand": (hand_origin, hand_axes)}
        for (obj, finger), acc in touched.items():
            hand_origin, hand_axes = acc["hand"]
            point_w = _scale(acc["weighted"], 1.0 / acc["weight"])
            step = {"t": now, "finger": finger, "force": vec_to_hand(acc["force_w"], hand_axes),
                    "point": to_hand(point_w, hand_origin, hand_axes)}
            self.sessions[obj]["steps"].append(step)

    def on_step(self, _dt):
        """두 손가락이 다 END_GAP_S 넘게 안 닿은 파지를 닫는다.

        손가락이 떨어지면 접촉 콜백이 더 오지 않으므로 물리 스텝마다 따로 본다.
        """
        try:
            import omni.timeline
            now = omni.timeline.get_timeline_interface().get_current_time()
            for obj in list(self.sessions):
                session = self.sessions[obj]
                if session["last"] and all(now - t > END_GAP_S for t in session["last"].values()):
                    self._close(obj, session)
        except Exception as exc:
            self.errors += 1
            if self.errors <= 3:
                self.log(f"[contact] ERROR in step: {type(exc).__name__}: {exc}")

    def _frame(self, stage, path):
        from pxr import UsdGeom

        matrix = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))
        origin = tuple(matrix.ExtractTranslation())
        rotation = matrix.ExtractRotationMatrix()
        # Gf 행렬은 행벡터 규약이라 i 번째 행이 로컬 i 축의 세계 방향이다. 스케일이 있으면 정규화한다.
        axes = []
        for i in range(3):
            row = (rotation[i][0], rotation[i][1], rotation[i][2])
            axes.append(_scale(row, 1.0 / (_norm(row) or 1.0)))
        return origin, tuple(axes)

    def _close(self, obj, session):
        del self.sessions[obj]
        if not session["steps"]:
            return
        self.count += 1
        summary = summarize(session["steps"], session["first"])
        self.summaries.append(summary)
        name = obj.rsplit("/", 1)[-1]
        if RAW_CSV:
            for s in session["steps"]:
                self.csv_rows.append((self.count, name, f"{s['t']:.4f}", s["finger"],
                                      *(f"{v:.3f}" for v in s["force"]),
                                      *(f"{v * 1000:.3f}" for v in s["point"])))
        self.log(format_summary(self.count, name, summary))

    # --- 끄기 ---------------------------------------------------------------
    def stop(self):
        # 구독 객체를 놓으면 해제된다.
        self.sub = None
        self.step_sub = None
        for obj in list(self.sessions):
            self._close(obj, self.sessions[obj])
        for line in overall(self.summaries):
            self.log(line)
        if REMOVE_API_ON_STOP:
            import omni.usd
            from pxr import PhysxSchema
            stage = omni.usd.get_context().get_stage()
            for path in self.finger_paths:
                stage.GetPrimAtPath(path).RemoveAPI(PhysxSchema.PhysxContactReportAPI)
            self.log("[contact] PhysxContactReportAPI removed from finger links")
        self.log(f"[contact] stopped — log {LOG_PATH}" + (f", csv {CSV_PATH}" if RAW_CSV else ""))


def main():
    import builtins

    import omni.timeline
    import omni.usd

    running = getattr(builtins, _STATE_KEY, None)
    if running is not None:
        running.stop()
        delattr(builtins, _STATE_KEY)
        return
    probe = _Probe()
    probe.setup(omni.usd.get_context().get_stage())
    probe.start()
    setattr(builtins, _STATE_KEY, probe)
    if omni.timeline.get_timeline_interface().is_playing():
        probe.log("[contact] WARNING: timeline is playing — if no grasp line appears, Stop → Play once "
                  "so the contact report API takes effect")
    probe.log("[contact] started — grasp a few times, then run this script again to stop")


# Script Editor 에서 exec 하면 바로 켜고 끈다. 시험은 이 이름을 먼저 정의해 순수 함수만 가져간다.
if not globals().get("_RDFP_CONTACT_PROBE_NO_MAIN"):
    main()
