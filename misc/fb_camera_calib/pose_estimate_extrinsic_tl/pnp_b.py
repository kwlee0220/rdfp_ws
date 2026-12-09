import json, numpy as np, cv2, sys
S = sys.argv[1]
d2r = np.deg2rad
def Rx(a): c, s = np.cos(a), np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a): c, s = np.cos(a), np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
M = np.array([[0,0,1],[-1,0,0],[0,-1,0]], float)      # cv 축(열) 을 XML 카메라 본체 축으로 표현
def sim_camera(pos, rpy_deg, focal=20.78461, sensor_w=36.0, res=(640, 480), shift=(0, 0)):
    W, H = res; f = focal / sensor_w * W
    K = np.array([[f, 0, W/2 - shift[0]*W], [0, f, H/2], [0, 0, 1]])
    Rwb = Rz(d2r(rpy_deg[2])) @ Ry(d2r(rpy_deg[1])) @ Rx(d2r(rpy_deg[0]))
    return K, Rwb @ M, np.array(pos, float)              # K, R_world<-cv, 카메라 중심
def project(K, Rwc, C, P):
    pc = (Rwc.T @ (np.atleast_2d(P) - C).T).T
    uv = (K @ (pc / pc[:, 2:3]).T).T
    return uv[:, :2]
def backproject(K, Rwc, C, uv, z0):
    rays = (Rwc @ np.linalg.solve(K, np.c_[uv, np.ones(len(uv))].T)).T
    t = (z0 - C[2]) / rays[:, 2]
    return C + t[:, None] * rays
BASE = np.array([-3.4, -0.35, 0.8467])
K0, R0, C0 = sim_camera((-3.4, 0, 1.6), (0, 80, 0))

# ── 1. 모델 검산: x +0.1 m 일 때의 이동을 재현하는가 (측정: 남은 이동 약 (−4, +53) px, 배율 1.038)
P = backproject(K0, R0, C0, np.array([[320., 240.], [126, 282], [490, 266]]), BASE[2])
K1, R1, C1 = sim_camera((-3.3, 0, 1.6), (0, 80, 0))
d = project(K1, R1, C1, P) - project(K0, R0, C0, P)
print('[검산] x+0.1m 예측 이동 (중심 · 왼쪽 판 나사 · 오른쪽 판 나사):', np.round(d, 1).tolist())

# ── 2. 나사의 세계 좌표 (시뮬레이터 이미지 → 판 윗면 z = 로봇 베이스 높이)
pairs = json.load(open(f'{S}/screw_pairs_raw.json'))
real_uv = np.array(pairs['real'][:4]); sim_uv = np.array(pairs['sim'][:4]); names = pairs['names'][:4]
Pw = backproject(K0, R0, C0, sim_uv, BASE[2])
print('\n[나사 세계 좌표 → 로봇 베이스 기준]')
for n, p in zip(names, Pw): print(f'  {n:27s} {np.round(p - BASE, 3).tolist()}')
print('  같은 판 나사 간격: 왼쪽 %.3f m · 오른쪽 %.3f m' % (np.linalg.norm(Pw[0]-Pw[1]), np.linalg.norm(Pw[2]-Pw[3])))

# ── 3. 실 사진 PnP
def solve(Kr, label):
    ok, rvec, tvec = cv2.solvePnP(Pw, real_uv, Kr, None, flags=cv2.SOLVEPNP_IPPE)
    Rcw, _ = cv2.Rodrigues(rvec); Rwc = Rcw.T; C = (-Rcw.T @ tvec).ravel()
    reproj = np.linalg.norm(cv2.projectPoints(Pw, rvec, tvec, Kr, None)[0].reshape(-1, 2) - real_uv, axis=1)
    Rwb = Rwc @ M.T
    pitch = np.degrees(np.arcsin(-Rwb[2, 0])); roll = np.degrees(np.arctan2(Rwb[2, 1], Rwb[2, 2])); yaw = np.degrees(np.arctan2(Rwb[1, 0], Rwb[0, 0]))
    tilt = np.degrees(np.arccos(-Rwc[2, 2]))   # 광축과 연직 아래 사이 각
    print(f'\n[{label}] 재투영 오차 {np.round(reproj, 2).tolist()} px')
    print(f'  Position (세계)        {np.round(C, 3).tolist()}')
    print(f'  Position (로봇 베이스) {np.round(C - BASE, 3).tolist()}')
    print(f'  Rotation roll/pitch/yaw {roll:+.1f} {pitch:+.1f} {yaw:+.1f} deg  (연직에서 {tilt:.1f}°)')
    return C, (roll, pitch, yaw)
Kd = np.array([[917.784, 0, 652.239], [0, 917.479, 351.602], [0, 0, 1]])
Kc = np.array([[866.683, 0, 643.041], [0, 866.683, 356.543], [0, 0, 1]])
C_d, rpy_d = solve(Kd, 'K = 드라이버 값 (fx 917.8)')
C_c, rpy_c = solve(Kc, 'K = 체커보드 case2 (fx 866.7)')
print('\n[비교] 지금 시뮬레이터: Position', C0.tolist(), '(로봇 베이스', np.round(C0 - BASE, 3).tolist(), ') Rotation 0 80 0 (연직에서 10.0°)')
fx = 917.784; print('\n[XML 내부값, 드라이버 K] Resolution 1280 720 · Focal_Length %.3f · Shift x %.4f' % (fx * 36 / 1280, (640 - 652.239) / 1280))
json.dump({'world_points': Pw.tolist(), 'real_uv': real_uv.tolist(), 'names': names,
           'driver': {'position': C_d.tolist(), 'rpy_deg': list(rpy_d)}, 'checker_case2': {'position': C_c.tolist(), 'rpy_deg': list(rpy_c)}},
          open(f'{S}/pnp_b_result.json', 'w'), indent=1)
