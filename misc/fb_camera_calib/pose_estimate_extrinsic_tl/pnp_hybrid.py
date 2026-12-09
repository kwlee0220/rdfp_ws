import json, numpy as np, cv2, sys
S = sys.argv[1]
exec(open(f'{S}/pnp_b.py').read().split('# ── 1.')[0])          # 같은 헬퍼(sim_camera · backproject · M · BASE)
d = json.load(open(f'{S}/pnp_b_result.json'))
Pw = np.array(d['world_points']); real_uv = np.array(d['real_uv']); names = d['names']
img = cv2.imread('data/251124_checkerboard/extrinsic_tl.png'); g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
ok, corners = cv2.findChessboardCorners(g, (11, 8))
assert ok, 'board not found'
corners = cv2.cornerSubPix(g, corners, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-3))
obj = np.zeros((88, 3)); obj[:, :2] = np.mgrid[0:11, 0:8].T.reshape(-1, 2) * 0.02
def run(K, label):
    _, rvec, tvec = cv2.solvePnP(obj, corners, K, None)
    rms = np.sqrt(np.mean(np.sum((cv2.projectPoints(obj, rvec, tvec, K, None)[0].reshape(-1, 2) - corners.reshape(-1, 2)) ** 2, 1)))
    Rcb, _ = cv2.Rodrigues(rvec); t = tvec.ravel()
    n_c = Rcb[:, 2]                                              # 보드 z 축(카메라 좌표)
    # 실 나사 픽셀 → 보드 평면(카메라 좌표)
    rays = np.linalg.solve(K, np.c_[real_uv, np.ones(4)].T).T
    s = (n_c @ t) / (rays @ n_c); Xc = rays * s[:, None]
    Xb = (Rcb.T @ (Xc - t).T).T                                  # 보드 좌표 (z≈0)
    # 강체 정렬: 보드 좌표 → 세계 (나사 4점 + 법선 끝점). 카메라가 탁자 위에 오도록 법선 부호를 고른다
    cam_b = -Rcb.T @ t                                           # 보드 좌표의 카메라 중심
    up_b = np.array([0, 0, -1.0]) if cam_b[2] < 0 else np.array([0, 0, 1.0])
    A = np.vstack([Xb, Xb[0] + up_b * 0.2]); B = np.vstack([Pw, Pw[0] + np.array([0, 0, 0.2])])
    ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); Rwb_board = Vt.T @ D @ U.T; tw = cb - Rwb_board @ ca
    fit = np.linalg.norm((Rwb_board @ Xb.T).T + tw - Pw, axis=1)
    Cw = Rwb_board @ cam_b + tw
    Rwc = Rwb_board @ Rcb.T; Rwbody = Rwc @ M.T
    pitch = np.degrees(np.arcsin(-Rwbody[2, 0])); roll = np.degrees(np.arctan2(Rwbody[2, 1], Rwbody[2, 2])); yaw = np.degrees(np.arctan2(Rwbody[1, 0], Rwbody[0, 0]))
    tilt = np.degrees(np.arccos(-Rwc[2, 2]))
    sp = np.linalg.norm(Xb[0] - Xb[1]), np.linalg.norm(Xb[2] - Xb[3])
    print(f'\n[{label}] 보드 PnP rms {rms:.2f} px · 보드까지 {np.linalg.norm(t):.3f} m')
    print(f'  실 나사 간격(보드 평면): 왼쪽 {sp[0]:.3f} m · 오른쪽 {sp[1]:.3f} m  (시뮬레이터 모델 0.114 · 0.111)')
    print(f'  나사 정렬 잔차 {np.round(fit * 1000, 1).tolist()} mm')
    print(f'  Position (세계)        {np.round(Cw, 3).tolist()}')
    print(f'  Position (로봇 베이스) {np.round(Cw - BASE, 3).tolist()}')
    print(f'  Rotation  {roll:+.2f} {pitch:+.2f} {yaw:+.2f}   (roll pitch yaw deg, 연직에서 {tilt:.1f}°)')
    return Cw, (roll, pitch, yaw)
Kd = np.array([[917.784, 0, 652.239], [0, 917.479, 351.602], [0, 0, 1]])
Kc = np.array([[866.683, 0, 643.041], [0, 866.683, 356.543], [0, 0, 1]])
Cd, rd = run(Kd, 'K 드라이버 (fx 917.8)'); Cc, rc = run(Kc, 'K 체커보드 case2 (fx 866.7)')
json.dump({'driver': {'position': Cd.tolist(), 'rpy_deg': list(rd)}, 'checker_case2': {'position': Cc.tolist(), 'rpy_deg': list(rc)}}, open(f'{S}/pnp_hybrid_result.json', 'w'), indent=1)
print('\n지금 시뮬레이터: Position [-3.4, 0, 1.6] (로봇 베이스 [0, 0.35, 0.753]) · Rotation 0 80 0 · 연직에서 10.0°')
