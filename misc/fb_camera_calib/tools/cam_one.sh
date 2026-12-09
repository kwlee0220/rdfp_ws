#!/usr/bin/env bash
# 사용: cam_one.sh <시험 이름>   — /scene/start → 차트 대기 → 한 장 저장 → 기준과 비교
set -e
NAME="$1"; WS=/home/kwlee/development/ros/rdfp_ws
OUT=$WS/misc/fb_camera_calib/images/reflect_20261202; BASE=$WS/misc/fb_camera_calib/images/I2_t1_baseline_20261202_141337.jpg
cd $WS
env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin TERM=dumb OUT="$OUT" NAME="$NAME" BASE="$BASE" bash -c '
source .rdfprc >/dev/null 2>&1
timeout 20 ros2 topic pub --once -w 1 /scene/start std_msgs/msg/String "{data: \"\"}" >/dev/null; sleep 2
PYTHONUNBUFFERED=1 timeout 120 ./scripts/functionbay/fb_wait_chart.py 2>&1 | tail -1
timeout 40 python3 - <<"PY"
import os, time, rclpy, cv2, numpy as np
from sensor_msgs.msg import CompressedImage
rclpy.init(); n = rclpy.create_node("grab"); g = {}
n.create_subscription(CompressedImage, "/camera_image/compressed", lambda m: g.setdefault("m", m), 10)
t = time.time() + 20
while "m" not in g and time.time() < t: rclpy.spin_once(n, timeout_sec=0.5)
p = os.path.join(os.environ["OUT"], "app_restart_" + os.environ["NAME"] + ".jpg"); open(p, "wb").write(bytes(g["m"].data))
a = cv2.imread(os.environ["BASE"], 0); b = cv2.imread(p, 0)
print("saved", p, "size", b.shape[::-1])
if a.shape == b.shape:
    print("MAE %.2f" % np.mean(np.abs(a.astype(np.float32) - b.astype(np.float32))))
orb = cv2.ORB_create(3000); ka, da = orb.detectAndCompute(a, None); kb, db = orb.detectAndCompute(b, None)
m = sorted(cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db), key=lambda x: x.distance)[:300]
A, inl = cv2.estimateAffinePartial2D(np.float32([ka[x.queryIdx].pt for x in m]), np.float32([kb[x.trainIdx].pt for x in m]))
print("inliers %d  scale %.4f  rot %+.2f deg  t (%+.1f, %+.1f) px" % (int(inl.sum()), np.hypot(A[0,0], A[1,0]), np.degrees(np.arctan2(A[1,0], A[0,0])), A[0,2], A[1,2]))
PY'
