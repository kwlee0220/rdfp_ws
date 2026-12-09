"""카메라 주기 측정 — 수신 건수와 시뮬레이터 stamp 간격 분포를 낸다.

    python3 cam_rate_probe.py <초>
"""
import statistics as st
import sys
import time
from collections import Counter

import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage, JointState

TOPICS = {
    '/camera_image/compressed': CompressedImage,
    '/camera_image_2/compressed': CompressedImage,
    '/output/panda_joint': JointState,
    '/clock': Clock,
}

rclpy.init()
node = rclpy.create_node('cam_rate_probe')
seen = {t: [] for t in TOPICS}


def make(topic):
    def cb(msg):
        stamp = msg.clock if topic == '/clock' else msg.header.stamp
        seen[topic].append((time.time(), stamp.sec + stamp.nanosec * 1e-9))
    return cb


for topic, kind in TOPICS.items():
    node.create_subscription(kind, topic, make(topic), 50)
t0 = time.time()
while time.time() - t0 < 3.0:
    rclpy.spin_once(node, timeout_sec=0.01)
for v in seen.values():
    v.clear()
duration = float(sys.argv[1])
t0 = time.time()
while time.time() - t0 < duration:
    rclpy.spin_once(node, timeout_sec=0.005)
for topic, rows in seen.items():
    if len(rows) < 2:
        print(f'{topic:28s} 수신 {len(rows)}건')
        continue
    stamps = [r[1] for r in rows]
    dt = [b - a for a, b in zip(stamps, stamps[1:])]
    hist = Counter(round(x * 1000, 1) for x in dt).most_common(4)
    sim_rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
    print(f'{topic:28s} 수신 {len(rows) / duration:6.2f} Hz · sim {sim_rate:6.2f} Hz · '
          f'stamp 간격 중앙 {st.median(dt) * 1000:6.1f} ms · 최빈 {hist}')
