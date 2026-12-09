"""C-10: /target_joint_cmds 와 /joint_states 를 함께 기록한다 (joint7 값 · stamp · 수신 시각)."""
import json
import sys
import time

import rclpy
from sensor_msgs.msg import JointState

rclpy.init()
node = rclpy.create_node('c10_probe')
out = {'cmd': [], 'js': []}


def make(key):
    def cb(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        names = list(msg.name)
        value = msg.position[names.index('panda_joint7')] if 'panda_joint7' in names else None
        out[key].append((time.time(), stamp, value, len(names)))
    return cb


node.create_subscription(JointState, '/target_joint_cmds', make('cmd'), 200)
node.create_subscription(JointState, '/joint_states', make('js'), 200)
t0 = time.time()
while time.time() - t0 < float(sys.argv[2]):
    rclpy.spin_once(node, timeout_sec=0.005)
json.dump(out, open(sys.argv[1], 'w'))
