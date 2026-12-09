"""카메라 XML 값 하나씩 바꿔 scene 재시작 → 한 장 저장 → 원복."""
import json, os, shutil, subprocess, sys, time
import rclpy
from sensor_msgs.msg import CompressedImage

WS = '/home/kwlee/development/ros/rdfp_ws'
DB = '/mnt/d/MMR-Build_260929/MMR_Database/Database'
BAK = f'{WS}/misc/fb_camera_calib/original_MMR-Build_260929'
OUT = f'{WS}/misc/fb_camera_calib/images/reflect_20261202'
FILES = {'vm': f'{DB}/VariableModel/t1__RGBCamera_1_vm.xml', 'ms': f'{DB}/ModelSystem/t1_ms.xml'}
TESTS = [  # (이름, 파일, 원래 문자열, 바꿀 문자열)
    ('position_z+0.1', 'ms', b'<Transform Position="-3.4 0 1.6" Rotation="0 80 0" />',
     b'<Transform Position="-3.4 0 1.7" Rotation="0 80 0" />'),
    ('rotation_y75', 'ms', b'<Transform Position="-3.4 0 1.6" Rotation="0 80 0" />',
     b'<Transform Position="-3.4 0 1.6" Rotation="0 75 0" />'),
    ('lens_shift_x0.1', 'vm', b'Shift="0 0"', b'Shift="0.1 0"'),
    ('focal_30', 'vm', b'Focal_Length="20.78461"', b'Focal_Length="30.0"'),
    ('fov_45', 'vm', b'Field_of_View="60.0"', b'Field_of_View="45.0"'),
    ('resolution_1280x720', 'vm', b'Resolution="640 480"', b'Resolution="1280 720"'),
    ('baseline_after', None, None, None),
]

def restore():
    for k, p in FILES.items():
        shutil.copy2(f'{BAK}/{os.path.basename(p)}', p)

def ros(cmd):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=180)

def restart_and_wait():
    ros('timeout 20 ros2 topic pub --once -w 1 /scene/stop std_msgs/msg/String "{data: \'\'}"')
    time.sleep(3)
    ros('timeout 20 ros2 topic pub --once -w 1 /scene/start std_msgs/msg/String "{data: \'\'}"')
    time.sleep(2)
    r = ros(f'PYTHONUNBUFFERED=1 timeout 120 {WS}/scripts/functionbay/fb_wait_chart.py')
    return r.returncode, (r.stdout.strip().splitlines() or [''])[-1]

def grab(node, name):
    got = {}
    sub = node.create_subscription(CompressedImage, '/camera_image/compressed', lambda m: got.setdefault('m', m), 10)
    time.sleep(1.0)  # 재시작 직후의 옛 프레임을 피한다
    got.clear(); end = time.time() + 20
    while 'm' not in got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_subscription(sub)
    m = got['m']; path = f'{OUT}/{name}.jpg'
    open(path, 'wb').write(bytes(m.data)); return path

os.makedirs(OUT, exist_ok=True)
rclpy.init(); node = rclpy.create_node('cam_reflect')
log = []
try:
    for name, key, old, new in TESTS:
        restore()
        if key:
            p = FILES[key]; data = open(p, 'rb').read()
            assert data.count(old) == 1, (name, data.count(old))
            open(p, 'wb').write(data.replace(old, new))
        code, last = restart_and_wait()
        path = grab(node, name)
        log.append({'test': name, 'file': key and os.path.basename(FILES[key]),
                    'change': new.decode() if new else 'original', 'chart_exit': code, 'chart': last, 'image': path})
        print(json.dumps(log[-1], ensure_ascii=False), flush=True)
finally:
    restore()
    same = all(open(p, 'rb').read() == open(f'{BAK}/{os.path.basename(p)}', 'rb').read() for p in FILES.values())
    print('RESTORED byte-identical:', same, flush=True)
    json.dump(log, open(f'{OUT}/log.json', 'w'), ensure_ascii=False, indent=1)
    node.destroy_node(); rclpy.shutdown()
