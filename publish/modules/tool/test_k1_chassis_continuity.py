#!/usr/bin/env python3
"""Exercise the real K1 protection/command timer with synthetic inputs, no CAN.
Checks continuous safe slowing, immediate fresh recovery, inertia and fail-stop.
"""
import importlib.util
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
os.environ['ROS_DOMAIN_ID'] = os.environ.get('K1_DRIVER_TEST_DOMAIN_ID', '222')
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from nav2_msgs.msg import Costmap
from std_msgs.msg import Bool, Header, String, UInt8MultiArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_msgs.msg import TFMessage
ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('profiles', ROOT / 'tool/start_navigation.py')
profiles = importlib.util.module_from_spec(spec); spec.loader.exec_module(profiles)
prepared = profiles.prepare('k1', 'unmapped', {'hardware_file': str(ROOT / 'tool/test_data/robot_hardware.yaml')})
rclpy.init(); node = rclpy.create_node('k1_driver_continuity_fixture')
frames = []; statuses = []
node.create_subscription(UInt8MultiArray, '/chassis/dry_run_frame', lambda m: frames.append(
    (time.monotonic(), *struct.unpack('<hhhBB', bytes(m.data)))), 100)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(String, '/chassis/safety_status', lambda m: statuses.append(m.data), latched)
pubs = {key: node.create_publisher(kind, topic, qos) for key, kind, topic, qos in [
    ('cmd', Twist, '/cmd_vel', 10), ('state', Odometry, '/chassis/state', 10),
    ('auto', Bool, '/chassis/auto_command_valid', 1), ('health', Bool, '/fastlio/health', 1),
    ('ready', Bool, '/navigation_ready', 1), ('obstacle', PointCloud2, '/patchworkpp/nonground', 10),
    ('tf', TFMessage, '/tf', 10), ('cost', Costmap, '/local_costmap/costmap_raw', latched)]}
artifacts = Path(tempfile.mkdtemp(prefix='k1-driver-continuity-'))
log = (artifacts / 'driver.log').open('w')
proc = subprocess.Popen([str(ROOT / 'install/bringup/lib/bringup/chassis_driver'), '--ros-args',
    '--params-file', str(Path(prepared['directory']) / 'chassis.yaml'), '-p', 'dry_run:=true',
    '-p', 'require_terrain:=false', '-p', 'require_navigation_ready:=true'], stdout=log, stderr=subprocess.STDOUT)

def tick(command=(0., 0., 0.), seconds=1., wall_x=None, wall_y=None, state=True, auto=True,
         health=True, cost=True, send_cmd=True, measured=(0., 0., 0.)):
    begin = len(frames); end = time.monotonic() + seconds
    while time.monotonic() < end:
        stamp = node.get_clock().now().to_msg()
        tr = TransformStamped(); tr.header = Header(stamp=stamp, frame_id='odom')
        tr.child_frame_id = 'base_link'; tr.transform.rotation.w = 1.
        pubs['tf'].publish(TFMessage(transforms=[tr]))
        od = Odometry(); od.header = Header(stamp=stamp, frame_id='odom')
        od.child_frame_id = 'base_link'; od.pose.pose.orientation.w = 1.
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = measured
        if state: pubs['state'].publish(od)
        pubs['auto'].publish(Bool(data=auto)); pubs['health'].publish(Bool(data=health))
        pubs['ready'].publish(Bool(data=True))
        pubs['obstacle'].publish(create_cloud_xyz32(Header(stamp=stamp, frame_id='base_link'), []))
        if cost:
            grid = Costmap(); grid.header = Header(stamp=stamp, frame_id='odom')
            grid.metadata.layer = 'master'; grid.metadata.size_x = grid.metadata.size_y = 120
            grid.metadata.resolution = .05; grid.metadata.origin.position.x = grid.metadata.origin.position.y = -3.
            grid.metadata.origin.orientation.w = 1.; grid.data = [0] * 14400
            if wall_x is not None:
                x = round((wall_x + 3.) / .05)
                for y in range(40, 81): grid.data[y * 120 + x] = 254
            if wall_y is not None:
                y = round((wall_y + 3.) / .05)
                for x in range(40, 81): grid.data[y * 120 + x] = 254
            pubs['cost'].publish(grid)
        if send_cmd:
            cmd = Twist(); cmd.linear.x, cmd.linear.y, cmd.angular.z = command; pubs['cmd'].publish(cmd)
        for _ in range(2): rclpy.spin_once(node, timeout_sec=.005)
        assert proc.poll() is None, proc.poll()
    return frames[begin:]

def stopped(data):
    assert len(data) >= 8 and all(s[1:4] == (0, 0, 0) for s in data[-8:]), data[-10:]

try:
    tick(seconds=1.5)
    clear = tick((.3, 0., 0.))
    assert max(s[1] for s in clear[-20:]) >= 280, clear[-10:]
    limited = tick((.3, 0., 0.), wall_x=.45, seconds=2.)
    tail = limited[-35:]
    assert tail and all(0 < s[1] < 280 for s in tail), tail
    assert max(b[0] - a[0] for a, b in zip(tail, tail[1:])) < .12, tail
    assert any(s.startswith('limited:') for s in statuses), statuses[-10:]
    print('PASS unsafe full-speed request becomes continuous verified lower speed', flush=True)
    # A wall within the actual stopping trajectory must stop even at low request speed.
    stopped(tick((.3, 0., 0.), wall_x=.40, measured=(.3, 0., 0.)))
    print('PASS measured inertia cannot be bypassed by scaling', flush=True)
    # Current overlap remains a hard stop. Once the obstacle clears, no fixed 500ms latch.
    stopped(tick((.3, 0., 0.), wall_x=.20))
    start = time.monotonic(); recovered = tick((.3, 0., 0.), seconds=.4)
    moving = [s for s in recovered if s[1] > 0]
    assert moving and moving[0][0] - start < .25, recovered
    assert max(s[1] for s in recovered) < 200, recovered  # recovery ramps up
    print('PASS fresh safe input resumes promptly with gradual speed recovery', flush=True)
    tick(seconds=1.2)
    lateral = tick((0., .05, 0.), wall_y=.45, seconds=1.8)[-35:]
    assert lateral and all(-280 < s[2] < 0 for s in lateral), lateral
    tick(seconds=1.2)
    turning = tick((0., 0., .4), wall_y=.30, seconds=1.8)[-35:]
    assert turning and all(-140 < s[3] < 0 for s in turning), turning
    print('PASS strafe and yaw also slow continuously while preserving the full body', flush=True)
    for label, kwargs in [('AUTO', {'auto': False}), ('health', {'health': False}),
                          ('telemetry', {'state': False}), ('costmap', {'cost': False}),
                          ('watchdog', {'send_cmd': False})]:
        tick((.15, .05, .1), seconds=1.2)
        stopped(tick((.15, .05, .1), seconds=1.2, **kwargs))
        print('PASS fail-stop:', label, flush=True)
    print('PASS no CAN socket used; artifacts:', artifacts, flush=True)
finally:
    if proc.poll() is None: proc.send_signal(signal.SIGINT)
    try: proc.wait(timeout=5)
    except subprocess.TimeoutExpired: proc.kill(); proc.wait()
    log.close(); node.destroy_node(); rclpy.shutdown()
