#!/usr/bin/env python3
"""Check K1 smoothing across a short input gap and an actual input loss.
Runs only the velocity smoother in an isolated local ROS domain; no CAN sender.
"""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
os.environ['ROS_DOMAIN_ID'] = os.environ.get('VELOCITY_TEST_DOMAIN_ID', '219')
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import ChangeState

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('profiles', ROOT / 'tool/start_navigation.py')
profiles = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profiles)
prepared = profiles.prepare('k1', 'mapped', {'hardware_file': str(ROOT / 'tool/test_data/robot_hardware.yaml')})
rclpy.init()
node = rclpy.create_node('velocity_continuity_fixture')
samples = []
node.create_subscription(Twist, '/cmd_vel', lambda m: samples.append(
    (time.monotonic(), m.linear.x, m.linear.y, m.angular.z)), 100)
pub = node.create_publisher(Twist, '/cmd_vel_nav', 10)
log_dir = Path(tempfile.mkdtemp(prefix='k1-velocity-test-'))
log = (log_dir / 'smoother.log').open('w')
proc = subprocess.Popen([
    '/opt/ros/humble/lib/nav2_velocity_smoother/velocity_smoother', '--ros-args',
    '--params-file', str(Path(prepared['directory']) / 'navigation.yaml'),
    '-r', 'cmd_vel:=cmd_vel_nav', '-r', 'cmd_vel_smoothed:=cmd_vel',
], stdout=log, stderr=subprocess.STDOUT)

def tick():
    rclpy.spin_once(node, timeout_sec=.005)
    assert proc.poll() is None

def wait(future):
    end = time.monotonic() + 5
    while not future.done() and time.monotonic() < end:
        tick()
    assert future.done(), 'Lifecycle response timed out'
    return future.result()

def run_for(seconds, publish=False):
    end = time.monotonic() + seconds
    previous = 0.
    while time.monotonic() < end:
        if publish and time.monotonic() - previous >= .05:
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = .2, .05, .1
            pub.publish(command)
            previous = time.monotonic()
        tick()

try:
    client = node.create_client(ChangeState, '/velocity_smoother/change_state')
    end = time.monotonic() + 5
    while not client.service_is_ready() and time.monotonic() < end:
        tick()
    assert client.service_is_ready()
    for transition in (1, 3):
        req = ChangeState.Request(); req.transition.id = transition
        assert wait(client.call_async(req)).success
    run_for(1.3, publish=True)
    gap_start = time.monotonic()
    run_for(.35)
    during_gap = [s for s in samples if gap_start + .1 <= s[0] <= gap_start + .35]
    assert len(during_gap) >= 5 and min(s[1] for s in during_gap) > .15, during_gap
    run_for(.3, publish=True)
    loss_start = time.monotonic()
    run_for(1.5)
    # Nav2 emits a final zero and then becomes quiet until a new command.
    assert samples and samples[-1][0] > loss_start + .5
    assert sum(abs(v) for v in samples[-1][1:]) < .001, samples[-1]
    late_motion = [s for s in samples if s[0] > loss_start + 1.0 and
                   sum(abs(v) for v in s[1:]) >= .001]
    assert not late_motion, late_motion
    print('PASS: 350 ms upstream gap preserves continuous velocity; sustained input loss stops all axes.')
    print('Artifacts:', log_dir)
finally:
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill(); proc.wait()
    log.close(); node.destroy_node(); rclpy.shutdown()
