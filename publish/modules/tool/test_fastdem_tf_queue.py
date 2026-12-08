#!/usr/bin/env python3
"""Regression: defer ground input until matching TF, expire on TF loss, recover.
Run after sourcing ROS and this workspace. Starts no CAN or chassis process.
"""
import signal,subprocess,time,os,tempfile
from pathlib import Path
import numpy as np,yaml,rclpy
from grid_map_msgs.msg import GridMap
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
ROOT=Path(__file__).resolve().parents[1];TASK=Path(tempfile.mkdtemp(prefix='fastdem-tf-regression-'))
os.environ['ROS_DOMAIN_ID']=os.environ.get('FASTDEM_TEST_DOMAIN_ID','213')
os.environ['ROS_LOCALHOST_ONLY']='1'
print('Isolated TF regression artifacts:',TASK,flush=True)
cfg=yaml.safe_load((ROOT/'src/bringup/config/fastdem_local.yaml').read_text());cfg['map'].update(width=4.,height=4.);cfg['feature_extraction'].update(analysis_radius=.3,min_valid_neighbors=16,sparse_min_neighbors=6,min_observations=2);f=TASK/'delayed-tf.yaml';f.write_text(yaml.safe_dump(cfg))
rclpy.init();node=rclpy.create_node('delayed_tf_fixture');tfp=node.create_publisher(TFMessage,'/tf',100);cp=node.create_publisher(PointCloud2,'/patchworkpp/ground',5);samples=[]
def receive(m):
 layers=dict(zip(m.layers,m.data));n=np.asarray(layers['n_points'].data);s=np.asarray(layers['slope'].data);samples.append((time.monotonic(),int(np.sum(np.isfinite(s)&(n>=2)))))
node.create_subscription(GridMap,'/fastdem_node/postprocess/gridmap',receive,10)
points=[[float(x),float(y),-.25] for x in np.arange(-1.5,1.51,.05) for y in np.arange(-1.5,1.51,.05)]
log=(TASK/'delayed-tf-node.log').open('w');proc=subprocess.Popen([str(ROOT/'install/fastdem_ros2/lib/fastdem_ros2/fastdem_node'),'--ros-args','-p',f'config_file:={f}'],stdout=log,stderr=subprocess.STDOUT)
pending=[];last_cloud=0.;start=time.monotonic()
try:
 while time.monotonic()-start<10.:
  now=time.monotonic();elapsed=now-start;tf_enabled=elapsed<4. or elapsed>7.
  if now-last_cloud>.1:
   stamp=node.get_clock().now().to_msg();cp.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),points));last_cloud=now
   if tf_enabled:
    tr=TransformStamped();tr.header=Header(stamp=stamp,frame_id='odom');tr.child_frame_id='base_link';tr.transform.rotation.w=1.;pending.append((now+.22,tr))
  if not tf_enabled:pending.clear()
  while pending and pending[0][0]<=now:tfp.publish(TFMessage(transforms=[pending.pop(0)[1]]))
  rclpy.spin_once(node,timeout_sec=.005);assert proc.poll() is None
 active=[n for t,n in samples if 2.<t-start<4.];stale=[n for t,n in samples if 4.5<t-start<7.];recovered=[n for t,n in samples if t-start>8.5]
 print('TF delayed 220ms valid feature cells=',active,'TF absent expired cells=',stale,'resumed=',recovered,flush=True)
 assert active and max(active)>20,'Delayed TF starved the elevation map'
 assert stale and stale[-1]==0,'Stale TF incorrectly retained terrain validity'
 assert recovered and max(recovered)>20,'Map did not recover'
 print('PASS exact-time deferred integration, expiry on TF loss and recovery; no CAN',flush=True)
finally:
 proc.send_signal(signal.SIGINT)
 try:proc.wait(timeout=5)
 except subprocess.TimeoutExpired:proc.kill();proc.wait()
 log.close();node.destroy_node();rclpy.shutdown()
