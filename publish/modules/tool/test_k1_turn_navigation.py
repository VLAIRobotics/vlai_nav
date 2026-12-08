#!/usr/bin/env python3
"""Actual Nav2 + dry-run K1 driver in a 1m L corridor. No CAN socket."""
import importlib.util, math, os, signal, struct, subprocess, tempfile, time
from pathlib import Path
os.environ['ROS_DOMAIN_ID'] = os.environ.get('K1_TURN_TEST_DOMAIN_ID', '223')
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy, yaml
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Bool, Header, String, UInt8MultiArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_msgs.msg import TFMessage
ROOT = Path(__file__).resolve().parents[1]; ART = Path(tempfile.mkdtemp(prefix='k1-turn-regression-'))
print('Artifacts:', ART, flush=True)
spec=importlib.util.spec_from_file_location('profiles', ROOT/'tool/start_navigation.py')
p=importlib.util.module_from_spec(spec); spec.loader.exec_module(p)
mode=os.environ.get('PROBE_MODE','mapped')
if mode not in ('mapped','unmapped'): raise ValueError('PROBE_MODE must be mapped or unmapped')
prepared=p.prepare('k1',mode,{'hardware_file':str(ROOT/'tool/test_data/robot_hardware.yaml')})
config=yaml.safe_load((Path(prepared['directory'])/'navigation.yaml').read_text())
g=config['global_costmap']['global_costmap']['ros__parameters']
g.update(plugins=['static_layer','inflation_layer'] if mode=='mapped' else ['obstacle_layer','inflation_layer'], width=10,height=10,resolution=.1)
l=config['local_costmap']['local_costmap']['ros__parameters']
l.update(plugins=['temporal_obstacle_layer','obstacle_layer','inflation_layer'])
# The synthetic source is world-fixed and already removes the floor.
if mode=='unmapped':
 l['temporal_obstacle_layer']={'plugin':'bringup::TemporalObstacleLayer','enabled':True,
  'observation_topic':'/obstacles/blocking','subcell_geometry':True,'point_retention_time':1.,'observation_timeout':1.}
config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']=str(ROOT/'src/bringup/behavior_trees'/('navigate_to_pose_map_guarded_recovery.xml' if mode=='mapped' else 'navigate_to_pose_guarded_recovery.xml'))
for section in config.values():
 if isinstance(section,dict) and 'ros__parameters' in section: section['ros__parameters']['use_sim_time']=False
cfg=ART/'navigation.yaml'; cfg.write_text(yaml.safe_dump(config))
rclpy.init(); node=rclpy.create_node('k1_turn_fixture')
pose=[0.,0.,0.]; velocity=[0.,0.,0.]; target=[0.,0.,0.]; upstream=[]; frames=[]; safety=[]

def output(msg):
 raw=struct.unpack('<hhhBB',bytes(msg.data)); target[:]=[raw[0]*.00106066017178,-raw[1]*.00106066017178,-raw[2]*.00106066017178/.37688]
 frames.append((time.monotonic(),*target))
node.create_subscription(UInt8MultiArray,'/chassis/dry_run_frame',output,100)
node.create_subscription(Twist,'/cmd_vel',lambda m:upstream.append((time.monotonic(),m.linear.x,m.linear.y,m.angular.z)),100)
latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(String,'/chassis/safety_status',lambda m:safety.append((time.monotonic(),m.data)),latched)
tfp=node.create_publisher(TFMessage,'/tf',100)
odomp=node.create_publisher(Odometry,'/Odometry',10); wheelp=node.create_publisher(Odometry,'/chassis/state',10)
obsp=[node.create_publisher(PointCloud2,t,10) for t in ['/obstacles/blocking','/patchworkpp/nonground','/patchworkpp/ground']]
health=node.create_publisher(Bool,'/fastlio/health',1); auto=node.create_publisher(Bool,'/chassis/auto_command_valid',1); ready=node.create_publisher(Bool,'/navigation_ready',1)
map_pub=node.create_publisher(OccupancyGrid,'/map',latched)
grid=OccupancyGrid(); grid.header.frame_id='map'; grid.info.resolution=.05; grid.info.width=grid.info.height=160
# [-2,6] square, L corridor x=-.5..2.5/y=-.5.. .5 then x=1.5..2.5/y=-.5..2.5.
grid.info.origin.position.x=grid.info.origin.position.y=-2.; grid.info.origin.orientation.w=1.
grid.data=[0 if ((-.5<(-2+(x+.5)*.05)<2.5 and -.5<(-2+(y+.5)*.05)<.5) or (1.5<(-2+(x+.5)*.05)<2.5 and -.5<(-2+(y+.5)*.05)<2.5)) else 100 for y in range(160) for x in range(160)]
wall=[]
for i in range(151):
 t=i*.02
 wall.extend([(t-.5,-.5,.3),(2.5,t-.5,.3)])
 if t<=2.: wall.extend([(t-.5,.5,.3),(1.5,t+.5,.3)])
for i in range(51): wall.extend([(i*.02+1.5,2.5,.3),(-.5,i*.02-.5,.3)])
logs=[]; procs=[]
for name,args in [('nav2',['ros2','launch','nav2_bringup','navigation_launch.py',f'params_file:={cfg}','use_composition:=False','autostart:=true','use_sim_time:=false']),
 ('driver',[str(ROOT/'install/bringup/lib/bringup/chassis_driver'),'--ros-args','--params-file',str(Path(prepared['directory'])/'chassis.yaml'),'-p','dry_run:=true','-p','require_terrain:=false','-p','require_navigation_ready:=true'])]:
 log=(ART/f'{name}.log').open('w'); logs.append(log); procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
previous=time.monotonic(); last_map=last_cloud=0.
def tick():
 global previous,last_map,last_cloud
 now=time.monotonic(); dt=min(.04,now-previous);previous=now
 for i,decel in enumerate((.5,.5,.6)):velocity[i]+=max(-decel*dt,min(decel*dt,target[i]-velocity[i]))
 vx,vy,w=velocity; yaw=pose[2]; pose[0]+=(vx*math.cos(yaw)-vy*math.sin(yaw))*dt; pose[1]+=(vx*math.sin(yaw)+vy*math.cos(yaw))*dt;pose[2]+=w*dt
 # Check the actual 50cm square against the known corridor, independently of
 # the costmap/TEB/native guard. Include edge interiors at the concave turn.
 c,s=math.cos(pose[2]),math.sin(pose[2])
 for edge in range(4):
  corners=((.25,.25),(.25,-.25),(-.25,-.25),(-.25,.25))
  a,b=corners[edge],corners[(edge+1)%4]
  for sample in range(21):
   t=sample/20; bx=a[0]+(b[0]-a[0])*t; by=a[1]+(b[1]-a[1])*t
   x,y=pose[0]+c*bx-s*by,pose[1]+s*bx+c*by
   assert ((-.500001<=x<=2.500001 and -.500001<=y<=.500001) or
           (1.499999<=x<=2.500001 and -.500001<=y<=2.500001)), ('physical footprint left corridor',pose,x,y)
 stamp=node.get_clock().now().to_msg(); tr=TransformStamped();tr.header=Header(stamp=stamp,frame_id='odom');tr.child_frame_id='base_link';tr.transform.translation.x=pose[0];tr.transform.translation.y=pose[1];tr.transform.rotation.z=math.sin(pose[2]/2);tr.transform.rotation.w=math.cos(pose[2]/2)
 fixed=TransformStamped();fixed.header=Header(stamp=stamp,frame_id='map');fixed.child_frame_id='odom';fixed.transform.rotation.w=1.;tfp.publish(TFMessage(transforms=[fixed,tr]))
 od=Odometry();od.header=Header(stamp=stamp,frame_id='odom');od.child_frame_id='base_link';od.pose.pose.position.x=pose[0];od.pose.pose.position.y=pose[1];od.pose.pose.orientation=tr.transform.rotation;od.twist.twist.linear.x=vx;od.twist.twist.linear.y=vy;od.twist.twist.angular.z=w;odomp.publish(od);wheelp.publish(od)
 health.publish(Bool(data=True));auto.publish(Bool(data=True));ready.publish(Bool(data=True))
 if now-last_map>.4:grid.header.stamp=stamp;map_pub.publish(grid);last_map=now
 if now-last_cloud>.095:
  cloud=create_cloud_xyz32(Header(stamp=stamp,frame_id='odom'),wall)
  for publisher in obsp[:2]:publisher.publish(cloud)
  obsp[2].publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='odom'),[]));last_cloud=now
 rclpy.spin_once(node,timeout_sec=.005)
 assert all(x.poll() is None for x in procs),'process exited'
def wait(f,timeout=25):
 end=time.monotonic()+timeout
 while not f.done() and time.monotonic()<end: tick()
 assert f.done(),('timeout',pose,safety[-5:])
 return f.result()
try:
 action=ActionClient(node,NavigateToPose,'/navigate_to_pose');end=time.monotonic()+25
 while not action.server_is_ready() and time.monotonic()<end:tick()
 assert action.server_is_ready()
 client=node.create_client(GetState,'/bt_navigator/get_state');end=time.monotonic()+20
 while time.monotonic()<end:
  tick()
  if client.service_is_ready() and wait(client.call_async(GetState.Request()),3).current_state.id==3:break
 else:raise AssertionError('not active')
 settle=time.monotonic()+1.
 while time.monotonic()<settle:tick()
 goal=NavigateToPose.Goal();goal.pose.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map' if mode=='mapped' else 'odom');goal.pose.pose.position.x=2.;goal.pose.pose.position.y=2.;goal.pose.pose.orientation.z=math.sin(math.pi/4);goal.pose.pose.orientation.w=math.cos(math.pi/4)
 begin=time.monotonic();handle=wait(action.send_goal_async(goal));assert handle.accepted
 result=wait(handle.get_result_async(),70)
 moving=[s for s in frames if s[0]>begin+.5]
 print('status',result.status,'pose',pose,'duration',time.monotonic()-begin,'frames',len(moving),'nonzero',sum(sum(abs(v) for v in s[1:])>.01 for s in moving),'limited_statuses',sum('limited:' in s[1] for s in safety),flush=True)
 (ART/'samples.yaml').write_text(yaml.safe_dump({'frames':frames,'upstream':upstream,'safety':safety}))
 assert result.status==4,(result.status,pose,safety[-10:])
 assert pose[0]>1.85 and pose[1]>1.85
 limits=prepared['profile']['navigation']
 assert max(abs(s[2]) for s in moving)<=limits['lateral']+.00054, 'lateral CAN limit exceeded'
 assert min(s[1] for s in moving)>=-limits['reverse']-.00054, 'reverse CAN limit exceeded'
 positive_forward=sum(max(0.,s[1]) for s in moving)
 translation=sum(math.hypot(s[1],s[2]) for s in moving)
 forward_fraction=positive_forward/max(translation,1e-9)
 assert forward_fraction>=.8, ('forward preference not achieved',forward_fraction)
 print('Forward distance fraction:',round(forward_fraction,3),
       'max lateral speed:',round(max(abs(s[2]) for s in moving),4),flush=True)
 indices=[i for i,s in enumerate(moving) if sum(abs(v) for v in s[1:])>.01]
 assert indices, 'no chassis motion'
 run=worst=0
 for sample in moving[indices[0]:indices[-1]+1]:
  if sum(abs(v) for v in sample[1:])<=.01: run+=1; worst=max(worst,run)
  else: run=0
 assert worst<=10, ('excessive internal stop',worst)
 print('Longest internal zero run:',worst,'frames at 50Hz',flush=True)
 print('PASS',mode,'1m L corridor, actual TEB/smoother/full-body guard/dry CAN frames/feedback; no real CAN',flush=True)
finally:
 for proc in procs:
  if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
 for proc in procs:
  try:proc.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
 for log in logs:log.close()
 node.destroy_node();rclpy.shutdown()
