#!/usr/bin/env python3
"""Run the selected delivered navigation BT with synthetic pose/map feedback.
Uses an isolated local ROS domain. Does not start a chassis driver or transmit CAN.
"""
import importlib.util,math,os,signal,subprocess,time,tempfile
from pathlib import Path
import rclpy,yaml
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry,OccupancyGrid
from geometry_msgs.msg import Twist,TransformStamped
from std_msgs.msg import Header,UInt64
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_msgs.msg import TFMessage
ROOT=Path(__file__).resolve().parents[1];TASK=Path(tempfile.mkdtemp(prefix='nav-bt-regression-'))
os.environ['ROS_DOMAIN_ID']=os.environ.get('NAV_BT_TEST_DOMAIN_ID','214')
os.environ['ROS_LOCALHOST_ONLY']='1'
print('Isolated BT regression artifacts:',TASK,flush=True)
spec=importlib.util.spec_from_file_location('profiles',ROOT/'tool/start_navigation.py');p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
model=os.environ.get('PROBE_ROBOT','k1')
if model not in ('l1','k1'):raise ValueError('PROBE_ROBOT must be l1 or k1')
mode=os.environ.get('PROBE_MODE','mapped')
if mode not in ('mapped','unmapped'):raise ValueError('PROBE_MODE must be mapped or unmapped')
r=p.prepare(model,mode,{'hardware_file':str(ROOT/'tool/test_data/robot_hardware.yaml')});config=yaml.safe_load((Path(r['directory'])/'navigation.yaml').read_text())
g=config['global_costmap']['global_costmap']['ros__parameters'];g['plugins']=['static_layer','global_obstacle_layer','inflation_layer'] if mode=='mapped' else ['obstacle_layer','inflation_layer'];g['width']=10;g['height']=10;g['resolution']=.1
l=config['local_costmap']['local_costmap']['ros__parameters'];l['plugins']=['obstacle_layer','inflation_layer']
config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']=str(ROOT/'src/bringup/behavior_trees'/('navigate_to_pose_map_guarded_recovery.xml' if mode=='mapped' else 'navigate_to_pose_guarded_recovery.xml'))
for section in config.values():
 if isinstance(section,dict) and 'ros__parameters' in section:section['ros__parameters']['use_sim_time']=False
cfg=TASK/f'nav-bt-{model}-probe.yaml';cfg.write_text(yaml.safe_dump(config))
rclpy.init();node=rclpy.create_node('guarded_nav_simulator');velocity=[0.,0.,0.];pose=[0.,0.,0.];commands=[];attempts=[];acks=[];progress=[]
def cmd(m):velocity[:]=[m.linear.x,m.linear.y,m.angular.z];commands.append(tuple(velocity))
node.create_subscription(Twist,'/cmd_vel',cmd,10)
for topic,values in [('/navigation/follow_path_attempt',attempts),('/navigation/follow_path_attempt_ack',acks),('/navigation/follow_path_progress',progress)]:
 node.create_subscription(UInt64,topic,lambda m,v=values:v.append(m.data),10)
tfp=node.create_publisher(TFMessage,'/tf',100);odomp=node.create_publisher(Odometry,'/Odometry',10);wheelp=node.create_publisher(Odometry,'/chassis/state',10);obsp=[node.create_publisher(PointCloud2,t,10) for t in ['/obstacles/blocking','/obstacles/global_blocking','/cloud_registered_body']]
map_pub=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=100;grid.info.height=100;grid.info.resolution=.1;grid.info.origin.position.x=-5.;grid.info.origin.position.y=-5.;grid.info.origin.orientation.w=1.;grid.data=[0]*10000
log=(TASK/f'nav-bt-controller-{model}.log').open('w');proc=subprocess.Popen(['ros2','launch','nav2_bringup','navigation_launch.py',f'params_file:={cfg}','use_composition:=False','autostart:=true','use_sim_time:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
previous=time.monotonic();last_map=0.;last_obstacle=0.
def tick():
 global previous,last_map,last_obstacle
 now=time.monotonic();dt=min(.04,now-previous);previous=now;vx,vy,w=velocity;yaw=pose[2];pose[0]+=(vx*math.cos(yaw)-vy*math.sin(yaw))*dt;pose[1]+=(vx*math.sin(yaw)+vy*math.cos(yaw))*dt;pose[2]+=w*dt
 stamp=node.get_clock().now().to_msg();tr=TransformStamped();tr.header=Header(stamp=stamp,frame_id='odom');tr.child_frame_id='base_link';tr.transform.translation.x=pose[0];tr.transform.translation.y=pose[1];tr.transform.rotation.z=math.sin(pose[2]/2);tr.transform.rotation.w=math.cos(pose[2]/2)
 fixed=TransformStamped();fixed.header=Header(stamp=stamp,frame_id='map');fixed.child_frame_id='odom';fixed.transform.rotation.w=1.;tfp.publish(TFMessage(transforms=[fixed,tr]));od=Odometry();od.header=Header(stamp=stamp,frame_id='odom');od.child_frame_id='base_link';od.pose.pose.position.x=pose[0];od.pose.pose.position.y=pose[1];od.pose.pose.orientation=tr.transform.rotation;od.twist.twist.linear.x=vx;od.twist.twist.linear.y=vy;od.twist.twist.angular.z=w;odomp.publish(od);wheelp.publish(od)
 if now-last_map>.4:grid.header.stamp=stamp;map_pub.publish(grid);last_map=now
 if now-last_obstacle>.09:
  cloud=create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),[])
  for publisher in obsp:publisher.publish(cloud)
  last_obstacle=now
 rclpy.spin_once(node,timeout_sec=.005);assert proc.poll() is None,'stack exited'
def wait(f,timeout=25):
 start=time.monotonic()
 while not f.done() and time.monotonic()-start<timeout:tick()
 assert f.done(),'future timeout'
 return f.result()
try:
 action=ActionClient(node,NavigateToPose,'/navigate_to_pose');deadline=time.monotonic()+20
 while not action.server_is_ready() and time.monotonic()<deadline:tick()
 assert action.server_is_ready()
 state=node.create_client(GetState,'/bt_navigator/get_state');active=False;deadline=time.monotonic()+20
 while time.monotonic()<deadline:
  tick()
  if state.service_is_ready():
   answer=wait(state.call_async(GetState.Request()),timeout=3)
   if answer.current_state.id==3:active=True;break
 assert active,'BT navigator did not activate'
 settle=time.monotonic()+1.0
 while time.monotonic()<settle:tick()
 goal=NavigateToPose.Goal();goal.pose.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='map' if mode=='mapped' else 'odom');goal.pose.pose.position.x=.7;goal.pose.pose.position.y=.15;goal.pose.pose.orientation.w=1.
 handle=wait(action.send_goal_async(goal));assert handle.accepted
 result=wait(handle.get_result_async(),timeout=25)
 print('status=',result.status,'pose=',pose,'attempts=',len(attempts),'acks=',len(acks),'progress=',len(progress),'nonzero commands=',sum(abs(x)+abs(y)+abs(w)>.01 for x,y,w in commands),flush=True)
 assert result.status==4,(result.status,pose)
 if mode=='mapped':
  assert attempts and any(x in acks for x in attempts),'No BT/TEB acknowledgement'
  assert progress,'No measured progress'
 assert pose[0]>.5,'No executed motion'
 print('PASS',model,mode,'full behavior tree -> planner/controller -> smoothed holonomic motion -> success; no chassis/CAN node',flush=True)
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 log.close();node.destroy_node();rclpy.shutdown()
