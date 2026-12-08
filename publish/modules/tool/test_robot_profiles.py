import ast
import importlib.util
import json
from pathlib import Path
import unittest
import yaml
spec=importlib.util.spec_from_file_location('profiles',Path(__file__).with_name('start_navigation.py'))
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
class RobotProfiles(unittest.TestCase):
    def test_l1_and_k1_modes(self):
        for model in ('l1','k1'):
            for mode in ('mapped','unmapped'):
                with self.subTest(model=model,mode=mode):
                    r=p.prepare(model,mode,{'enable_chassis':'true','hardware_file':str(p.ROOT/'tool/test_data/robot_hardware.yaml')})
                    directory=Path(r['directory']);c=yaml.safe_load((directory/'navigation.yaml').read_text())
                    driver=yaml.safe_load((directory/'chassis.yaml').read_text())['chassis_driver']['ros__parameters']
                    teb=c['controller_server']['ros__parameters']['FollowPath']
                    lidar=json.loads((directory/'lidar.json').read_text())
                    ip='192.168.1.104' if model=='k1' else '192.168.1.194'
                    self.assertEqual(lidar['lidar_configs'][0]['ip'],ip)
                    self.assertEqual(lidar['MID360']['host_net_info'][0]['lidar_ip'],[ip])
                    self.assertEqual(lidar['MID360']['host_net_info'][0]['host_ip'],'192.168.1.5')
                    self.assertIn(f'lidar_config_path:={directory}/lidar.json',r['args'])
                    poly=ast.literal_eval(teb['footprint_model.vertices'])
                    if model=='k1':
                        self.assertEqual(teb['max_vel_y'],.05);self.assertEqual(teb['weight_kinematics_nh'],50.)
                        self.assertEqual(teb['weight_kinematics_forward_drive'],20.)
                        self.assertTrue(teb['global_plan_overwrite_orientation'])
                        self.assertFalse(teb['allow_init_with_backwards_motion'])
                        self.assertFalse(teb['enable_reverse_suppression']);self.assertFalse(teb['enable_safe_forward_retry'])
                        self.assertEqual(max(x for x,y in poly)-min(x for x,y in poly),.5)
                        self.assertEqual(max(y for x,y in poly)-min(y for x,y in poly),.5)
                        self.assertEqual(driver['drive_model'],'k1_omni');self.assertEqual(driver['send_rate'],50.)
                        self.assertEqual(driver['reverse_odometry_topic'],'/chassis/state')
                        self.assertEqual(driver['can_interface'],'can3')
                        self.assertIn('enable_k1_telemetry:=true',r['args'])
                        self.assertIn('point_filter_num:=3',r['args'])
                        self.assertEqual(driver['max_command_forward_speed'],.3)
                        self.assertEqual(driver['max_command_reverse_speed'],.1)
                        self.assertEqual(driver['max_command_lateral_speed'],.05)
                        self.assertEqual(driver['max_command_angular_speed'],.4)
                        self.assertEqual(teb['max_vel_x'],.3)
                        self.assertEqual(teb['max_vel_x_backwards'],.1)
                        self.assertEqual(teb['max_vel_theta'],.4)
                        self.assertEqual(teb['acc_lim_x'],.3)
                        self.assertEqual(teb['acc_lim_y'],.1)
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['max_velocity'],[.3,.05,.4])
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['min_velocity'],[-.1,-.05,-.4])
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['max_accel'],[.3,.1,.4])
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['max_decel'],[-.5,-.2,-.6])
                        self.assertEqual(teb['max_samples'],40)
                        self.assertEqual(teb['optimization_obstacle_distance'],1.)
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['velocity_timeout'],.5)
                        self.assertEqual(c['local_costmap']['local_costmap']['ros__parameters']['publish_frequency'],5.)
                        self.assertEqual(c['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']['inflation_radius'],.05 if mode=='mapped' else .1)
                        self.assertGreater(c['velocity_smoother']['ros__parameters']['max_velocity'][1],0)
                    else:
                        self.assertEqual(driver['drive_model'],'l1_diff')
                        self.assertEqual(driver['max_command_forward_speed'],.3)
                        self.assertEqual(c['velocity_smoother']['ros__parameters']['max_velocity'][1],0.)
                        self.assertEqual(max(y for x,y in poly)-min(y for x,y in poly),.34 if mode=='mapped' else .44)
    def test_height_and_can_override_reach_driver_and_launch(self):
        r=p.prepare('k1','mapped',{'can_interface':'can9','robot_height':'1.80','hardware_file':str(p.ROOT/'tool/test_data/robot_hardware.yaml')})
        d=yaml.safe_load((Path(r['directory'])/'chassis.yaml').read_text())
        self.assertEqual(d['chassis_driver']['ros__parameters']['can_interface'],'can9')
        self.assertIn('robot_height:=1.8',r['args']);self.assertIn('can_interface:=can9',r['args'])
if __name__=='__main__':unittest.main()
