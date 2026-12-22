#!/usr/bin/env python3
"""Production hardware settings: generation, CLI routing and read-only checks.
No ROS nodes, network changes, CAN sockets or motor commands are used.
"""
import contextlib
import copy
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('profiles', ROOT / 'tool/start_navigation.py')
p = importlib.util.module_from_spec(spec); spec.loader.exec_module(p)

class ExecReplaced(Exception):
    pass

class RobotHardware(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='nav-hardware-test-')
        self.directory = Path(self.temp.name)
        self.cache = self.directory / '.cache/robot_profiles'; self.cache.mkdir(parents=True)
        self.cache_patch = patch.object(p, 'cache_root', return_value=self.cache); self.cache_patch.start()
        self.file = self.directory / 'unit.yaml'
        self.data = yaml.safe_load((ROOT / 'tool/test_data/robot_hardware.yaml').read_text())
        self.data['robot_id'] = 'K1-TEST-001'
        self.data['robot_model'] = 'k1'
        self.data['hardware']['k1'].update(can_interface='can9')
        self.data['hardware']['k1']['lidar'] = {'ip': '192.168.77.104', 'host_ip': '192.168.77.5', 'interface': 'eth7'}
        self.write()

    def tearDown(self):
        self.cache_patch.stop(); self.temp.cleanup()

    def write(self):
        self.file.write_text(yaml.safe_dump(self.data, sort_keys=False))

    def prepared(self, model='k1', mode='unmapped', **overrides):
        return p.prepare(model, mode, {'hardware_file': str(self.file), **overrides})

    def test_per_unit_values_reach_both_navigation_modes_and_mapping(self):
        for model in ('l1', 'k1'):
            self.data['robot_model'] = model
            self.data['hardware'][model] = copy.deepcopy(self.data['hardware']['k1'])
            install = {'robot_height': 1.75, 'sensor_height': .30, 'body_to_base_x': -.16,
                       'body_to_base_y': .02, 'body_to_base_roll': .01,
                       'body_to_base_pitch': -.45, 'body_to_base_yaw': .03}
            self.data['hardware'][model]['installation'] = install; self.write()
            for mode in ('unmapped', 'mapped', 'mapping'):
                with self.subTest(model=model, mode=mode):
                    result = self.prepared(model, mode); out = Path(result['directory'])
                    driver = yaml.safe_load((out / 'chassis.yaml').read_text())['chassis_driver']['ros__parameters']
                    lidar = json.loads((out / 'lidar.json').read_text())
                    self.assertEqual(driver['can_interface'], 'can9')
                    self.assertEqual(driver['drive_model'], 'k1_omni' if model == 'k1' else 'l1_diff')
                    self.assertEqual(lidar['lidar_configs'][0]['ip'], '192.168.77.104')
                    self.assertEqual(lidar['MID360']['host_net_info'][0]['host_ip'], '192.168.77.5')
                    for key, value in install.items(): self.assertIn(f'{key}:={value}', result['args'])
                    hw = yaml.safe_load((out / 'hardware_effective.yaml').read_text())
                    self.assertEqual(hw['robot_id'], 'K1-TEST-001')
                    self.assertEqual(hw['source_sha256'], hashlib.sha256(self.file.read_bytes()).hexdigest())
                    if mode == 'mapping':
                        command = result['mapping']['command']
                        self.assertIn('pcd_save_en:=false', command)
                        self.assertIn('body_to_base_pitch:=-0.45', command)
                        self.assertFalse(Path(result['mapping']['scan_dir']).exists())

    def test_mid360l_is_independent_of_chassis_and_mode(self):
        for robot in ('l1', 'k1'):
            self.data['robot_model'] = robot
            sensor = self.data['hardware'][robot]['lidar']
            sensor['model'] = 'mid360l'
            self.write()
            for mode in ('mapped', 'unmapped', 'mapping'):
                with self.subTest(robot=robot, mode=mode):
                    result = self.prepared(robot, mode)
                    args = result['mapping']['command'] if mode == 'mapping' else result['args']
                    launch = dict(a.split(':=', 1) for a in args if ':=' in a)
                    driver = json.loads(Path(launch['lidar_config_path']).read_text())
                    self.assertNotIn('MID360', driver)
                    self.assertEqual(driver['Mid360l']['host_net_info'][0]['lidar_ip'], [sensor['ip']])
                    self.assertEqual(driver['lidar_configs'][0]['ip'], sensor['ip'])
                    cfg = Path(launch['config_path']) / launch['config_file']
                    params = yaml.safe_load(cfg.read_text())['/**']['ros__parameters']
                    self.assertEqual(params['mapping']['extrinsic_T'], [-.02368, .02205, .04386])
                    self.assertEqual(params['point_filter_num'], 2)
                    self.assertEqual(launch['point_filter_num'], '2')
                    self.assertAlmostEqual(float(launch['body_to_base_x']), -.18 if robot == 'l1' else -.14)
                    self.assertEqual(params['common']['imu_topic'], '/livox/imu')
            sensor['model'] = 'mid360s'
            self.write()
            other = self.prepared(robot)
            self.assertIn('Mid360s', json.loads((Path(other['directory']) / 'lidar.json').read_text()))
            self.assertFalse(any('mid360l.yaml' in a for a in other['args']))
            sensor['model'] = 'mid360x'
            self.write()
            with self.assertRaisesRegex(ValueError, 'lidar.model'):
                self.prepared(robot)

    def test_mid360l_preview_and_launch_with_private_sdk(self):
        self.data['hardware']['k1']['lidar']['model'] = 'mid360l'
        self.write()
        argv = ['start_navigation.py', 'robot_model:=k1', f'hardware_file:={self.file}']
        sdk = self.directory / 'libvlai_livox_sdk.so'
        with patch.object(p, 'LOCAL_SDK', sdk), patch.object(sys, 'argv', argv), \
             patch.dict(p.os.environ), patch.object(p.os, 'execv') as execute, \
             contextlib.redirect_stdout(io.StringIO()):
            with patch.object(sys, 'argv', [*argv, '--prepare-only']):
                p.main()
            with self.assertRaisesRegex(ValueError, 'Mid-360L'):
                p.main()
            execute.assert_not_called()
            sdk.touch()
            self.commands = []
            with patch.object(p.subprocess, 'run', side_effect=self.fake_ip):
                p.check_hardware(self.prepared()['hardware'])
            self.assertIn(['ip', '-j', 'route', 'get', '192.168.77.104', 'oif', 'eth7'], self.commands)
            p.main()
            execute.assert_called_once()
            self.assertEqual(p.os.environ['VLAI_LIVOX_INTERFACE'], 'eth7')

    def test_cli_overrides_file_and_hardware_arguments_are_consumed(self):
        argv = ['start_navigation.py', 'robot_model:=k1', 'mode:=mapped',
                f'hardware_file:={self.file}', 'can_interface:=can7', 'lidar_ip:=192.168.78.104',
                'lidar_host_ip:=192.168.78.5', 'lidar_interface:=eth8',
                'sensor_height:=0.32', 'body_to_base_pitch:=-0.41']
        with patch.object(sys, 'argv', argv), patch.object(p.os, 'execv') as execute, contextlib.redirect_stdout(io.StringIO()):
            p.main()
        args = execute.call_args.args[1]
        self.assertIn('can_interface:=can7', args)
        self.assertIn('sensor_height:=0.32', args)
        self.assertIn('body_to_base_pitch:=-0.41', args)
        for prefix in ('hardware_file:=', 'lidar_ip:=', 'lidar_host_ip:=', 'lidar_interface:='):
            self.assertFalse(any(a.startswith(prefix) for a in args), prefix)
        lidar_file = next(a.split(':=', 1)[1] for a in args if a.startswith('lidar_config_path:='))
        self.assertEqual(json.loads(Path(lidar_file).read_text())['lidar_configs'][0]['ip'], '192.168.78.104')

    def test_locked_model_auto_selection_and_mismatch(self):
        self.assertEqual(self.prepared(None)['model'], 'k1')
        with self.assertRaisesRegex(ValueError, 'belongs to k1'): self.prepared('l1')
        self.data['robot_model'] = None; self.write()
        with self.assertRaisesRegex(ValueError, 'set robot_model'): self.prepared(None)
        self.assertEqual(self.prepared('l1')['model'], 'l1')

    def test_validation_rejects_typo_invalid_addresses_names_and_installation(self):
        cases = [('bad_ip', lambda d: d['hardware']['k1']['lidar'].update(ip='192.168.999.1')),
                 ('same_ip', lambda d: d['hardware']['k1']['lidar'].update(ip='192.168.77.5')),
                 ('can_typo', lambda d: d['hardware']['k1'].update(can_interfase='can1')),
                 ('bad_interface', lambda d: d['hardware']['k1'].update(can_interface='can3; reboot')),
                 ('bad_height', lambda d: d['hardware']['k1']['installation'].update(robot_height=-1)),
                 ('nan', lambda d: d['hardware']['k1']['installation'].update(sensor_height=float('nan'))),
                 ('bool_height', lambda d: d['hardware']['k1']['installation'].update(sensor_height=True)),
                 ('confirmation_type', lambda d: d['hardware']['k1']['installation'].update(height_confirmed='yes')),
                 ('degrees', lambda d: d['hardware']['k1']['installation'].update(body_to_base_pitch=-24)),
                 ('unknown', lambda d: d.update(can3='foo')),
                 ('schema_bool', lambda d: d.update(schema_version=True))]
        original = copy.deepcopy(self.data)
        for label, mutate in cases:
            with self.subTest(label=label):
                self.data = copy.deepcopy(original); mutate(self.data); self.write()
                with self.assertRaises((ValueError, yaml.YAMLError)): self.prepared()
        self.data = original; self.write()
        self.file.write_text(self.file.read_text() + '\nrobot_id: duplicate\n')
        with self.assertRaisesRegex(ValueError, 'duplicate'): self.prepared()

    def test_prepared_snapshot_does_not_follow_later_file_edits(self):
        first = self.prepared(); old = (Path(first['directory']) / 'chassis.yaml').read_bytes()
        self.data['hardware']['k1']['can_interface'] = 'can8'; self.write()
        second = self.prepared()
        self.assertNotEqual(first['directory'], second['directory'])
        self.assertEqual((Path(first['directory']) / 'chassis.yaml').read_bytes(), old)
        self.assertEqual(first['hardware']['can_interface'], 'can9')
        self.assertEqual(second['hardware']['can_interface'], 'can8')

    def test_explicit_height_can_remain_unconfirmed(self):
        installation = self.data['hardware']['k1']['installation']
        installation.update(robot_height=1.6, height_confirmed=False); self.write()
        result = self.prepared()
        self.assertEqual(result['profile']['geometry']['robot_height'], 1.6)
        self.assertFalse(result['profile']['geometry']['height_confirmed'])
        self.assertFalse(result['hardware']['height_confirmed'])
        installation['height_confirmed'] = True; self.write()
        self.assertTrue(self.prepared()['profile']['geometry']['height_confirmed'])

    def fake_ip(self, *args, **kwargs):
        command = args[0]; self.commands.append(command)
        if 'address' in command:
            data = [{'flags': ['UP'], 'addr_info': [{'family': 'inet', 'local': '192.168.77.5'}]}]
        elif 'route' in command: data = [{'dev': 'eth7', 'prefsrc': '192.168.77.5'}]
        else: data = [{'link_type': 'can', 'flags': ['UP'], 'linkinfo': {'info_data': {
            'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}}}}]
        return SimpleNamespace(stdout=json.dumps(data))

    def test_read_only_kernel_check_and_wrong_route(self):
        settings = self.prepared()['hardware']; self.commands = []
        with patch.object(p.subprocess, 'run', side_effect=self.fake_ip):
            result = p.check_hardware(settings)
        self.assertEqual(result['can_bitrate'], 1000000)
        self.assertTrue(all(c[0] == 'ip' and not set(c) & {'set', 'add', 'replace', 'del'} for c in self.commands))
        with patch.object(p.subprocess, 'run', side_effect=[
            SimpleNamespace(stdout=json.dumps([{'flags': ['UP'], 'addr_info': [{'family': 'inet', 'local': '192.168.77.5'}]}])),
            SimpleNamespace(stdout=json.dumps([{'dev': 'wlan0', 'prefsrc': '192.168.77.8'}]))]):
            with self.assertRaisesRegex(ValueError, 'route'): p.check_hardware(settings)

    def test_mapping_main_only_executes_sensor_launch_and_records_unit(self):
        scan_dir = self.directory / 'scan'
        argv = ['start_mapping', 'mode:=mapping', f'hardware_file:={self.file}', f'scan_dir:={scan_dir}']
        with patch.object(sys, 'argv', argv), patch.object(p.shutil, 'which', return_value='/mock/ros2'), \
             patch.object(p.os, 'execvp', side_effect=ExecReplaced) as sensor_exec, \
             patch.object(p.os, 'execv') as nav_exec, contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(ExecReplaced): p.main()
        nav_exec.assert_not_called()
        command = sensor_exec.call_args.args[1]
        self.assertEqual(command[:4], ['ros2', 'launch', 'bringup', 'livox_fastlio_bringup.launch.py'])
        self.assertEqual((self.cache.parent / 'latest_scan_dir.txt').read_text().strip(), str(scan_dir))
        self.assertEqual(yaml.safe_load((scan_dir / 'hardware_effective.yaml').read_text())['robot_id'], 'K1-TEST-001')
        self.assertTrue((scan_dir / 'robot_profile.json').is_file())
        with patch.object(sys, 'argv', argv), patch.object(p.shutil, 'which', return_value='/mock/ros2'), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'previous scan'): p.main()
        with self.assertRaisesRegex(ValueError, 'does not start a chassis'):
            self.prepared(mode='mapping', enable_chassis='true')

if __name__ == '__main__':
    unittest.main()
