#!/usr/bin/env python3
"""Select a robot profile and prepare one of the shared navigation pipelines."""
import copy
import json
import ipaddress
import math
import os
import hashlib
import re
import subprocess
import shutil
from datetime import datetime
from pathlib import Path
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[1]
LIVOX_KEYS = {'mid360': 'MID360', 'mid360s': 'Mid360s', 'mid360l': 'Mid360l'}
LOCAL_SDK = ROOT / 'install/livox_ros_driver2/lib/libvlai_livox_sdk.so'
INSTALLATION_KEYS = {'robot_height', 'sensor_height', 'body_to_base_x',
                     'body_to_base_y', 'body_to_base_roll', 'body_to_base_pitch',
                     'body_to_base_yaw'}
HARDWARE_KEYS = INSTALLATION_KEYS | {
    'hardware_file', 'can_interface', 'lidar_ip', 'lidar_host_ip', 'lidar_interface'}


class HardwareLoader(yaml.SafeLoader):
    """Reject duplicate keys instead of silently selecting a different device."""


def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise ValueError(f'duplicate hardware YAML key: {key}')
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


HardwareLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def _config_mapping(value, allowed, label):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a YAML mapping')
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f'{label}: unknown fields {sorted(map(str, unknown))}')
    return value


def _interface(value, label):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', value):
        raise ValueError(f'{label} must be a Linux interface name, e.g. can3 or enP8p1s0')
    return value


def load_hardware(model, overrides):
    filename = Path(overrides.get('hardware_file', ROOT / 'config/robot_hardware.yaml')).expanduser().resolve()
    if not filename.is_file():
        raise ValueError(f'Hardware file not found: {filename}. Copy config/robot_hardware.example.yaml to config/robot_hardware.yaml and configure this robot, or pass hardware_file:=PATH.')
    raw = filename.read_bytes()
    data = _config_mapping(yaml.load(raw, Loader=HardwareLoader),
                           {'schema_version', 'robot_id', 'robot_model', 'hardware'}, 'hardware file')
    if type(data.get('schema_version')) is not int or data['schema_version'] != 1:
        raise ValueError('hardware schema_version must be 1')
    robot_id = data.get('robot_id')
    if not isinstance(robot_id, str) or not robot_id.strip() or '\n' in robot_id or '\r' in robot_id:
        raise ValueError('robot_id must be a nonempty single-line string')
    locked_model = data.get('robot_model')
    if locked_model is not None:
        if not isinstance(locked_model, str) or locked_model.lower() not in ('l1', 'k1'):
            raise ValueError('hardware robot_model must be l1, k1 or null')
        locked_model = locked_model.lower()
    model = model.lower() if isinstance(model, str) else locked_model
    if model not in ('l1', 'k1'):
        raise ValueError('set robot_model in the hardware file or use a L1/K1 entry script')
    if locked_model and model != locked_model:
        raise ValueError(f'hardware belongs to {locked_model}, but {model} was requested; select the correct hardware_file')
    models = _config_mapping(data.get('hardware'), {'l1', 'k1'}, 'hardware')
    selected = _config_mapping(models.get(model), {'can_interface', 'lidar', 'installation'}, f'hardware.{model}')
    lidar = dict(_config_mapping(selected.get('lidar'), {'model', 'ip', 'host_ip', 'interface'}, f'hardware.{model}.lidar'))
    sensor = lidar.get('model', 'mid360')
    if not isinstance(sensor, str) or sensor.lower() not in LIVOX_KEYS:
        raise ValueError('lidar.model must be mid360, mid360s or mid360l')
    lidar['model'] = sensor.lower()
    for key, cli in [('ip', 'lidar_ip'), ('host_ip', 'lidar_host_ip'), ('interface', 'lidar_interface')]:
        if cli in overrides:
            lidar[key] = overrides[cli]
    for key in ('ip', 'host_ip'):
        if not isinstance(lidar.get(key), str):
            raise ValueError(f'lidar.{key} must be an IPv4 address string')
        address = ipaddress.IPv4Address(lidar[key])
        if address.is_unspecified or address.is_multicast or str(address) == '255.255.255.255':
            raise ValueError(f'lidar.{key} must be a unicast IPv4 address')
        lidar[key] = str(address)
    if lidar['ip'] == lidar['host_ip']:
        raise ValueError('lidar IP and host IP must be different')
    lidar['interface'] = _interface(lidar.get('interface'), 'lidar.interface')
    can_interface = _interface(overrides.get('can_interface', selected.get('can_interface')), 'can_interface')
    installation = dict(_config_mapping(selected.get('installation', {}), INSTALLATION_KEYS | {'height_confirmed'},
                                         f'hardware.{model}.installation'))
    height_confirmed = installation.pop('height_confirmed', None)
    if height_confirmed is not None and type(height_confirmed) is not bool:
        raise ValueError('installation.height_confirmed must be true, false or null')
    installation.update({k: v for k, v in overrides.items() if k in INSTALLATION_KEYS})
    installation = {k: v for k, v in installation.items() if v is not None}
    for key, value in installation.items():
        if isinstance(value, bool):
            raise ValueError(f'installation.{key} must be a number')
        number = float(value)
        if not math.isfinite(number) or (key in ('robot_height', 'sensor_height') and number <= 0):
            raise ValueError(f'installation.{key} must be finite and heights must be positive')
        if key in ('body_to_base_roll', 'body_to_base_pitch', 'body_to_base_yaw') and abs(number) > math.pi:
            raise ValueError(f'installation.{key} must use radians in [-pi, pi]')
        installation[key] = number
    return model, {
        'schema_version': 1, 'robot_id': robot_id, 'robot_model': model,
        'source_file': str(filename), 'source_sha256': hashlib.sha256(raw).hexdigest(),
        'can_interface': can_interface, 'lidar': lidar, 'installation_overrides': installation,
        'height_confirmed': height_confirmed,
        'cli_overrides': {k: v for k, v in overrides.items() if k in HARDWARE_KEYS and k != 'hardware_file'},
    }


def check_hardware(settings):
    """Read kernel configuration only; never set interfaces or open a CAN sender."""
    def ip_json(*args):
        result = subprocess.run(['ip', '-j', *args], check=True, capture_output=True, text=True)
        return json.loads(result.stdout)
    lidar = settings['lidar']
    devices = ip_json('address', 'show', 'dev', lidar['interface'])
    if len(devices) != 1 or 'UP' not in devices[0].get('flags', []):
        raise ValueError(f'lidar interface {lidar["interface"]} is not UP')
    addresses = {a.get('local') for a in devices[0].get('addr_info', []) if a.get('family') == 'inet'}
    if lidar['host_ip'] not in addresses:
        raise ValueError(f'{lidar["interface"]} does not have host IP {lidar["host_ip"]}; configure Linux networking first')
    route_args = ['route', 'get', lidar['ip']]
    if LOCAL_SDK.is_file():
        # Match the SDK's SO_BINDTODEVICE lookup even on overlapping Wi-Fi subnets.
        route_args.extend(['oif', lidar['interface']])
    route = ip_json(*route_args)
    if not route or route[0].get('dev') != lidar['interface'] or route[0].get('prefsrc', route[0].get('src')) != lidar['host_ip']:
        raise ValueError(f'route to {lidar["ip"]} does not use {lidar["interface"]}/{lidar["host_ip"]}; check host routes')
    devices = ip_json('-details', 'link', 'show', 'dev', settings['can_interface'])
    can = devices[0] if len(devices) == 1 else {}
    details = can.get('linkinfo', {}).get('info_data', {})
    if (can.get('link_type') != 'can' or 'UP' not in can.get('flags', []) or
            details.get('state') != 'ERROR-ACTIVE' or not details.get('bittiming', {}).get('bitrate')):
        raise ValueError(f'{settings["can_interface"]} must be UP, ERROR-ACTIVE and have a CAN bitrate configured')
    return {'lidar_interface': lidar['interface'], 'host_ip': lidar['host_ip'],
            'route': route[0], 'can_interface': settings['can_interface'],
            'can_bitrate': details['bittiming']['bitrate'], 'note': 'read-only configuration check; no LiDAR connection or motor test'}


def polygon(length, width):
    return [[length / 2, width / 2], [length / 2, -width / 2],
            [-length / 2, -width / 2], [-length / 2, width / 2]]


def atomic_yaml(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as f:
        yaml.safe_dump(value, f, sort_keys=False, allow_unicode=True)
        temporary = f.name
    os.replace(temporary, path)


def prepare(model, mode, overrides):
    if mode not in ('unmapped', 'mapped', 'mapping'):
        raise ValueError('mode must be unmapped/mapped/mapping')
    model, hardware = load_hardware(model, overrides)
    profile = yaml.safe_load((ROOT / f'src/bringup/config/robots/{model}.yaml').read_text())
    geo, nav = profile['geometry'], profile['navigation']
    profile = copy.deepcopy(profile)
    geo = profile['geometry']
    geo.update(hardware['installation_overrides'])
    if hardware['height_confirmed'] is not None:
        geo['height_confirmed'] = hardware['height_confirmed']
    for key in ('length', 'width', 'robot_height', 'sensor_height'):
        if not math.isfinite(geo[key]) or geo[key] <= 0:
            raise ValueError(f'positive finite {key} required')
    interface = hardware['can_interface']
    lidar = hardware['lidar']
    profile['can_interface'], profile['lidar'] = interface, copy.deepcopy(lidar)
    base = 'nav2_map_navigation.yaml' if mode == 'mapped' else 'nav2_theta_teb.yaml'
    params = yaml.safe_load((ROOT / 'src/bringup/config' / base).read_text())
    actual = polygon(geo['length'], geo['width'])
    footprint = polygon(geo['length'], geo['mapped_planning_width'] if mode == 'mapped' else geo['width'])
    for name in ('global_costmap', 'local_costmap'):
        params[name][name]['ros__parameters']['footprint'] = json.dumps(footprint)
    controller = params['controller_server']['ros__parameters']
    teb = controller['FollowPath']
    teb['footprint_model.vertices'] = json.dumps(footprint)
    teb.update(max_vel_x=nav['forward'], max_vel_x_backwards=nav['reverse'],
               max_vel_y=nav['lateral'], max_vel_theta=nav['angular'])
    params['velocity_smoother']['ros__parameters'].update(
        max_velocity=[nav['forward'], nav['lateral'], nav['angular']],
        min_velocity=[-nav['reverse'], -nav['lateral'], -nav['angular']],
        max_accel=nav['acceleration'], max_decel=[-x for x in nav['deceleration']])
    if model == 'k1':
        if max(nav['forward'], nav['reverse'], nav['lateral']) > .80 or nav['angular'] > 2.0:
            raise ValueError('K1 navigation speed exceeds the SDK axis limits')
        controller['odom_topic'] = '/chassis/state'
        teb.update({
            'odom_topic': '/chassis/state',
            'max_vel_x': nav['forward'], 'max_vel_x_backwards': nav['reverse'],
            'max_vel_y': nav['lateral'], 'max_vel_theta': nav['angular'],
            'acc_lim_x': nav['acceleration'][0], 'acc_lim_y': nav['acceleration'][1],
            'acc_lim_theta': nav['acceleration'][2],
            'weight_kinematics_nh': nav['heading_alignment_weight'],
            'weight_kinematics_forward_drive': nav['forward_preference_weight'],
            'weight_kinematics_turning_radius': 0.0,
            'enable_safe_forward_retry': False, 'enable_reverse_suppression': False,
            'min_obstacle_dist': nav['min_obstacle_dist'], 'inflation_dist': nav['inflation_dist'],
            'no_inner_iterations': 2, 'no_outer_iterations': 2, 'max_samples': 40,
            'optimization_obstacle_distance': nav['optimization_obstacle_distance'],
            'global_plan_viapoint_sep': 0.20, 'weight_viapoint': 20.0,
            'weight_shortest_path': 0.5, 'allow_init_with_backwards_motion': False,
            'global_plan_overwrite_orientation': True,
        })
        smoother = params['velocity_smoother']['ros__parameters']
        smoother.update({
            'max_velocity': [nav['forward'], nav['lateral'], nav['angular']],
            'min_velocity': [-nav['reverse'], -nav['lateral'], -nav['angular']],
            'max_accel': nav['acceleration'],
            'max_decel': [-x for x in nav['deceleration']],
            'odom_topic': '/chassis/state', 'velocity_timeout': nav['velocity_timeout'],
        })
        for name, key in [('global_costmap', 'global_inflation'), ('local_costmap', 'local_inflation')]:
            params[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] = nav[key]
        if mode == 'mapped':
            params['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']['inflation_radius'] = nav['mapped_global_inflation']
        params['local_costmap']['local_costmap']['ros__parameters']['publish_frequency'] = 5.0
        radius = math.hypot(geo['length'] / 2, geo['width'] / 2) + 0.025
        params['planner_server']['ros__parameters']['GridBased']['start_unknown_escape_radius'] = radius
        if 'start_unknown_escape_radius' in params['bt_navigator']['ros__parameters']:
            params['bt_navigator']['ros__parameters']['start_unknown_escape_radius'] = radius
    driver = copy.deepcopy(profile['chassis'])
    driver['can_interface'] = interface
    driver.update(max_command_forward_speed=nav['forward'],
                  max_command_reverse_speed=nav['reverse'],
                  max_command_lateral_speed=nav['lateral'],
                  max_command_angular_speed=nav['angular'])
    if model == 'k1':
        driver['reverse_footprint'] = [v for xy in actual for v in xy]
    # Unique files per invocation prevent a new run from changing a running robot's config.
    out = Path(tempfile.mkdtemp(prefix=f'{model}-{mode}-', dir=cache_root()))
    nav_file, driver_file, rviz_file = out / 'navigation.yaml', out / 'chassis.yaml', out / 'navigation.rviz'
    atomic_yaml(nav_file, params)
    atomic_yaml(driver_file, {'chassis_driver': {'ros__parameters': driver}})
    atomic_yaml(out / 'hardware_effective.yaml', hardware)
    lidar_file = out / 'lidar.json'
    lidar_config = json.loads((ROOT / 'src/livox_ros_driver2/config/MID360_config.json').read_text())
    sdk_key = LIVOX_KEYS[lidar['model']]
    network = lidar_config.pop('MID360')
    lidar_config[sdk_key] = network
    host = network['host_net_info'][0]
    host['lidar_ip'] = [lidar['ip']]
    host['host_ip'] = lidar['host_ip']
    lidar_config['lidar_configs'][0]['ip'] = lidar['ip']
    lidar_file.write_text(json.dumps(lidar_config, indent=2) + '\n')
    rviz_name = 'map_navigation.rviz' if mode == 'mapped' else 'unmapped_navigation.rviz'
    rviz = yaml.safe_load((ROOT / 'src/bringup/rviz' / rviz_name).read_text())
    def label(displays):
        for d in displays:
            if d.get('Topic', {}).get('Value') == '/navigation/actual_footprint':
                d['Name'] = f"实际车辆轮廓（{geo['length'] * 100:g}×{geo['width'] * 100:g}cm）"
            if 'Displays' in d:
                label(d['Displays'])
    label(rviz['Visualization Manager']['Displays'])
    atomic_yaml(rviz_file, rviz)
    enabled = overrides.get('enable_chassis', 'false').lower() in ('true', '1', 'yes', 'on')
    telemetry = overrides.get('enable_k1_telemetry', str(model == 'k1' and enabled).lower())
    args = [f'params_file:={nav_file}', f'chassis_params_file:={driver_file}',
            f'lidar_config_path:={lidar_file}',
            f'rviz_config:={rviz_file}', f'can_interface:={interface}',
            f'robot_length:={geo["length"]}', f'robot_width:={geo["width"]}',
            f'body_to_base_x:={geo["body_to_base_x"]}', f'sensor_height:={geo["sensor_height"]}',
            f'robot_height:={geo["robot_height"]}', f'enable_k1_telemetry:={telemetry}',
            'enable_chassis:=false']
    if mode == 'mapped':
        args += [f'self_filter_footprint:={json.dumps([v for xy in actual for v in xy])}',
                 f'saved_map_root:={ROOT}/PCD/{model}_saved_navigation']
        if model == 'k1':
            args.append('enable_safe_forward_retry:=false')
    if lidar['model'] == 'mid360l':
        # Mid-360L manual: IMU in the point-cloud frame (mm) = (23.68, -22.05, -43.86).
        # FAST-LIO requires the inverse translation in metres. Mount tilt is applied separately.
        fastlio = yaml.safe_load((ROOT / 'src/FAST_LIO_ROS2/config/mid360.yaml').read_text())
        params_l = fastlio['/**']['ros__parameters']
        params_l['mapping']['extrinsic_T'] = [-0.02368, 0.02205, 0.04386]
        params_l['point_filter_num'] = 2
        atomic_yaml(out / 'mid360l.yaml', fastlio)
        args += [f'config_path:={out}', 'config_file:=mid360l.yaml', 'point_filter_num:=2']
    elif model == 'k1':
        args.append(f'point_filter_num:={nav["point_filter_num"]}')
    for key in ('body_to_base_y', 'body_to_base_roll', 'body_to_base_pitch', 'body_to_base_yaw'):
        if key in hardware['installation_overrides']:
            args.append(f'{key}:={geo[key]}')
    result = {'model': model, 'mode': mode, 'profile': profile, 'hardware': hardware,
              'directory': str(out), 'args': args}
    if mode == 'mapping':
        result['mapping'] = mapping_invocation(result, overrides)
    return result


def cache_root():
    p = ROOT / '.cache/robot_profiles'
    p.mkdir(parents=True, exist_ok=True)
    return p


def mapping_invocation(result, overrides):
    if str(overrides.get('enable_chassis', 'false')).lower() not in ('false', '0', 'no', 'off'):
        raise ValueError('mapping does not start a chassis sender; omit enable_chassis or use false')
    suffix = Path(result['directory']).name.rsplit('-', 1)[-1]
    default_dir = ROOT / 'PCD' / f'{result["model"]}_scan_{datetime.now():%Y%m%d_%H%M%S}_{suffix}'
    scan_dir = Path(overrides.get('scan_dir', default_dir)).expanduser().resolve()
    values = {
        'config_file': 'mid360.yaml',
        'lidar_config_path': str(Path(result['directory']) / 'lidar.json'),
        'body_to_base_x': result['profile']['geometry']['body_to_base_x'],
        'enable_static_map_filter': 'true', 'static_map_file': str(scan_dir / 'clean_map.pcd'),
        'static_map_voxel_size': 0.10, 'point_filter_num': 3,
        'pcd_save_en': 'false', 'map_en': 'false', 'path_en': 'false',
        'dense_publish_en': 'true', 'scan_publish_en': 'true', 'visualize': 'true',
    }
    if result['hardware']['lidar']['model'] == 'mid360l':
        values.update(config_path=result['directory'], config_file='mid360l.yaml', point_filter_num=2)
    values.update({k: v for k, v in result['hardware']['installation_overrides'].items()
                   if k.startswith('body_to_base_')})
    allowed = {'config_file', 'config_path', 'visualize', 'window_radius', 'point_filter_num',
               'static_map_voxel_size', 'static_map_min_observations', 'static_map_min_duration',
               'static_map_candidate_timeout', 'static_map_confirmed_miss_limit',
               'static_map_archive_min_duration', 'static_map_archive_min_origin_separation',
               'static_map_ray_angular_resolution', 'static_map_min_range',
               'static_map_max_range', 'static_map_publish_period'}
    for key, value in overrides.items():
        if key in HARDWARE_KEYS or key in ('scan_dir', 'enable_chassis'):
            continue
        if key not in allowed:
            raise ValueError(f'unsupported mapping argument {key}; use hardware_file for hardware settings')
        values[key] = value
    return {'scan_dir': str(scan_dir), 'command': ['ros2', 'launch', 'bringup',
            'livox_fastlio_bringup.launch.py', *[f'{k}:={v}' for k, v in values.items()]]}


def main():
    args = sys.argv[1:]
    if '-h' in args or '--help' in args:
        print('Usage: start_navigation.py [robot_model:=l1|k1] mode:=unmapped|mapped|mapping [hardware_file:=PATH] [enable_chassis:=false] [robot_height:=METERS] [can_interface:=canN] [lidar_ip:=IPv4] [lidar_host_ip:=IPv4] [lidar_interface:=IFACE] [other launch arguments...] [--prepare-only | --check-hardware]\n'
              'Default hardware file: config/robot_hardware.yaml. Without robot_model, use the model locked in that file. Mapping supports scan_dir:=PATH and never starts a chassis sender.')
        return
    prepare_only = '--prepare-only' in args
    check_only = '--check-hardware' in args
    if prepare_only and check_only:
        raise ValueError('--prepare-only and --check-hardware are mutually exclusive')
    forwarded = [a for a in args if a not in ('--prepare-only', '--check-hardware')]
    values = dict(a.split(':=', 1) for a in forwarded if ':=' in a)
    model, mode = values.pop('robot_model', None), values.pop('mode', 'unmapped').lower()
    if mode in ('map', 'with_map'): mode = 'mapped'
    if mode in ('no_map', 'mapless'): mode = 'unmapped'
    for a in forwarded:
        if ':=' not in a:
            raise ValueError(f'expected name:=value, received {a!r}')
    result = prepare(model, mode, values)
    model = result['model']
    lidar = result['hardware']['lidar']
    if not prepare_only and lidar['model'] == 'mid360l' and not LOCAL_SDK.is_file():
        raise ValueError('Mid-360L requires the local Livox SDK2 and rebuilt driver. See deployment document 03.')
    if check_only:
        print(json.dumps({'hardware': result['hardware'], 'check': check_hardware(result['hardware'])},
                         ensure_ascii=False, indent=2))
        return
    if prepare_only:
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return
    os.environ['VLAI_LIVOX_INTERFACE'] = lidar['interface']
    geo = result['profile']['geometry']
    if model == 'k1' and not geo['height_confirmed']:
        print(f'[K1] robot_height={geo["robot_height"]:.2f}m is provisional; measure the maximum height and set installation.height_confirmed=true in the hardware file', flush=True)
    remaining = [a for a in forwarded if a.split(':=', 1)[0] not in HARDWARE_KEYS | {'robot_model', 'mode'}]
    script = 'start_narrow_map_navigation.sh' if mode == 'mapped' else 'start_nav2.sh'
    print(f'[{model.upper()} / {mode}] profile={ROOT}/src/bringup/config/robots/{model}.yaml; generated={result["directory"]}', flush=True)
    hw = result['hardware']
    print(f'[{model.upper()}] robot_id={hw["robot_id"]} hardware_file={hw["source_file"]}', flush=True)
    print(f'[{model.upper()}] lidar_model={lidar["model"]} lidar={lidar["ip"]} host={lidar["host_ip"]} interface={lidar["interface"]} can_interface={hw["can_interface"]}', flush=True)
    if mode == 'mapping':
        if shutil.which('ros2') is None:
            raise ValueError('ros2 is unavailable; source /opt/ros/humble/setup.bash and install/setup.bash first')
        scan_dir = Path(result['mapping']['scan_dir'])
        if (scan_dir / 'clean_map.pcd').exists() or (scan_dir / 'robot_profile.json').exists():
            raise ValueError(f'scan_dir already contains a previous scan; select a new directory: {scan_dir}')
        scan_dir.mkdir(parents=True, exist_ok=True)
        (scan_dir / 'robot_profile.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
        atomic_yaml(scan_dir / 'hardware_effective.yaml', hw)
        (cache_root().parent / 'latest_scan_dir.txt').write_text(str(scan_dir) + '\n')
        print(f'[{model.upper()} / mapping] scan_dir={scan_dir}; save with /static_map_save; no chassis sender', flush=True)
        os.execvp('ros2', result['mapping']['command'])
    os.execv('/bin/bash', ['bash', str(ROOT / 'tool' / script), *result['args'], *remaining])


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, KeyError, yaml.YAMLError, subprocess.SubprocessError) as error:
        raise SystemExit(f'Robot profile error: {error}')
