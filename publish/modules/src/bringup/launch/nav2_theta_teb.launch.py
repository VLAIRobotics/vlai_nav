from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    config_path = LaunchConfiguration("config_path")
    params_file = LaunchConfiguration("params_file")
    sensor_height = LaunchConfiguration("sensor_height")
    ground_min_range = LaunchConfiguration("ground_min_range")
    ground_max_range = LaunchConfiguration("ground_max_range")
    ground_residual_xy_tolerance = LaunchConfiguration("ground_residual_xy_tolerance")
    ground_residual_z_tolerance = LaunchConfiguration("ground_residual_z_tolerance")
    visualize = LaunchConfiguration("visualize")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    body_to_base_x = LaunchConfiguration("body_to_base_x")
    body_to_base_y = LaunchConfiguration("body_to_base_y")
    body_to_base_roll = LaunchConfiguration("body_to_base_roll")
    body_to_base_pitch = LaunchConfiguration("body_to_base_pitch")
    body_to_base_yaw = LaunchConfiguration("body_to_base_yaw")
    enable_chassis = LaunchConfiguration("enable_chassis")
    enable_fastdem = LaunchConfiguration("enable_fastdem")
    robot_height = LaunchConfiguration("robot_height")
    clearance_margin = LaunchConfiguration("clearance_margin")
    fastlio_scan_publish_en = LaunchConfiguration("fastlio_scan_publish_en")
    chassis_params = {
        name: LaunchConfiguration(name)
        for name in (
            "cmd_vel_topic", "can_interface", "can_id", "max_raw_speed",
            "max_linear_speed", "max_angular_speed", "send_rate",
            "command_timeout", "require_perception", "perception_timeout",
            "require_fastlio_health", "fastlio_health_topic",
            "require_relocalization", "relocalization_topic", "relocalization_timeout",
            "terrain_topic", "terrain_frame", "terrain_max_age",
            "terrain_max_future_stamp_offset", "terrain_min_observations",
            "terrain_max_observation_age_frames", "terrain_min_confident_cells",
            "terrain_max_lethal_fraction", "terrain_slope_lethal_threshold",
            "terrain_residual_step_lethal_threshold", "terrain_roughness_lethal_threshold",
        )
    }

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("bringup"),
                    "launch",
                    "livox_fastlio_patchwork.launch.py",
                ]
            )
        ),
        launch_arguments={
            "config_file": config_file,
            "config_path": config_path,
            "sensor_height": sensor_height,
            "ground_min_range": ground_min_range,
            "ground_max_range": ground_max_range,
            "ground_residual_xy_tolerance": ground_residual_xy_tolerance,
            "ground_residual_z_tolerance": ground_residual_z_tolerance,
            "visualize": "false",
            "body_to_base_x": body_to_base_x,
            "body_to_base_y": body_to_base_y,
            "body_to_base_roll": body_to_base_roll,
            "body_to_base_pitch": body_to_base_pitch,
            "body_to_base_yaw": body_to_base_yaw,
            "enable_fastdem": enable_fastdem,
            "robot_height": robot_height,
            "clearance_margin": clearance_margin,
            "use_sim_time": use_sim_time,
            "fastlio_path_en": "false",
            "fastlio_map_en": "false",
            "fastlio_scan_publish_en": fastlio_scan_publish_en,
            "fastlio_dense_publish_en": "false",
            "fastlio_scan_bodyframe_pub_en": "true",
            "fastlio_pcd_save_en": "false",
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("nav2_bringup"),
                    "launch",
                    "navigation_launch.py",
                ]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": RewrittenYaml(
                source_file=params_file,
                param_rewrites={
                    "global_costmap.global_costmap.ros__parameters.terrain_layer.enabled":
                        enable_fastdem,
                    "local_costmap.local_costmap.ros__parameters.terrain_layer.enabled":
                        enable_fastdem,
                },
                convert_types=True,
            ),
            "autostart": autostart,
            "use_composition": "False",
            "use_respawn": "False",
        }.items(),
    )

    chassis_node = Node(
        package="bringup",
        executable="chassis_driver",
        name="chassis_driver",
        output="screen",
        condition=IfCondition(enable_chassis),
        parameters=[{
            "cmd_vel_topic": chassis_params["cmd_vel_topic"],
            "can_interface": chassis_params["can_interface"],
            "can_id": ParameterValue(chassis_params["can_id"], value_type=int),
            "max_raw_speed": ParameterValue(
                chassis_params["max_raw_speed"], value_type=int),
            "max_linear_speed": ParameterValue(
                chassis_params["max_linear_speed"], value_type=float),
            "max_angular_speed": ParameterValue(
                chassis_params["max_angular_speed"], value_type=float),
            "send_rate": ParameterValue(chassis_params["send_rate"], value_type=float),
            "command_timeout": ParameterValue(
                chassis_params["command_timeout"], value_type=float),
            "require_perception": ParameterValue(
                chassis_params["require_perception"], value_type=bool),
            "perception_timeout": ParameterValue(
                chassis_params["perception_timeout"], value_type=float),
            "require_fastlio_health": ParameterValue(
                chassis_params["require_fastlio_health"], value_type=bool),
            "fastlio_health_topic": chassis_params["fastlio_health_topic"],
            "require_relocalization": ParameterValue(
                chassis_params["require_relocalization"], value_type=bool),
            "relocalization_topic": chassis_params["relocalization_topic"],
            "relocalization_timeout": ParameterValue(
                chassis_params["relocalization_timeout"], value_type=float),
            "require_terrain": ParameterValue(enable_fastdem, value_type=bool),
            "terrain_topic": chassis_params["terrain_topic"],
            "terrain_frame": chassis_params["terrain_frame"],
            "terrain_max_age": ParameterValue(
                chassis_params["terrain_max_age"], value_type=float),
            "terrain_max_future_stamp_offset": ParameterValue(
                chassis_params["terrain_max_future_stamp_offset"], value_type=float),
            "terrain_min_observations": ParameterValue(
                chassis_params["terrain_min_observations"], value_type=int),
            "terrain_max_observation_age_frames": ParameterValue(
                chassis_params["terrain_max_observation_age_frames"], value_type=int),
            "terrain_min_confident_cells": ParameterValue(
                chassis_params["terrain_min_confident_cells"], value_type=int),
            "terrain_max_lethal_fraction": ParameterValue(
                chassis_params["terrain_max_lethal_fraction"], value_type=float),
            "terrain_slope_lethal_threshold": ParameterValue(
                chassis_params["terrain_slope_lethal_threshold"], value_type=float),
            "terrain_residual_step_lethal_threshold": ParameterValue(
                chassis_params["terrain_residual_step_lethal_threshold"], value_type=float),
            "terrain_roughness_lethal_threshold": ParameterValue(
                chassis_params["terrain_roughness_lethal_threshold"], value_type=float),
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }, LaunchConfiguration("chassis_params_file")],
    )

    path_display_node = Node(
        package="bringup",
        executable="nav2_path_display_node",
        name="nav2_path_display",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "robot_length": ParameterValue(LaunchConfiguration("robot_length"), value_type=float),
            "robot_width": ParameterValue(LaunchConfiguration("robot_width"), value_type=float),
        }],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(visualize),
    )

    k1_telemetry_node = Node(
        package="bringup",
        executable="k1_telemetry_listener.py",
        name="k1_chassis_telemetry_listener",
        output="screen",
        parameters=[{"can_interface": LaunchConfiguration("can_interface")}],
        condition=IfCondition(LaunchConfiguration("enable_k1_telemetry")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="mid360.yaml",
                description="FAST-LIO 配置文件",
            ),
            DeclareLaunchArgument(
                "config_path",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("fast_lio"), "config"]
                ),
                description="FAST-LIO 配置目录",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("bringup"), "config", "nav2_theta_teb.yaml"]
                ),
                description="Nav2 参数文件",
            ),
            DeclareLaunchArgument("lidar_config_path", default_value=PathJoinSubstitution([
                FindPackageShare("livox_ros_driver2"), "config", "MID360_config.json"])),
            DeclareLaunchArgument("point_filter_num", default_value=""),
            DeclareLaunchArgument(
                "sensor_height",
                default_value="0.25",
                description="base_link 原点离地高度（米），请按实测值修改",
            ),
            DeclareLaunchArgument("robot_height", default_value="1.60"),
            DeclareLaunchArgument("clearance_margin", default_value="0.10"),
            DeclareLaunchArgument(
                "ground_min_range",
                default_value="0.25",
                description="Patchwork++ 地面估计最小水平距离（米）",
            ),
            DeclareLaunchArgument(
                "ground_max_range",
                default_value="80.0",
                description="Patchwork++ 地面估计最大水平距离（米）",
            ),
            DeclareLaunchArgument(
                "ground_residual_xy_tolerance",
                default_value="0.10",
                description="剔除与局部地面点 XY 距离阈值（米）",
            ),
            DeclareLaunchArgument(
                "ground_residual_z_tolerance",
                default_value="0.03",
                description="剔除低于局部地面且处于噪声范围内的残留高度阈值（米）",
            ),
            DeclareLaunchArgument(
                "visualize",
                default_value="true",
                description="是否启动现有 RViz",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="是否使用仿真时间",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="是否自动激活 Nav2 生命周期节点",
            ),
            DeclareLaunchArgument(
                "enable_chassis", default_value="true",
                description="是否启动 xArm CAN 底盘驱动",
            ),
            DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("can_interface", default_value="can3"),
            DeclareLaunchArgument("can_id", default_value="80"),
            DeclareLaunchArgument("max_raw_speed", default_value="800"),
            # Physical speed represented by raw +/- max_raw_speed.  These are
            # chassis calibration scales, not Nav2 navigation limits.
            DeclareLaunchArgument("max_linear_speed", default_value="0.83"),
            DeclareLaunchArgument("max_angular_speed", default_value="2.66"),
            DeclareLaunchArgument("send_rate", default_value="200.0"),
            DeclareLaunchArgument("command_timeout", default_value="0.5"),
            DeclareLaunchArgument("require_perception", default_value="true"),
            DeclareLaunchArgument(
                "perception_timeout", default_value="1.5",
                description="感知输入允许的最大间隔（秒）"),
            DeclareLaunchArgument(
                "require_fastlio_health", default_value="true",
                description="FAST-LIO 健康状态无效时停止底盘"),
            DeclareLaunchArgument(
                "fastlio_health_topic", default_value="/fastlio/health"),
            DeclareLaunchArgument(
                "fastlio_scan_publish_en", default_value="false",
                description=(
                    "是否发布 /cloud_registered 世界系点云。无图导航默认关闭以省算力；"
                    "叠加 static_map_filter 或 cloud_window_filter 等消费者时需置 true"),
            ),
            DeclareLaunchArgument(
                "require_relocalization", default_value="false",
                description="是否要求 small_gicp 重定位心跳才能放行底盘"),
            DeclareLaunchArgument(
                "relocalization_topic", default_value="/small_gicp/relocalization_status"),
            DeclareLaunchArgument(
                "relocalization_timeout", default_value="1.0",
                description="重定位接受结果的最大间隔（秒）"),
            DeclareLaunchArgument(
                "terrain_topic", default_value="/fastdem/postprocess/gridmap"),
            DeclareLaunchArgument("terrain_frame", default_value="odom"),
            DeclareLaunchArgument("terrain_max_age", default_value="1.5"),
            DeclareLaunchArgument("terrain_max_future_stamp_offset", default_value="0.1"),
            DeclareLaunchArgument("terrain_min_observations", default_value="3"),
            DeclareLaunchArgument("terrain_max_observation_age_frames", default_value="3"),
            DeclareLaunchArgument("terrain_min_confident_cells", default_value="20"),
            DeclareLaunchArgument("terrain_max_lethal_fraction", default_value="0.90"),
            DeclareLaunchArgument("terrain_slope_lethal_threshold", default_value="35.0"),
            DeclareLaunchArgument(
                "terrain_residual_step_lethal_threshold", default_value="0.25"),
            DeclareLaunchArgument(
                "terrain_roughness_lethal_threshold", default_value="0.25"),
            DeclareLaunchArgument(
                "enable_fastdem",
                default_value="true",
                description="导航模式是否启动 FastDEM 地形输入和 terrain_layer",
            ),
            DeclareLaunchArgument("body_to_base_x", default_value="-0.18"),
            DeclareLaunchArgument("body_to_base_y", default_value="0.0"),
            DeclareLaunchArgument("body_to_base_roll", default_value=""),
            DeclareLaunchArgument("body_to_base_pitch", default_value=""),
            DeclareLaunchArgument(
                "body_to_base_yaw",
                default_value="0.0",
                description="body 到机器人中心 base_link 的 Yaw（弧度）",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("bringup"), "rviz", "unmapped_navigation.rviz"]
                ),
                description="无图导航RViz配置",
            ),
            DeclareLaunchArgument("chassis_params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("bringup"), "config", "chassis_defaults.yaml"])),
            DeclareLaunchArgument("robot_length", default_value="0.55"),
            DeclareLaunchArgument("robot_width", default_value="0.44"),
            DeclareLaunchArgument("enable_k1_telemetry", default_value="false"),
            GroupAction(actions=[perception_launch], scoped=True),
            nav2_launch,
            path_display_node,
            rviz_node,
            k1_telemetry_node,
            chassis_node,
        ]
    )
