import ast
import importlib.util
import math
import re
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


CONFIG = Path(__file__).resolve().parents[1] / "config"
RVIZ = Path(__file__).resolve().parents[1] / "rviz"


class NavigationConfigTest(unittest.TestCase):
    def test_mapped_narrow_passage_parameters_are_consistent(self):
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        params = config["controller_server"]["ros__parameters"]
        teb = params["FollowPath"]
        self.assertEqual(params["controller_frequency"], 15.0)
        self.assertEqual((teb["no_inner_iterations"], teb["no_outer_iterations"]), (3, 2))
        smoother = config["velocity_smoother"]["ros__parameters"]
        self.assertEqual(smoother["smoothing_frequency"], 50.0)
        self.assertGreaterEqual(smoother["smoothing_frequency"], params["controller_frequency"])
        planner = config["planner_server"]["ros__parameters"]["GridBased"]
        self.assertEqual(planner["path_clearance_search_radius"], 0.50)
        checker = params["goal_checker"]
        for key in ("xy_goal_tolerance", "yaw_goal_tolerance"):
            self.assertEqual(teb[key], checker[key])
            self.assertEqual(checker[key], 0.10)
        self.assertLess(teb["min_obstacle_dist"], teb["inflation_dist"])
        self.assertAlmostEqual(teb["min_obstacle_dist"] *
                               teb["obstacle_association_cutoff_factor"], 0.40)
        self.assertEqual(teb["penalty_epsilon"], 0.02)
        self.assertLess(teb["penalty_epsilon"], teb["max_vel_x_backwards"])
        local = config["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertEqual((local["width"], local["height"], local["resolution"]), (6, 6, 0.05))
        self.assertEqual(teb["max_global_plan_lookahead_dist"], 2.5)
        self.assertLessEqual(teb["max_global_plan_lookahead_dist"], 0.85 * local["width"] / 2)

    def test_mapped_continuity_profile_preserves_physical_guards(self):
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        planner = config["planner_server"]["ros__parameters"]["GridBased"]
        self.assertTrue(planner["enforce_robot_clearance"])
        self.assertTrue(planner["enforce_turning_footprint"])
        self.assertEqual(planner["same_corridor_clearance_gain"], 0.025)
        local = config["local_costmap"]["local_costmap"]["ros__parameters"]
        global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertEqual(local["terrain_layer"]["hard_step_layer"], "step_edge")
        self.assertEqual(global_map["static_terrain_layer"]["live_step_layer"], "step_edge")
        self.assertTrue(local["terrain_layer"]["residual_step_hard_constraint"])
        launch = (CONFIG.parent / "launch/livox_fastlio_gicp_relocalization.launch.py").read_text()
        self.assertIn('"validity_timeout", default_value="8.0"', launch)
        self.assertIn('"max_consecutive_failures", default_value="10"', launch)
        self.assertIn('"tracking_frequency_hz", default_value="2.0"', launch)

    def test_vehicle_clearance_is_consistent_with_measured_height(self):
        package = CONFIG.parent
        for name in ("nav2_theta_teb.launch.py", "map_navigation.launch.py",
                     "livox_fastlio_patchwork.launch.py"):
            tree = ast.parse((package / "launch" / name).read_text())
            defaults = [
                item.value.value
                for node in ast.walk(tree)
                if isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name)
                and node.func.id == "DeclareLaunchArgument"
                and node.args and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == "robot_height"
                for item in node.keywords if item.arg == "default_value"
            ]
            self.assertEqual([float(value) for value in defaults], [1.6], name)
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        terrain = config["global_costmap"]["global_costmap"]["ros__parameters"][
            "static_terrain_layer"]
        self.assertAlmostEqual(terrain["robot_height"] + terrain["clearance_margin"], 1.7)

    def test_navigation_commands_fit_the_chassis_command_limits(self):
        for filename in ("nav2_theta_teb.yaml", "nav2_map_navigation.yaml"):
            with self.subTest(filename=filename):
                config = yaml.safe_load((CONFIG / filename).read_text())
                controller = config["controller_server"]["ros__parameters"]["FollowPath"]
                smoother = config["velocity_smoother"]["ros__parameters"]
                self.assertLessEqual(controller["max_vel_x"], 0.30)
                self.assertLessEqual(controller["max_vel_x_backwards"], 0.10)
                self.assertEqual(smoother["max_velocity"][0], controller["max_vel_x"])
                self.assertEqual(-smoother["min_velocity"][0],
                                 controller["max_vel_x_backwards"])
                self.assertEqual(smoother["max_velocity"][2], controller["max_vel_theta"])

    def test_local_terrain_and_recovery_frames(self):
        for filename in ("nav2_theta_teb.yaml", "nav2_map_navigation.yaml"):
            with self.subTest(filename=filename):
                config = yaml.safe_load((CONFIG / filename).read_text())
                local = config["local_costmap"]["local_costmap"]["ros__parameters"]
                plugins = local["plugins"]
                self.assertIn("terrain_layer", plugins)
                self.assertLess(plugins.index("obstacle_layer"), plugins.index("terrain_layer"))
                self.assertLess(plugins.index("terrain_layer"), plugins.index("inflation_layer"))
                terrain = local["terrain_layer"]
                self.assertEqual(terrain["plugin"], "nav2_terrain_layer::TerrainLayer")
                if filename == "nav2_map_navigation.yaml":
                    self.assertTrue(terrain["residual_step_hard_constraint"])
                self.assertTrue(terrain["enabled"])
                self.assertEqual(terrain["global_frame"], local["global_frame"])
                self.assertEqual(config["behavior_server"]["ros__parameters"]["global_frame"],
                                 local["global_frame"])

    def test_map_navigation_has_static_global_terrain_layer(self):
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        global_costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertEqual(
            global_costmap["plugins"],
            ["static_layer", "static_terrain_layer", "global_obstacle_layer", "inflation_layer"],
        )
        self.assertNotIn("obstacle_layer", global_costmap)
        static_terrain = global_costmap["static_terrain_layer"]
        self.assertEqual(static_terrain["plugin"], "nav2_terrain_layer::StaticTerrainLayer")
        self.assertEqual(static_terrain["global_frame"], "map")
        self.assertTrue(static_terrain["enabled"])
        self.assertTrue(global_costmap["static_layer"]["subscribe_to_updates"])
        self.assertFalse(static_terrain["hard_feature_constraints"])
        self.assertFalse(config["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"])

    def test_navigation_footprints_and_escape_radius(self):
        expected = [[0.275, 0.220], [0.275, -0.220],
                    [-0.275, -0.220], [-0.275, 0.220]]
        for filename in ("nav2_theta_teb.yaml", "nav2_map_navigation.yaml"):
            config = yaml.safe_load((CONFIG / filename).read_text())
            global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
            local_map = config["local_costmap"]["local_costmap"]["ros__parameters"]
            controller = config["controller_server"]["ros__parameters"]["FollowPath"]
            global_expected = (
                [[0.275, 0.170], [0.275, -0.170],
                 [-0.275, -0.170], [-0.275, 0.170]]
                if filename == "nav2_map_navigation.yaml" else expected)
            self.assertEqual(ast.literal_eval(global_map["footprint"]), global_expected)
            self.assertEqual(ast.literal_eval(local_map["footprint"]), global_expected)
            self.assertEqual(ast.literal_eval(controller["footprint_model.vertices"]), global_expected)
            if filename == "nav2_map_navigation.yaml":
                planner = config["planner_server"]["ros__parameters"]["GridBased"]
                radius = max(math.hypot(x, y) for x, y in expected) + 0.025
                self.assertAlmostEqual(planner["start_unknown_escape_radius"], radius, places=4)
                self.assertEqual(config["bt_navigator"]["ros__parameters"][
                    "start_unknown_escape_radius"], planner["start_unknown_escape_radius"])

    def test_map_navigation_tightens_residual_step_thresholds(self):
        rolling = yaml.safe_load((CONFIG / "nav2_theta_teb.yaml").read_text())
        mapping = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        reference = rolling["global_costmap"]["global_costmap"]["ros__parameters"]["terrain_layer"]
        rolling_local = rolling["local_costmap"]["local_costmap"]["ros__parameters"]
        rolling_local = rolling_local["terrain_layer"]
        mapping_local = mapping["local_costmap"]["local_costmap"]["ros__parameters"]
        mapping_local = mapping_local["terrain_layer"]
        feature_keys = (
            "slope_soft_threshold", "slope_lethal_threshold",
            "residual_step_soft_threshold", "residual_step_lethal_threshold",
            "roughness_soft_threshold", "roughness_lethal_threshold",
        )
        self.assertEqual({key: rolling_local[key] for key in feature_keys},
                         {key: reference[key] for key in feature_keys})
        map_residual_thresholds = {
            "residual_step_soft_threshold", "residual_step_lethal_threshold",
        }
        for key in feature_keys:
            if key not in map_residual_thresholds:
                self.assertEqual(mapping_local[key], reference[key])
        # 软/致命不再同值：0.03 没有过渡带，3 cm 残差直接成致命候选，通道里会被
        # 撒进几十格 254。软 0.02 先出梯度，致命抬到 0.05 才硬堵。
        self.assertEqual(mapping_local["residual_step_soft_threshold"], 0.02)
        self.assertEqual(mapping_local["residual_step_lethal_threshold"], 0.05)
        self.assertLess(
            mapping_local["residual_step_soft_threshold"],
            mapping_local["residual_step_lethal_threshold"])

    def test_gicp_rviz_shows_dense_map_and_pose_topics(self):
        config = yaml.safe_load((RVIZ / "gicp_relocalization.rviz").read_text())
        manager = config["Visualization Manager"]
        self.assertEqual(manager["Global Options"]["Fixed Frame"], "map")
        displays = manager["Displays"]
        topics = {
            display.get("Name"): display.get("Topic", {}).get("Value")
            for display in displays
        }
        self.assertEqual(topics["PCD Map"], "/small_gicp/prior_map_display")
        self.assertEqual(topics["Raw FAST-LIO Cloud in Map"], "/cloud_registered")
        raw_display = next(
            display for display in displays if display.get("Name") == "Raw FAST-LIO Cloud in Map")
        self.assertEqual(raw_display["Topic"]["Durability Policy"], "Volatile")
        self.assertEqual(raw_display["Topic"]["Reliability Policy"], "Best Effort")
        self.assertEqual(topics["Aligned Cloud"], "/small_gicp/aligned_cloud")
        self.assertEqual(topics["Localization Preview"], "/small_gicp/pose")
        optional_clouds = {
            "FAST-LIO Body Cloud": "/cloud_registered_body_downsampled",
            "Ground Cloud": "/patchworkpp/ground",
            "Ground Window": "/patchworkpp/ground_window",
            "Non-ground Cloud": "/patchworkpp/nonground",
        }
        for name, topic in optional_clouds.items():
            display = next(item for item in displays if item.get("Name") == name)
            self.assertEqual(display["Topic"]["Value"], topic)
            self.assertFalse(display["Enabled"])
        pcd_display = next(display for display in displays if display.get("Name") == "PCD Map")
        self.assertEqual(pcd_display["Topic"]["Durability Policy"], "Transient Local")

    def test_relocalization_and_navigation_are_separate_stages(self):
        gicp_launch = (Path(__file__).resolve().parents[1] / "launch" /
                       "livox_fastlio_gicp_relocalization.launch.py").read_text()
        map_launch = (Path(__file__).resolve().parents[1] / "launch" /
                      "map_navigation.launch.py").read_text()
        core_launch = (Path(__file__).resolve().parents[1] / "launch" /
                       "navigation_core.launch.py").read_text()
        self.assertNotIn("raw_cloud_topic", gicp_launch)
        self.assertIn('DeclareLaunchArgument("validity_timeout", default_value="8.0")',
                      gicp_launch)
        self.assertIn('"exit_after_localized", default_value="false"', gicp_launch)
        self.assertIn('"handoff_topic", default_value="/localization/map_odom_handoff"',
                      gicp_launch)
        self.assertIn('"use_relocalization_status": True', map_launch)
        self.assertNotIn("livox_fastlio_gicp_relocalization.launch.py", map_launch)
        self.assertIn("map_odom_handoff_node", core_launch)

    def test_fastlio_point_filter_override_is_optional_and_navigation_uses_three(self):
        mapping_launch = (Path(__file__).resolve().parents[2] / "FAST_LIO_ROS2" /
                          "launch" / "mapping.launch.py").read_text()
        headless_launch = (Path(__file__).resolve().parents[1] / "launch" /
                           "livox_fastlio_headless.launch.py").read_text()
        core_launch = (Path(__file__).resolve().parents[1] / "launch" /
                       "navigation_core.launch.py").read_text()
        self.assertIn("('point_filter_num', point_filter_num)", mapping_launch)
        self.assertIn("('point_filter_num', 'Preprocess point sampling interval; empty keeps YAML')",
                      mapping_launch)
        self.assertIn('DeclareLaunchArgument("point_filter_num", default_value="")',
                      headless_launch)
        self.assertIn('("point_filter_num", point_filter_num)', headless_launch)
        self.assertIn('DeclareLaunchArgument("point_filter_num", default_value="3")', core_launch)
        self.assertIn('"point_filter_num": LaunchConfiguration("point_filter_num")', core_launch)
        self.assertIn('"pcd_save_en": "false"', core_launch)

    def test_recovery_unknown_policy_matches_each_navigation_config(self):
        trees = Path(__file__).resolve().parents[1] / "behavior_trees"
        expectations = (
            ("nav2_theta_teb.yaml", "navigate_to_pose_guarded_recovery.xml", "true"),
            ("nav2_map_navigation.yaml",
             "navigate_to_pose_map_guarded_recovery.xml", "false"),
        )
        for filename, tree_name, allow_unknown in expectations:
            with self.subTest(filename=filename):
                config = yaml.safe_load((CONFIG / filename).read_text())
                bt_navigator = config["bt_navigator"]["ros__parameters"]
                self.assertTrue(bt_navigator["default_nav_to_pose_bt_xml"].endswith(tree_name))

                tree = ET.parse(trees / tree_name).getroot()
                recovery = tree.find(
                    ".//ReactiveSequence[@name='RecoveryForNonlethalGoal']")
                if filename == "nav2_map_navigation.yaml":
                    planner = config["planner_server"]["ros__parameters"]["GridBased"]
                    self.assertFalse(planner["allow_unknown"])
                    planning = tree.find(".//Sequence[@name='CheckGoalThenPlan']")
                    self.assertIsNotNone(planning)
                    self.assertEqual(
                        [child.tag for child in planning], ["PathCollisionFree", "ComputePathToPose"])
                    goal_gate = planning.find("PathCollisionFree")
                    self.assertIsNotNone(goal_gate)
                    self.assertEqual(goal_gate.get("check_path"), "false")
                    self.assertEqual(goal_gate.get("check_goal"), "true")
                    self.assertEqual(goal_gate.get("allow_unknown"), "false")
                    self.assertIsNotNone(tree.find(".//FollowPathRetry"))
                    self.assertFalse(tree.findall(".//UnknownPathGate"))
                    self.assertFalse(tree.findall(".//SignalFollowPathAttempt"))
                    continue

                self.assertIsNotNone(recovery)

                recovery_guards = recovery.findall(".//GoalCostSafe")
                self.assertEqual(len(recovery_guards), 5)
                self.assertTrue(all(
                    guard.get("allow_unknown") == allow_unknown for guard in recovery_guards))

                follow_path = tree.find(".//RecoveryNode[@name='FollowPath']")
                follow_guards = follow_path.findall(".//GoalCostSafe")
                self.assertEqual(len(follow_guards), 2)
                self.assertTrue(all(guard.get("allow_unknown") is None for guard in follow_guards))

        source = (Path(__file__).resolve().parents[1] / "src" /
                  "goal_cost_condition_bt_node.cpp").read_text()
        self.assertIn('BT::InputPort<bool>(\n        "allow_unknown", false', source)
        self.assertIn("Goal is in unknown space:", source)
        self.assertLess(source.index("if (cost == 255)"),
                        source.index("if (static_cast<int>(cost) >= max_cost_exclusive)"))

    def test_map_navigation_uses_baseline_goal_check_and_native_follow_path(self):
        trees = Path(__file__).resolve().parents[1] / "behavior_trees"
        tree = ET.parse(trees / "navigate_to_pose_map_guarded_recovery.xml").getroot()
        planning = tree.find(".//Sequence[@name='CheckGoalThenPlan']")
        self.assertIsNotNone(planning)
        self.assertEqual([child.tag for child in planning],
                         ["PathCollisionFree", "ComputePathToPose"])
        goal_check = planning.find("PathCollisionFree")
        self.assertEqual(goal_check.get("goal"), "{goal}")
        self.assertEqual(goal_check.get("check_path"), "false")
        self.assertEqual(goal_check.get("check_goal"), "true")
        self.assertEqual(goal_check.get("allow_unknown"), "false")
        self.assertEqual(planning.find("ComputePathToPose").get("goal"), "{goal}")
        self.assertFalse(tree.findall(".//SmoothPath"))
        retry = tree.find(".//FollowPathRetry")
        self.assertEqual([child.tag for child in retry], ["FollowPath", "PathCollisionFree"])
        self.assertEqual(retry.find("FollowPath").get("path"), "{path}")
        self.assertEqual(retry.find("PathCollisionFree").get("check_goal"), "true")
        self.assertFalse(tree.findall(".//RecoveryNode"))
        self.assertFalse(tree.findall(".//UnknownPathGate"))

        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        navigator = config["bt_navigator"]["ros__parameters"]
        planner = config["planner_server"]["ros__parameters"]["GridBased"]
        controller = config["controller_server"]["ros__parameters"]["FollowPath"]
        self.assertEqual(
            controller["reverse_suppression_attempt_topic"],
            "/navigation/follow_path_attempt")
        self.assertEqual(
            controller["follow_path_progress_topic"],
            "/navigation/follow_path_progress")
        self.assertEqual(
            controller["navigation_goal_status_topic"],
            "/navigate_to_pose_internal/_action/status")
        self.assertEqual(controller["reverse_suppression_timeout"], 3.0)
        self.assertAlmostEqual(controller["min_obstacle_dist"], 0.05)
        self.assertAlmostEqual(controller["inflation_dist"], 0.08)
        self.assertAlmostEqual(planner["w_clearance_cost"], 0.35)
        self.assertIn(
            "bringup_follow_path_retry_bt_node",
            navigator["plugin_lib_names"])
        self.assertAlmostEqual(navigator["start_unknown_escape_radius"], 0.3772)
        self.assertEqual(
            planner["start_unknown_escape_radius"], navigator["start_unknown_escape_radius"])
        self.assertFalse(planner["allow_unknown"])
        self.assertTrue(controller["include_costmap_obstacles"])
        self.assertEqual(controller["footprint_model.type"], "polygon")
        global_costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
        local_costmap = config["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertTrue(global_costmap["track_unknown_space"])
        self.assertTrue(global_costmap["static_layer"]["track_unknown_space"])
        self.assertNotIn("obstacle_layer", global_costmap["plugins"])
        self.assertNotIn("obstacle_layer", global_costmap)
        self.assertEqual(
            global_costmap["plugins"],
            ["static_layer", "static_terrain_layer", "global_obstacle_layer", "inflation_layer"])
        self.assertAlmostEqual(global_costmap["static_terrain_layer"]["robot_height"], 1.60)
        self.assertAlmostEqual(global_costmap["static_terrain_layer"]["clearance_margin"], 0.10)
        self.assertAlmostEqual(global_costmap["footprint_padding"], 0.01)
        self.assertAlmostEqual(global_costmap["inflation_layer"]["inflation_radius"], 0.05)
        self.assertFalse(local_costmap["track_unknown_space"])
        self.assertAlmostEqual(local_costmap["footprint_padding"], 0.005)
        self.assertAlmostEqual(local_costmap["inflation_layer"]["inflation_radius"], 0.10)
        temporal_layer = local_costmap["temporal_obstacle_layer"]
        self.assertIn("temporal_obstacle_layer", local_costmap["plugins"])
        self.assertEqual(temporal_layer["plugin"], "bringup::TemporalObstacleLayer")
        self.assertEqual(temporal_layer["observation_topic"], "/obstacles/blocking")
        self.assertEqual(temporal_layer["point_retention"], 1.0)
        self.assertTrue(local_costmap["obstacle_layer"]["registered_points"]["clearing"])
        self.assertEqual(
            local_costmap["obstacle_layer"]["registered_points"]["raytrace_min_range"], 0.1)

    def test_map_navigation_replanning_costmap_and_inflation_rates(self):
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        global_costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
        local_costmap = config["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertEqual(global_costmap["update_frequency"], 5.0)
        self.assertEqual(global_costmap["publish_frequency"], 2.0)
        controller = config["controller_server"]["ros__parameters"]["FollowPath"]
        # Keep the controller's bounded soft clearance and existing inflation radius.
        self.assertEqual(controller["inflation_dist"], 0.08)
        self.assertEqual(controller["min_obstacle_dist"], 0.05)
        self.assertEqual(controller["max_samples"], 60)
        self.assertEqual(global_costmap["inflation_layer"]["inflation_radius"], 0.05)
        self.assertEqual(local_costmap["inflation_layer"]["inflation_radius"], 0.10)

        tree = ET.parse(Path(__file__).resolve().parents[1] / "behavior_trees" /
                        "navigate_to_pose_map_guarded_recovery.xml").getroot()
        self.assertEqual(tree.find(".//RateController").get("hz"), "5.0")
        self.assertIsNotNone(tree.find(".//FollowPathRetry"))

    def test_follow_path_retry_budget_releases_on_measured_progress(self):
        retry = (Path(__file__).resolve().parents[1] / "src" /
                 "follow_path_retry_bt_node.cpp").read_text()
        controller = (Path(__file__).resolve().parents[1].parents[0] / "nav2" /
                      "teb_local_planner" / "src" / "teb_local_planner_ros.cpp").read_text()
        self.assertIn('"/navigation/follow_path_progress"', retry)
        self.assertIn(
            "retry_budget_.releaseOnProgress(\n        waiting_, attempt_id_, progress_id_, now, "
            "std::chrono::seconds(20))",
            retry)
        self.assertIn("category=local_wait_released reason=measured_route_progress", retry)
        self.assertIn("publishMeasuredFollowPathProgress", controller)
        self.assertIn("follow_path_progress_pub_->publish(progress)", controller)

        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        for required in (
                '"reverse_motion_threshold": 0.05',
                '"reverse_confirmation_samples": 3',
                '"reverse_latch_reset_cycles": 20',
                '"reverse_unknown_is_blocked": False',
                '"reverse_block_cost": 254',
                '"reverse_safety_margin": 0.05'):
            self.assertIn(required, launch)

    def test_map_navigation_uses_native_action_and_chassis_wiring(self):
        tree_path = (Path(__file__).resolve().parents[1] / "behavior_trees" /
                     "navigate_to_pose_map_guarded_recovery.xml")
        root = ET.parse(tree_path).getroot()
        self.assertEqual(root.find(".//ComputePathToPose").get("goal"), "{goal}")
        self.assertEqual(root.find(".//FollowPath").get("path"), "{path}")
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('executable="chassis_driver"', launch)
        self.assertNotIn("execution_permit", launch)
        self.assertNotIn("unknown_route_topic", launch)
        self.assertNotIn("navigate_to_pose_identity_proxy_node", launch)
        self.assertNotIn("goal_pose_action_bridge_node", launch)
        nav_launch = (Path(__file__).resolve().parents[1] / "launch" /
                      "nav2_navigation_launch.py").read_text()
        self.assertIn("navigate_to_pose", nav_launch)
        self.assertNotIn("navigate_to_pose_identity_proxy_node", nav_launch)

    def test_handoff_node_does_not_redeclare_builtin_use_sim_time(self):
        handoff_source = (Path(__file__).resolve().parents[1] / "src" /
                          "map_odom_handoff_node.cpp").read_text()
        self.assertNotIn('declare_parameter<bool>("use_sim_time"', handoff_source)

    def test_map_to_odom_has_one_authority_and_gicp_publishes_preview_only(self):
        package = Path(__file__).resolve().parents[1]
        handoff = (package / "src" / "map_odom_handoff_node.cpp").read_text()
        gicp = (Path(__file__).resolve().parents[2] / "small_gicp_relocalization" /
                "src" / "small_gicp_relocalization_node.cpp").read_text()
        core = (package / "launch" / "navigation_core.launch.py").read_text()
        script = (Path(__file__).resolve().parents[3] / "tool" /
                  "start_map_navigation.sh").read_text()
        logging = (Path(__file__).resolve().parents[3] / "tool" / "logging.sh").read_text()
        gicp_launch = (package / "launch" /
                       "livox_fastlio_gicp_relocalization.launch.py").read_text()
        self.assertIn("flock(lock_fd_, LOCK_EX | LOCK_NB)", handoff)
        self.assertIn("Another map_odom_handoff publisher is already active", handoff)
        self.assertNotIn("tf2_ros::TransformBroadcaster", gicp)
        self.assertNotIn("sendTransform", gicp)
        self.assertIn("/small_gicp/preview_map_odom", gicp)
        self.assertIn('executable="map_odom_handoff_node"', gicp_launch)
        self.assertEqual(gicp_launch.count('executable="map_odom_handoff_node"'), 1)
        self.assertIn('"enable_handoff", default_value="true"', gicp_launch)
        self.assertIn('"handoff_ready_topic", default_value="/localization/handoff_ready"',
                      gicp_launch)
        self.assertIn('condition=IfCondition(enable_handoff)', gicp_launch)
        self.assertIn('"ready_topic": handoff_ready_topic', gicp_launch)
        self.assertIn('"enable_handoff:=false"', script)
        self.assertEqual(core.count('executable="map_odom_handoff_node"'), 1)
        self.assertIn("OnProcessExit", core)
        self.assertIn("start_registered_launch ros2 launch bringup navigation_core.launch.py", script)
        self.assertIn('SESSION_ID="$(date +%s%N)_$$"', script)
        self.assertIn("check_residual_processes || exit 1", script)
        self.assertIn('declare_parameter<double>("update_frequency_hz", 100.0)', handoff)
        self.assertIn(
            'DeclareLaunchArgument("handoff_update_frequency_hz", default_value="100.0")',
            core)
        self.assertIn(
            'HANDOFF_UPDATE_FREQUENCY_HZ="${HANDOFF_UPDATE_FREQUENCY_HZ:-100.0}"',
            script)
        self.assertIn("map_odom_handoff_node", logging)
        self.assertIn("small_gicp_relocalization_node", logging)

    def test_gicp_uses_conservative_thread_and_euclidean_quality_parameters(self):
        gicp_launch = (Path(__file__).resolve().parents[1] / "launch" /
                       "livox_fastlio_gicp_relocalization.launch.py").read_text()
        node_source = (Path(__file__).resolve().parents[2] / "small_gicp_relocalization" /
                       "src" / "small_gicp_relocalization_node.cpp").read_text()
        self.assertIn('"tracking_frequency_hz", default_value="2.0"',
                      " ".join(gicp_launch.split()))
        self.assertIn(
            'declare_parameter<double>("tracking_frequency_hz", 2.0)',
            node_source)
        self.assertIn('DeclareLaunchArgument("num_threads", default_value="2"', gicp_launch)
        self.assertIn('"max_iterations", default_value="60"', gicp_launch)
        self.assertIn('DeclareLaunchArgument("stable_frames_required", default_value="4")',
                      gicp_launch)
        self.assertIn('DeclareLaunchArgument("stable_duration", default_value="0.30")',
                      gicp_launch)
        self.assertIn('declare_parameter<int>("stable_frames_required", 4)', node_source)
        self.assertIn('declare_parameter<double>("stable_duration", 0.30)', node_source)
        self.assertIn('DeclareLaunchArgument("max_geometry_rmse_m", default_value="0.18"',
                      gicp_launch)
        self.assertIn('DeclareLaunchArgument("max_geometry_p95_m", default_value="0.38"',
                      gicp_launch)
        self.assertIn('DeclareLaunchArgument("max_multistart_translation_spread", default_value="0.15")',
                      gicp_launch)
        self.assertIn('"max_multistart_translation_spread", 0.15)', node_source)
        self.assertIn('SensorDataQoS().keep_last(1)', node_source)
        self.assertIn('MAP_LOADING', node_source)
        self.assertIn('First registrable scan received', node_source)
        normalized_node_source = " ".join(node_source.split())
        self.assertIn(
            "relocalization_state_ == "
            "small_gicp_relocalization::msg::RelocalizationStatus::LOCALIZED && "
            "has_accepted_pose_ ? last_map_odom_ : preview_map_odom_",
            normalized_node_source)
        self.assertIn('const bool preview_candidate_gate', node_source)
        self.assertIn('use_alternate_preview', node_source)
        self.assertIn('effective_max_iterations / 2', node_source)
        self.assertIn('alternate_ran', node_source)
        self.assertNotIn('max_mean_gicp_error', node_source)

    def test_map_navigation_wires_terrain_publisher_and_path_display(self):
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('executable="static_terrain_map_publisher"', launch)
        self.assertIn('executable="nav2_path_display_node"', launch)
        self.assertIn('condition=IfCondition(visualize)', launch)
        self.assertIn('"topic": "/terrain_map/static"', launch)
        self.assertIn('"display_pcd_file": display_pcd_file', launch)
        self.assertNotIn('static_terrain_topic', launch)
        self.assertIn('"map_navigation_terrain.rviz"', launch)

    def test_fused_map_uses_temporal_ground_and_obstacle_evidence(self):
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        fusion = (Path(__file__).resolve().parents[1] / "src" /
                  "global_map_fusion_node.cpp").read_text()
        self.assertNotIn('"nonground_topic": "/patchworkpp/nonground"', launch)
        self.assertIn('"global_clearing_topic": "/obstacles/global_clearing"', launch)
        self.assertNotIn('"/obstacles/global_blocking"', fusion)
        self.assertIn('"ground_veto_topic": "/obstacles/ground_veto"', launch)
        self.assertIn('"clearing_ray_topic": "/cloud_registered_body"', launch)
        self.assertIn('"online_obstacle_clear_observations": 5', launch)
        self.assertIn('"raytrace_min_range": 0.1', launch)
        self.assertIn('"raytrace_max_range": 20.0', launch)
        self.assertIn("max_map_extension_m", launch)
        self.assertIn("max_map_cells", launch)
        self.assertIn("ground_synchronizer_", fusion)
        self.assertIn("ground_veto_sub_", fusion)
        self.assertNotIn("obstacleCallback", fusion)
        self.assertIn("globalClearingCallback", fusion)
        self.assertIn("excludeCurrentObstacleHitsFromRayClears", fusion)
        self.assertIn("obstacle_hit_cells", fusion)
        self.assertIn("latest_obstacle_hit_stamp_ns_", fusion)
        self.assertIn("obstacleHitVetoesClearEvent", fusion)
        self.assertIn("clearingRayCallback", fusion)
        self.assertIn("retryPendingGlobalClearEvents", fusion)
        self.assertIn("retryAvailable", fusion)
        self.assertIn("FreshRetryQueue", fusion)
        self.assertIn("growMapForGround", fusion)
        self.assertIn("clear_observations_", fusion)

    def test_static_terrain_display_tracks_expanding_map_and_live_elevation(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "static_terrain_map_publisher.cpp").read_text()
        terrain_layer = (Path(__file__).resolve().parents[2] / "nav2" /
                         "nav2_terrain_layer" / "src" /
                         "static_terrain_layer.cpp").read_text()
        self.assertIn('"/map"', source)
        self.assertIn('"/fastdem/postprocess/gridmap"', source)
        self.assertIn("extendDisplayMapToOccupancyGrid", source)
        self.assertIn("mergeOnlineDisplayTerrain", source)
        self.assertIn("std::round(offset_x)", terrain_layer)
        self.assertIn("std::round(offset_y)", terrain_layer)

    def test_static_map_startup_source_and_stale_delta_ordering(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "static_terrain_map_publisher.cpp").read_text()
        full_map = source.split("void processFullMapPair(", 1)[1].split(
            "void discardCoveredPendingMapUpdates(", 1)[0]
        epoch_reset = full_map.split("if (disposition == bringup::StaticPcdFullMapDisposition::ACCEPT_NEW_EPOCH)",
                                     1)[1].split("map_publisher_epoch_ =", 1)[0]
        self.assertIn("discardStaleStartupSource(snapshot)", full_map)
        self.assertIn("latest_full_navigation_map_ = snapshot", full_map)
        watermark_only = full_map.split(
            "if (disposition == bringup::StaticPcdFullMapDisposition::ADVANCE_WATERMARK_ONLY)",
            1)[1].split("return;", 1)[0]
        self.assertIn("latest_full_navigation_map_ = snapshot", watermark_only)
        self.assertNotIn("latest_occupancy_source_.reset()", epoch_reset)

        source_filter = source.split("void discardStaleStartupSource(", 1)[1].split(
            "void processPendingMapUpdates(", 1)[0]
        self.assertIn("shouldDiscardStaticPcdOccupancySource", source_filter)

        startup_evidence = source.split("void applyStartupPriorClearanceEvidence(", 1)[1].split(
            "bool recordStaticPcdClear(", 1)[0]
        self.assertIn("collectStartupPriorClearanceCandidates", startup_evidence)
        self.assertIn("*latest_full_navigation_map_", startup_evidence)
        self.assertIn("*latest_navigation_map_", startup_evidence)

        update_callback = source.split("void mapUpdateCallback(", 1)[1].split(
            "void drainMapGeometryQueues(", 1)[0]
        self.assertLess(
            update_callback.index("staticPcdMapUpdateCoveredByState"),
            update_callback.index("PendingMapUpdate pending"))

        pending_updates = source.split("void processPendingMapUpdates(", 1)[1].split(
            "void invalidateMapDeltaChain(", 1)[0]
        self.assertLess(
            pending_updates.index("staticPcdMapUpdateCoveredByState"),
            pending_updates.index("if (!pending.geometry) return"))

    def test_map_navigation_rviz_has_grouped_displays_and_topic_goal_tool(self):
        def flatten(displays):
            for display in displays:
                yield display
                yield from flatten(display.get("Displays", []))

        for filename in ("map_navigation.rviz", "map_navigation_terrain.rviz"):
            config = yaml.safe_load((RVIZ / filename).read_text())
            manager = config["Visualization Manager"]
            self.assertEqual(manager["Global Options"]["Fixed Frame"], "map")
            topics = {display.get("Topic", {}).get("Value"): display
                      for display in flatten(manager["Displays"])}
            self.assertIn("/terrain_map/static", topics)
            self.assertIn("/small_gicp/pose", topics)
            self.assertEqual(topics["/small_gicp/pose"]["Name"], "最近接受的地图匹配")
            local = topics["/local_costmap/costmap"]
            self.assertTrue(local["Enabled"])
            self.assertTrue(local["Value"])
            self.assertEqual(local["Update Topic"]["Value"], "/local_costmap/costmap_updates")
            self.assertGreater(local["Alpha"], 0.0)
            self.assertLess(local["Alpha"], 1.0)
            self.assertTrue(topics["/map"]["Enabled"])
            self.assertTrue(topics["/map"]["Value"])
            axes = [display for display in flatten(manager["Displays"])
                    if display["Class"] == "rviz_default_plugins/Axes"]
            self.assertTrue(any(axis["Enabled"] and axis["Reference Frame"] == "base_link"
                                for axis in axes))
            self.assertIn("/plan_display", topics)
            self.assertIn("/local_plan_display", topics)
            panels = [panel["Class"] for panel in config["Panels"]]
            self.assertIn("bringup/NavigationStatus", panels)
            self.assertNotIn("nav2_rviz_plugins/Navigation 2", panels)
            tools = {tool["Class"]: tool for tool in manager["Tools"]}
            self.assertNotIn("nav2_rviz_plugins/GoalTool", tools)
            self.assertEqual(tools["rviz_default_plugins/SetGoal"]["Topic"]["Value"],
                             "/goal_pose")
            self.assertLessEqual(config["Window Geometry"]["Height"], 650)
            self.assertLessEqual(config["Window Geometry"]["Width"], 1100)
        panel = (CONFIG.parent / "src" / "navigation_status_panel.cpp").read_text()
        self.assertIn('"/navigate_to_pose/_action/cancel_goal"', panel)
        self.assertIn('"/navigation/planning_retry_status"', panel)

    def test_map_navigation_defaults_to_one_rviz_and_preserves_startup_order(self):
        script = (Path(__file__).resolve().parents[3] / "tool" /
                  "start_map_navigation.sh").read_text()
        self.assertIn('VISUALIZE="${VISUALIZE:-true}"', script)
        self.assertIn('GICP_VISUALIZE="${GICP_VISUALIZE:-false}"', script)
        self.assertIn('option_is_enabled "${GICP_VISUALIZE}" || return 0', script)
        main = script[script.index('echo "[*] Starting map navigation gate before initial localization"'):]
        self.assertLess(main.index("start_map_navigation_stage || exit $?"),
                        main.index("run_localization_cycle initial"))
        self.assertIn("ulimit -c unlimited", script)

    def test_navigation_shutdown_signals_launch_before_process_group(self):
        script = (Path(__file__).resolve().parents[3] / "tool" /
                  "start_map_navigation.sh").read_text()
        shutdown = script.split("shutdown_registered_processes() {", 1)[1].split(
            "\n}\n\ncleanup()", 1)[0]
        chassis_launch_signal = shutdown.index('kill -INT "${nav_pid}"')
        other_launch_signals = shutdown.index('for group_id in "${launch_group_ids[@]}"')
        self.assertLess(chassis_launch_signal, other_launch_signals)
        self.assertIn("SECONDS + 2", shutdown)
        self.assertIn("SECONDS + 4", shutdown)
        self.assertNotIn("SECONDS + 15", script)
        self.assertIn("trap 'handle_shutdown_signal SIGINT' INT", script)
        self.assertIn("force_kill_registered_processes", script)
        self.assertNotIn("check_residual_processes --terminate", script)
        map_launch = (Path(__file__).resolve().parents[1] / "launch" /
                      "map_navigation.launch.py").read_text()
        self.assertIn("respawn=True", map_launch)

    def test_map_navigation_entrypoint_closes_localization_rviz_after_handoff(self):
        script = (Path(__file__).resolve().parents[3] / "tool" /
                  "start_map_navigation.sh").read_text()
        self.assertIn('GICP_VISUALIZE="${GICP_VISUALIZE:-false}"', script)
        self.assertIn('GICP_RVIZ_CONFIG="${GICP_RVIZ_CONFIG:-}"', script)
        self.assertIn(
            'GICP_RVIZ_CONFIG="${rviz_prefix}/share/bringup/rviz/gicp_relocalization.rviz"',
            script)
        self.assertIn('"visualize:=${GICP_VISUALIZE}"', script)
        self.assertIn('nav_args+=("visualize:=${VISUALIZE}" "rviz_config:=${RVIZ_CONFIG}")', script)
        localization_cycle = script.split("run_localization_cycle() {", 1)[1].split(
            "\n}\n\nconfigure_core_dumps", 1)[0]
        self.assertIn(
            "start_gicp_rviz\n    start_registered_launch ros2 launch bringup "
            "livox_fastlio_gicp_relocalization.launch.py",
            localization_cycle)
        handoff = localization_cycle.index('Fresh localization handoff received; closing GICP RViz')
        self.assertLess(localization_cycle.index("stop_handoff_ready_watcher", handoff),
                        localization_cycle.index("complete_first_localization_handoff", handoff))
        self.assertIn(
            "complete_first_localization_handoff() {\n"
            "  stop_gicp_rviz\n"
            "  navigation_handoff_completed=true",
            script)

    def test_map_navigation_entrypoint_defines_cached_conversion(self):
        repository = Path(__file__).resolve().parents[3]
        script = (repository / "tool" / "start_map_navigation.sh").read_text()
        for artifact in ("pcd_to_terrain_map", "terrain_map.npz", "display_map.pcd", "map.yaml"):
            self.assertIn(artifact, script)
        self.assertIn("sha256sum", script)
        self.assertIn("flock -w 0", script)
        self.assertIn('"pcd_file:=${relocalization_pcd_file}"', script)
        self.assertIn('"exit_after_localized:=false"', script)
        self.assertIn('nav_args+=("display_pcd_file:=${display_pcd_file}")', script)
        bbs = yaml.safe_load((repository / "src" / "bbs3d_ros2" / "config" /
                              "bbs3d_relocalization.yaml").read_text())
        self.assertEqual(bbs["lidar_topic_name"], "/cloud_registered_body_downsampled")
        self.assertGreater(bbs["tar_leaf_size"], 0.0)
        self.assertGreater(bbs["src_leaf_size"], 0.0)

    def test_map_navigation_has_explicit_safe_initial_pose_option(self):
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('"publish_initial_pose", default_value="false"', launch)
        self.assertIn('executable="publish_initial_pose.py"', launch)
        self.assertIn('"initial_pose_x", default_value="0.0"', launch)

    def test_navigation_gate_waits_for_localized_status(self):
        gate = (Path(__file__).resolve().parents[1] / "src" /
                "navigation_gate_node.cpp").read_text()
        self.assertIn("message->valid", gate)
        self.assertIn("RelocalizationStatus::LOCALIZED", gate)
        self.assertIn("Waiting for relocalization success", gate)
        self.assertIn("Relocalization gate opening Nav2 lifecycle", gate)

    def test_navigation_pause_reason_is_published_and_shown_in_status_panel(self):
        gate = (Path(__file__).resolve().parents[1] / "src" /
                "navigation_gate_node.cpp").read_text()
        panel = (Path(__file__).resolve().parents[1] / "src" /
                 "navigation_status_panel.cpp").read_text()
        self.assertIn('"Navigation gate PAUSED: cause=%s reason=%s"', gate)
        self.assertIn('text.startsWith("Navigation gate PAUSED:")', panel)
        self.assertIn('last_navigation_pause_reason_', panel)
        self.assertIn("navigationPauseHint(last_navigation_pause_reason_)", panel)
        self.assertIn("检查 FAST-LIO 健康状态以及 LiDAR/IMU 输入。", panel)
        self.assertIn("检查 FastDEM 地形状态和数据时效。", panel)

    def test_local_wait_status_is_goal_scoped_and_terminal_status_wins(self):
        package = Path(__file__).resolve().parents[1]
        panel = (package / "src" / "navigation_status_panel.cpp").read_text()
        retry = (package / "src" / "follow_path_retry_bt_node.cpp").read_text()
        teb = (Path(__file__).resolve().parents[2] / "nav2" / "teb_local_planner" /
               "src" / "teb_local_planner_ros.cpp").read_text()
        status_logic = panel.split("void refreshExecutionStatus()", 1)[1].split(
            "void showPlannerStatus", 1)[0]
        self.assertLess(
            status_logic.index("STATUS_SUCCEEDED"),
            status_logic.index("state=blocked_waiting_retry"))
        self.assertIn("STATUS_CANCELED", status_logic)
        self.assertIn("localStatusMatchesCurrentGoal()", status_logic)
        self.assertIn('"/navigation/goal_identity"', panel)
        self.assertIn('";goal_id=" << goalIdText(goal_)', retry)
        self.assertIn('publishLocalStatus("executing", "follow_path_started")', retry)
        self.assertIn('publishLocalStatus("stopped", "behavior_tree_halted")', retry)
        self.assertIn("grid_model->clear(oriented_footprint, &precise_contact)", teb)
        self.assertIn('precise_contact.cost == 254 ? Cause::LETHAL : Cause::UNKNOWN', teb)
        self.assertIn('precise_contact.precise ? "subcell" : "full_cell"', teb)
        self.assertNotIn("cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE", teb)

    def test_map_navigation_starts_rviz_by_default(self):
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('"visualize", default_value="true"', launch)
        self.assertNotIn('"visualize": "false"', launch)
        self.assertNotIn('"gicp_visualize"', launch)

    def test_chassis_can_preflight_requires_active_controller_and_bitrate(self):
        launch_path = Path(__file__).resolve().parents[1] / "launch" / "map_navigation.launch.py"
        # Exercise the real pure parser without requiring ROS launch imports in source CI.
        tree = ast.parse(launch_path.read_text())
        parser = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                      and node.name == "inspect_chassis_can_interface")
        namespace = {"re": re}
        exec(compile(ast.Module(body=[parser], type_ignores=[]), str(launch_path), "exec"),
             namespace)
        inspect_interface = namespace["inspect_chassis_can_interface"]

        ready_output = (
            "3: can3: <NOARP,UP,LOWER_UP,ECHO> mtu 16 qdisc pfifo_fast state UP\n"
            "    link/can\n"
            "    can state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 0\n"
            "      bitrate 500000 sample-point 0.750\n"
        )
        self.assertEqual(inspect_interface(ready_output, 0),
                         (True, "ERROR-ACTIVE"))
        for state in ("BUS-OFF", "STOPPED", "ERROR-PASSIVE", "ERROR-WARNING"):
            with self.subTest(state=state):
                output = ready_output.replace("ERROR-ACTIVE", state)
                self.assertEqual(inspect_interface(output, 0),
                                 (False, state))

        self.assertEqual(inspect_interface(
            ready_output.replace("can state ERROR-ACTIVE", "can state"), 0),
            (False, "UNKNOWN"))
        self.assertFalse(inspect_interface(
            ready_output.replace("UP,LOWER_UP", "LOWER_UP"), 0)[0])
        self.assertFalse(inspect_interface(
            ready_output.replace("bitrate 500000 sample-point 0.750", ""), 0)[0])
        self.assertFalse(inspect_interface(ready_output, 1)[0])

    def test_map_navigation_enables_live_local_terrain_and_gates_on_fresh_data(self):
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        self.assertEqual(
            config["local_costmap"]["local_costmap"]["ros__parameters"]
            ["terrain_layer"]["terrain_status_topic"], "/fastdem/terrain_valid")
        launch_path = Path(__file__).resolve().parents[1] / "launch" / "map_navigation.launch.py"
        launch_source = launch_path.read_text()
        launch_ast = ast.parse(launch_source)
        rewritten_yaml = next(
            node for node in ast.walk(launch_ast)
            if isinstance(node, ast.Call) and
            isinstance(node.func, ast.Name) and node.func.id == "RewrittenYaml")
        rewrites = next(keyword.value for keyword in rewritten_yaml.keywords
                        if keyword.arg == "param_rewrites")
        rewrite = dict(zip(
            (ast.literal_eval(key) for key in rewrites.keys), rewrites.values))
        enabled_key = "local_costmap.local_costmap.ros__parameters.terrain_layer.enabled"
        self.assertIsInstance(rewrite[enabled_key], ast.Name)
        self.assertEqual(rewrite[enabled_key].id, "enable_local_terrain")
        local_terrain_argument = next(
            node for node in ast.walk(launch_ast)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
            node.func.id == "DeclareLaunchArgument" and node.args and
            ast.literal_eval(node.args[0]) == "enable_local_terrain")
        local_terrain_default = next(
            keyword.value for keyword in local_terrain_argument.keywords
            if keyword.arg == "default_value")
        self.assertEqual(ast.literal_eval(local_terrain_default), "true")
        self.assertTrue(any(
            keyword.arg == "convert_types" and isinstance(keyword.value, ast.Constant) and
            keyword.value.value is True for keyword in rewritten_yaml.keywords))

        # Configuration/AST checks run everywhere; instantiate only in a ROS environment.
        if all(importlib.util.find_spec(name) for name in ("launch", "launch_ros", "nav2_common")):
            spec = importlib.util.spec_from_file_location("map_navigation_launch", launch_path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            description = module.generate_launch_description()
            self.assertTrue(description.entities)
        self.assertIn('"require_terrain_status": ParameterValue(require_terrain, value_type=bool)',
                      launch_source)
        self.assertIn('"require_terrain", default_value="false"', launch_source)
        self.assertIn('"terrain_status_topic": "/fastdem/terrain_valid"', launch_source)
        self.assertIn('"terrain_valid_topic": "/navigation/terrain_valid"', launch_source)

    def test_online_terrain_status_topics_do_not_collide(self):
        config = yaml.safe_load((CONFIG / "nav2_theta_teb.yaml").read_text())
        global_layer = config["global_costmap"]["global_costmap"]["ros__parameters"]
        local_layer = config["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertEqual(
            global_layer["terrain_layer"]["terrain_status_topic"],
            "/fastdem/global_terrain_valid")
        self.assertEqual(
            local_layer["terrain_layer"]["terrain_status_topic"],
            "/fastdem/local_terrain_valid")
        self.assertNotEqual(
            global_layer["terrain_layer"]["terrain_status_topic"],
            local_layer["terrain_layer"]["terrain_status_topic"])

    def test_ground_fusion_only_pairs_same_source_scan(self):
        fusion = (Path(__file__).resolve().parents[1] / "src" /
                  "global_map_fusion_node.cpp").read_text()
        self.assertIn("sync_policies::ExactTime<Cloud, Cloud>", fusion)
        self.assertIn("ObstacleRaySyncPolicy", fusion)
        self.assertIn("obstacle_ray_synchronizer_", fusion)
        self.assertIn("obstacle_sub_.subscribe(this, ground_veto_topic_", fusion)
        self.assertIn("GroundVetoSyncPolicy", fusion)
        self.assertIn("obstacle_ray_synchronizer_", fusion)
        self.assertIn("clearing_ray_sub_.subscribe", fusion)
        self.assertIn("mapPoints(message, map_from_obstacles, false)", fusion)
        self.assertIn("obstacle_evidence_sub_ = create_subscription<Cloud>", fusion)
        self.assertIn("ground_veto_topic_, rclcpp::QoS(10).reliable()", fusion)
        self.assertIn("create_client<std_srvs::srv::Trigger>", fusion)
        self.assertIn("requestObstacleEvidenceFenceLocked", fusion)
        self.assertIn("confirmed_obstacle_evidence_fence_", fusion)
        self.assertIn("ObstacleEvidenceSequenceTracker", fusion)
        self.assertIn("sequenceRangeProcessed", fusion)
        self.assertIn("ClearEventFenceRefreshTracker", fusion)
        self.assertIn("sequenceRangeReady", fusion)
        self.assertIn("eventsNeedingFreshFenceThrough", fusion)
        self.assertIn("request_clear_event_id", fusion)
        self.assertNotIn("clear_event_generation_", fusion)
        evidence_tests = (Path(__file__).resolve().parents[1] / "test" /
                          "test_map_fusion_evidence.cpp").read_text()
        self.assertIn("RefreshesFenceAfterWaitingSequenceRangeRecovers", evidence_tests)
        self.assertIn("second_published_but_unprocessed", evidence_tests)
        self.assertIn("obstacleHitVetoesRayClear", fusion)
        self.assertIn("obstacleEvidenceCallback", fusion)
        self.assertIn("recordObstacleHitEvidence", fusion)
        self.assertIn("pending_obstacle_hit_frames_", fusion)
        self.assertIn("processed_obstacle_frame_stamps_", fusion)
        self.assertIn("obstacle_evidence_watermark_ns_", fusion)
        self.assertIn("hasSourceStampAtOrAfter(source_stamp_ns)", fusion)
        self.assertIn("globalClearEvidenceReady", fusion)
        self.assertIn("rayClearEvidenceReady", fusion)
        self.assertIn("takeDiscardedSourceStampNs", fusion)
        self.assertIn("markObstacleHitEvidenceIncompleteThrough", fusion)
        self.assertIn("clearEvidenceExpired(source_stamp_ns, received_at)", fusion)
        self.assertIn("excludeCurrentObstacleHitsFromRayClears", fusion)
        self.assertIn("ray_clear_evidence_[index].reset()", fusion)
        ray_callback_start = fusion.index("void clearingRayCallback(")
        ray_callback_end = fusion.index("bool processClearingRayFrame(", ray_callback_start)
        ray_callback = fusion[ray_callback_start:ray_callback_end]
        self.assertNotIn("recordObstacleHitEvidence", ray_callback)
        self.assertIn("processClearingRayFrame", ray_callback)
        self.assertIn("pending_obstacle_ray_frames_.enqueue", ray_callback)
        retry_start = fusion.index("void retryPendingGlobalClearEvents(")
        retry_end = fusion.index("bool applyGlobalClearEvent(", retry_start)
        retry_callback = fusion[retry_start:retry_end]
        self.assertIn("pending_obstacle_hit_frames_.retryAvailable", retry_callback)
        self.assertIn("pending_obstacle_ray_frames_.retryAvailable", retry_callback)
        self.assertIn("pending_global_clear_events_.retryAvailableNewestFirst", retry_callback)
        self.assertLess(
            retry_callback.index("pending_obstacle_hit_frames_.retryAvailable"),
            retry_callback.index("pending_obstacle_ray_frames_.retryAvailable"))
        self.assertLess(
            retry_callback.index("pending_obstacle_ray_frames_.retryAvailable"),
            retry_callback.index("pending_global_clear_events_.retryAvailable"))
        self.assertNotIn("pending_obstacle_hit_frames_.empty()", retry_callback)
        update_policy = (Path(__file__).resolve().parents[1] / "include" / "bringup" /
                         "map_fusion_update.hpp").read_text()
        self.assertIn("confirmed_published_cutoff_ns >= clear_event_stamp_ns", update_policy)
        self.assertIn("obstacle_evidence_watermark_ns >= confirmed_published_cutoff_ns", update_policy)
        filter_source = (Path(__file__).resolve().parents[1] / "src" /
                         "nonground_height_filter.cpp").read_text()
        self.assertIn("ground_veto_fence_service_ = create_service", filter_source)
        self.assertIn("publishGroundVeto(message->header, ground_veto)", filter_source)
        self.assertIn(
            "ground->header.stamp.sec != ground_veto->header.stamp.sec", fusion)

    def test_terrain_converter_accepts_compressed_pcd(self):
        converter = (Path(__file__).resolve().parents[1] / "src" /
                     "pcd_to_terrain_map.cpp").read_text()
        self.assertIn('header.data == "binary_compressed"', converter)
        self.assertIn("lzfDecompress", converter)
        self.assertIn('WIDTH*HEIGHT', converter)
        self.assertIn('std::optional<BinaryCompressedPayload>', converter)
        self.assertIn('map.add("class", 0.0F)', converter)
        self.assertIn('map.add("clearance",', converter)
        self.assertIn('free_thresh: 0.196', converter)

    def test_terrain_converter_does_not_free_rejected_surfaces(self):
        converter = (Path(__file__).resolve().parents[1] / "src" /
                     "pcd_to_terrain_map.cpp").read_text()
        self.assertIn("const bool has_valid_ground = ground_valid[flat]", converter)
        self.assertIn("TerrainCellClass::Unknown", converter)
        self.assertIn("TerrainCellClass::Obstacle", converter)
        self.assertIn("if (has_valid_ground)", converter)
        self.assertIn("fastdem::applyInpainting(map, 5, 3, true)", converter)
        self.assertNotIn("inferGroundGap", converter)
        self.assertNotIn('map.get("class")(row, col) = 3.0F', converter)
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('DeclareLaunchArgument("robot_height", default_value="1.60")', launch)
        self.assertIn('DeclareLaunchArgument("clearance_margin", default_value="0.10")', launch)
        self.assertIn(
            "global_costmap.global_costmap.ros__parameters.static_terrain_layer.robot_height",
            launch)
        self.assertIn('"robot_height": ParameterValue(robot_height, value_type=float)', launch)
        self.assertIn(
            '"clearance_margin": ParameterValue(clearance_margin, value_type=float)', launch)
        height_filter = (Path(__file__).resolve().parents[1] / "src" /
                         "nonground_height_filter.cpp").read_text()
        self.assertIn('"no_elevation_z_max", robot_height_ + clearance_margin_', height_filter)

    def test_map_cache_and_saved_snapshots_are_versioned_by_ground_semantics(self):
        script = (Path(__file__).resolve().parents[3] / "tool" /
                  "start_map_navigation.sh").read_text()
        self.assertIn('MAP_SEMANTICS_VERSION="supported_ground_clearance_v3"', script)
        self.assertIn("map_semantics=%q", script)
        self.assertIn(
            'saved_map_version="${saved_map_namespace}/${map_source_id}/latest"',
            script)
        self.assertIn('required_clearance_m=%q', script)
        self.assertIn('--required-clearance-m=${required_clearance_m}', script)
        self.assertIn('"${required_clearance_m}" | sha256sum', script)
        self.assertIn('saved_map_namespace="${SAVED_MAP_ROOT}/${MAP_SEMANTICS_VERSION}/${clearance_id}"', script)
        self.assertIn('"saved_map_root:=${saved_map_namespace}"', script)
        self.assertIn('"robot_height:=${ROBOT_HEIGHT}"', script)
        self.assertIn('"clearance_margin:=${CLEARANCE_MARGIN}"', script)
        converter = (Path(__file__).resolve().parents[1] / "src" /
                     "pcd_to_terrain_map.cpp").read_text()
        self.assertIn('double required_clearance_m{1.30}', converter)
        self.assertIn('static_cast<float>(options.required_clearance_m)', converter)
        fusion = (Path(__file__).resolve().parents[1] / "src" /
                  "global_map_fusion_node.cpp").read_text()
        self.assertIn("raw_class > 2.5F", fusion)
        self.assertIn("raw_source > 1.5F", fusion)
        terrain_layer = (Path(__file__).resolve().parents[2] / "nav2" /
                         "nav2_terrain_layer" / "src" / "static_terrain_layer.cpp").read_text()
        self.assertIn("const bool unknown_ground", terrain_layer)
        self.assertNotIn("inferredGroundCost", terrain_layer)

    def test_navigation_map_snapshot_service_is_reachable_from_panel(self):
        package = Path(__file__).resolve().parents[1]
        launch = (package / "launch" / "map_navigation.launch.py").read_text()
        panel = (package / "src" / "navigation_status_panel.cpp").read_text()
        cmake = (package / "CMakeLists.txt").read_text()
        self.assertIn('executable="map_snapshot_saver_node"', launch)
        self.assertIn('"/navigation/save_map"', panel)
        self.assertIn("保存融合地图 (Ctrl+R)", panel)
        self.assertIn("add_executable(map_snapshot_saver_node", cmake)

    def test_nonground_filter_publishes_temporally_filtered_empty_frames(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "nonground_height_filter.cpp").read_text()
        self.assertIn("if (input_points.empty())", source)
        self.assertIn("makeTemporallyConfirmedCloud(", source)
        self.assertIn("makeTrackingUpdateCloud(", source)
        self.assertIn('"operation", 1, sensor_msgs::msg::PointField::UINT8', source)
        self.assertIn("global_blocking_publisher_->publish(makeCloud(header, {}));", source)
        self.assertIn("publishGroundVeto(header, blocking);", source)
        self.assertIn("bringup::isNoElevationBlocking(", source)
        self.assertIn('global_clearing_topic", std::string("/obstacles/global_clearing")', source)
        self.assertIn("global_clearing_publisher_->publish(global_clearing);", source)
        self.assertIn("global_clearing_publisher_->publish(local_clearing);", source)
        self.assertIn("takeRayClearedPoints()", source)
        self.assertNotIn("if (!blocking.empty()) blocking_publisher_", source)
        self.assertIn("rclcpp::KeepLast(10)).reliable()", source)

    def test_elevation_fallback_vetoes_global_rays_with_raw_blockers(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "nonground_height_filter.cpp").read_text()
        fusion = (Path(__file__).resolve().parents[1] / "src" /
                  "global_map_fusion_node.cpp").read_text()
        fallback_start = source.index("void publishWithoutGround(")
        fallback_end = source.index("void cloudCallback(", fallback_start)
        fallback = source[fallback_start:fallback_end]
        self.assertIn("bringup::isNoElevationBlocking(", fallback)
        self.assertIn("publishGroundVeto(header, blocking);", fallback)
        self.assertIn("obstacle_sub_.subscribe(this, ground_veto_topic_", fusion)
        self.assertIn("mapPoints(message, map_from_obstacles, false)", fusion)
        self.assertIn('"global_obstacle_max_range": 10.0',
                      (Path(__file__).resolve().parents[1] / "launch" /
                       "map_navigation.launch.py").read_text())
        self.assertIn('"raytrace_max_range": 20.0',
                      (Path(__file__).resolve().parents[1] / "launch" /
                       "map_navigation.launch.py").read_text())

    def test_navigation_ready_does_not_depend_on_background_query(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "navigation_gate_node.cpp").read_text()
        self.assertIn("pending_command_ >= 0);", source)
        self.assertIn("Navigation readiness changed:", source)

    def test_map_navigation_waits_for_slow_lifecycle_startup(self):
        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        self.assertIn('"lifecycle_request_timeout", default_value="10.0"', launch)

    def test_progress_checker_counts_rotation(self):
        # Narrow-passage manoeuvres are mostly rotation at max_vel_theta = 0.30 rad/s, which
        # a translation-only checker reports as no progress.
        config = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        checker = config["controller_server"]["ros__parameters"]["progress_checker"]
        self.assertEqual(checker["plugin"], "nav2_controller::PoseProgressChecker")
        self.assertGreater(checker["required_movement_angle"], 0.0)

    def test_teb_inflation_stays_below_narrow_passage_clearance(self):
        # Measured clearance in a 1.0--1.5 m passage is 0.23--0.54 m per side; an
        # inflation_dist above that keeps both walls pushing at once and the robot stalls.
        teb = (yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
               ["controller_server"]["ros__parameters"]["FollowPath"])
        self.assertGreater(teb["inflation_dist"], teb["min_obstacle_dist"])
        self.assertLessEqual(teb["inflation_dist"], 0.23)

    def test_teb_allows_bounded_reverse_escape(self):
        teb = (yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
               ["controller_server"]["ros__parameters"]["FollowPath"])
        self.assertTrue(teb["allow_init_with_backwards_motion"])
        self.assertTrue(teb["enable_safe_forward_retry"])
        # Still prefers forward motion, but not so strongly that a wedged robot cannot back out.
        self.assertGreater(teb["weight_kinematics_forward_drive"], 1.0)
        self.assertLessEqual(teb["weight_kinematics_forward_drive"], 30.0)
        self.assertLess(teb["max_vel_x_backwards"], teb["max_vel_x"])

    def test_both_navigation_configs_use_the_guarded_recovery_tree(self):
        trees = Path(__file__).resolve().parents[1] / "behavior_trees"
        expected_trees = {
            "nav2_theta_teb.yaml": "navigate_to_pose_guarded_recovery.xml",
            "nav2_map_navigation.yaml": "navigate_to_pose_map_guarded_recovery.xml",
        }
        for name in expected_trees.values():
            self.assertTrue((trees / name).is_file())
        self.assertFalse((trees / "navigate_to_pose_no_backup.xml").exists())
        for filename, tree_name in expected_trees.items():
            with self.subTest(filename=filename):
                config = yaml.safe_load((CONFIG / filename).read_text())
                params = config["bt_navigator"]["ros__parameters"]
                self.assertTrue(params["default_nav_to_pose_bt_xml"].endswith(tree_name))
                # The BackUp node and behaviour plugin must both be registered.
                self.assertIn("nav2_back_up_action_bt_node", params["plugin_lib_names"])
                behaviours = config["behavior_server"]["ros__parameters"]
                self.assertIn("backup", behaviours["behavior_plugins"])

    def test_guarded_recovery_tree_backs_up_before_goal_cost_gated_actions(self):
        tree = (Path(__file__).resolve().parents[1] / "behavior_trees" /
                "navigate_to_pose_guarded_recovery.xml").read_text()
        root = ET.fromstring(tree)
        backups = root.findall(".//RoundRobin/BackUp")
        self.assertEqual(len(backups), 1)
        self.assertEqual(float(backups[0].get("backup_dist")), 0.2)
        self.assertEqual(float(backups[0].get("backup_speed")), 0.08)
        self.assertEqual(float(backups[0].get("time_allowance")), 8.0)
        entry_gate = root.find(
            ".//ReactiveSequence[@name='RecoveryForNonlethalGoal']/GoalCostSafe")
        self.assertIsNotNone(entry_gate)
        self.assertEqual(entry_gate.get("max_cost_exclusive"), "254")
        self.assertEqual(entry_gate.get("require_new_snapshot"), "false")
        order = [child.get("name") for child in root.findall(".//RoundRobin/Sequence")]
        self.assertLess(order.index("ClearingActionsForSafeGoal"), order.index("SpinForSafeGoal"))
        fallback = root.find(".//ReactiveFallback[@name='RecoveryFallback']")
        self.assertIsNotNone(fallback)
        self.assertEqual(list(fallback)[1].tag, "ReactiveSequence")

        map_tree = (Path(__file__).resolve().parents[1] / "behavior_trees" /
                    "navigate_to_pose_map_guarded_recovery.xml")
        map_root = ET.parse(map_tree).getroot()
        map_backups = map_root.findall(".//RoundRobin/BackUp")
        self.assertEqual(len(map_backups), 0)
        map_recovery = map_root.find(".//FollowPathRetry")
        self.assertEqual([child.tag for child in map_recovery], ["FollowPath", "PathCollisionFree"])
        self.assertFalse(map_root.findall(".//RecoveryNode"))

    def test_map_navigation_isolates_all_nav2_action_endpoints(self):
        launch_path = (Path(__file__).resolve().parents[1] / "launch" /
                       "nav2_navigation_launch.py")
        tree = ast.parse(launch_path.read_text())
        endpoint_maps = [
            ast.literal_eval(node.value)
            for node in ast.walk(tree)
            if isinstance(node, ast.Assign) and any(
                isinstance(target, ast.Name) and
                target.id == "navigate_to_pose_remappings" for target in node.targets)
        ]
        self.assertEqual(len(endpoint_maps), 1)
        endpoint_map = dict(endpoint_maps[0])
        self.assertEqual(len(endpoint_map), 6)
        self.assertEqual(endpoint_map["goal_pose"], "/navigation/internal_goal_pose")
        for endpoint in ("send_goal", "get_result", "cancel_goal", "feedback", "status"):
            self.assertEqual(
                endpoint_map[f"/navigate_to_pose/_action/{endpoint}"],
                f"/navigate_to_pose_internal/_action/{endpoint}")

        navigator_count = 0
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            keywords = {item.arg: item.value for item in node.keywords}
            name = keywords.get("name")
            if not isinstance(name, ast.Constant) or name.value != "bt_navigator":
                continue
            navigator_count += 1
            remapping = keywords["remappings"]
            self.assertIsInstance(remapping, ast.BinOp)
            self.assertIsInstance(remapping.right, ast.Name)
            self.assertEqual(remapping.right.id, "navigate_to_pose_remappings")
        self.assertEqual(navigator_count, 2)

    def test_map_navigation_routes_behavior_commands_through_velocity_smoother(self):
        launch_dir = Path(__file__).resolve().parents[1] / "launch"
        map_launch = (launch_dir / "map_navigation.launch.py").read_text()
        self.assertIn('"nav2_navigation_launch.py"', map_launch)

        nav_launch = ast.parse((launch_dir / "nav2_navigation_launch.py").read_text())
        behavior_nodes = []
        for node in ast.walk(nav_launch):
            if not isinstance(node, ast.Call):
                continue
            if not isinstance(node.func, ast.Name) or node.func.id not in ("Node", "ComposableNode"):
                continue
            keywords = {item.arg: item.value for item in node.keywords}
            name = keywords.get("name")
            if isinstance(name, ast.Constant) and name.value == "behavior_server":
                behavior_nodes.append(keywords.get("remappings"))

        self.assertEqual(len(behavior_nodes), 2)
        for remappings in behavior_nodes:
            self.assertIsInstance(remappings, ast.BinOp)
            self.assertIsInstance(remappings.op, ast.Add)
            self.assertIsInstance(remappings.right, ast.List)
            self.assertIn(
                ("cmd_vel", "cmd_vel_nav"),
                [tuple(item.value for item in entry.elts)
                 for entry in remappings.right.elts if isinstance(entry, ast.Tuple)],
            )

    def test_nonground_filter_rejects_implausibly_high_ground_reference(self):
        source = (Path(__file__).resolve().parents[1] / "src" /
                  "nonground_height_filter.cpp").read_text()
        self.assertIn('declare_parameter("ground_reference_max_slope"', source)
        self.assertIn("implausible_ground", source)
        self.assertIn("has_ground_elevation = false;", source)

    def test_map_navigation_temporal_obstacle_and_terrain_parameters(self):
        mapping = yaml.safe_load((CONFIG / "nav2_map_navigation.yaml").read_text())
        local = mapping["local_costmap"]["local_costmap"]["ros__parameters"]
        obstacle = local["temporal_obstacle_layer"]
        terrain = local["terrain_layer"]
        self.assertEqual(obstacle["observation_topic"], "/obstacles/blocking")
        self.assertEqual(obstacle["observation_timeout"], 1.0)
        self.assertEqual(obstacle["clearing_resolution"], 0.10)
        self.assertTrue(obstacle["subcell_geometry"])
        self.assertEqual(obstacle["geometry_margin"], 0.005)
        self.assertEqual(terrain["map_timeout"], 1.5)
        self.assertEqual(terrain["residual_step_soft_threshold"], 0.02)
        self.assertEqual(terrain["lethal_clear_frames"], 2)
        self.assertEqual(terrain["residual_step_lethal_threshold"], 0.05)
        self.assertTrue(terrain["residual_step_hard_constraint"])

        fastdem = yaml.safe_load((CONFIG / "fastdem_local.yaml").read_text())
        self.assertLessEqual(fastdem["topics"]["max_map_age"], 1.5)

        launch = (Path(__file__).resolve().parents[1] / "launch" /
                  "map_navigation.launch.py").read_text()
        for setting in (
                '"map_timeout": 1.5', '"terrain_max_age": 1.5',
                '"temporal_obstacle_filter_enabled": True',
                '"preserve_local_obstacle_positions": True',
                '"obstacle_grid_resolution": 0.10',
                '"tracking_frame": "odom"', '"raytrace_topic": "/cloud_registered_body"',
                '"obstacle_confirmation_window_frames": 5',
                '"obstacle_confirmation_hits": 2', '"obstacle_clear_ray_frames": 2',
                '"obstacle_max_unobserved_frames": 20',
                '"obstacle_raytrace_height_tolerance": 0.25'):
            with self.subTest(setting=setting):
                self.assertIn(setting, launch)

    def test_static_pcd_clearance_uses_fastlio_pointwise_ray_origins(self):
        bringup_root = Path(__file__).resolve().parents[1]
        launch = (bringup_root / "launch" / "map_navigation.launch.py").read_text()
        publisher = (bringup_root / "src" / "static_terrain_map_publisher.cpp").read_text()
        fastlio_root = Path(__file__).resolve().parents[2] / "FAST_LIO_ROS2"
        imu_processing = (fastlio_root / "src" / "IMU_Processing.hpp").read_text()
        laser_mapping = (fastlio_root / "src" / "laserMapping.cpp").read_text()

        self.assertNotIn("clearance_ray_origin", launch)
        self.assertNotIn("clearance_ray_origin_in_body", publisher)
        self.assertIn('"/cloud_registered_body_clearance"', laser_mapping)
        self.assertIn('"time_from_scan_end"', laser_mapping)
        self.assertIn("pointBodyMotionInScanEnd", imu_processing)
        self.assertIn("state_point.offset_T_L_I", laser_mapping)
        self.assertIn("ray_origin_x", publisher)


if __name__ == "__main__":
    unittest.main()
