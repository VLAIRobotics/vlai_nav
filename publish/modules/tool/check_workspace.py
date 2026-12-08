#!/usr/bin/env python3
"""Reject a copied ROS workspace whose installed entry points use another tree."""

import argparse
import ctypes
from pathlib import Path
import sys


def check_workspace(workspace):
    workspace = Path(workspace).resolve()
    problems = []
    resources = {
        "bringup": [
            "share/bringup/launch/map_navigation.launch.py",
            "lib/bringup/nonground_height_filter",
        ],
        "fast_lio": ["lib/fast_lio/fastlio_mapping"],
    }
    for package, names in resources.items():
        prefix = workspace / "install" / package
        if not prefix.is_dir():
            prefix = workspace / "install"
        for name in names:
            entry = prefix / name
            if not entry.is_file():
                problems.append(f"缺少安装文件：{entry}")
            elif not entry.resolve().is_relative_to(workspace):
                problems.append(f"安装文件仍指向其他工作区：{entry} -> {entry.resolve()}")
    cache = workspace / "build/bringup/CMakeCache.txt"
    if cache.is_file():
        for line in cache.read_text().splitlines():
            if line.startswith("CMAKE_HOME_DIRECTORY:INTERNAL="):
                source = Path(line.split("=", 1)[1]).resolve()
                if source != workspace / "src/bringup":
                    problems.append(f"构建缓存仍引用其他源码目录：{source}")
    return problems


def check_navigation_plugins(config_file):
    import yaml

    try:
        config = yaml.safe_load(Path(config_file).read_text())
        names = config["bt_navigator"]["ros__parameters"]["plugin_lib_names"]
        if not isinstance(names, list) or not names:
            return [f"Nav2 配置缺少行为树插件列表：{config_file}"]
    except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
        return [f"无法读取 Nav2 行为树插件配置：{config_file}: {error}"]
    problems = []
    for name in names:
        library_name = f"lib{name}.so"
        try:
            library = ctypes.CDLL(library_name)
            getattr(library, "BT_RegisterNodesFromPlugin")
        except (OSError, AttributeError) as error:
            problems.append(f"行为树插件无法按库名加载或缺少注册入口：{library_name}: {error}")
    controller = config.get("controller_server", {}).get("ros__parameters", {})
    if controller.get("FollowPath", {}).get("plugin") == "teb_local_planner::TebLocalPlannerROS":
        try:
            ctypes.CDLL("libteb_local_planner.so")
        except OSError as error:
            problems.append(f"TEB控制器或其依赖库无法加载：{error}")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("--plugin-config", type=Path,
                        help="After sourcing ROS/workspace, load every configured Nav2 BT plugin")
    args = parser.parse_args()
    problems = check_workspace(args.workspace)
    if args.plugin_config:
        problems.extend(check_navigation_plugins(args.plugin_config))
    if problems:
        print("[!] 工作区安装或导航插件环境异常，停止启动。", file=sys.stderr)
        for problem in problems:
            print(f"[!] {problem}", file=sys.stderr)
        print("[!] 请核对安装来源，重新 source install/setup.bash；缺少产物时再增量构建。", file=sys.stderr)
        return 1
    if args.plugin_config:
        print(f"[*] Navigation plugin preflight passed: {args.plugin_config}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
