# 第三方来源与许可记录

检查日期：2026-12-08。下表区分本地包声明和实际附带文本，不把声明冲突擅自改成新的授权。本项目包含修改过的集成代码，当前上游分支的文本不能自动替代本地历史代码的许可。

| 组件/路径 | 本地声明和材料 | 状态/处理 |
|---|---|---|
| FAST_LIO_ROS2 | package.xml为BSD；LICENSE为GNU GPL Version 2；子库保留各自版权头 | **待权利人确认冲突**，不能直接按BSD发布 |
| patchwork-plusplus | ros/package.xml为GPL-3.0；ros/LICENSE为MIT；cpp/cmake/LICENSE说明Eigen相关许可 | **待确认**ROS包装、核心及其历史版本各自范围，保留原文件 |
| bbs3d_ros2 / 3d_bbs | MIT，两个LICENSE及UPSTREAM.md | 保留文本、作者和已记录提交 |
| livox_ros_driver2 | LICENSE.txt说明MIT；RapidJSON另有license.txt | 保留分组件条款 |
| [Livox SDK2 1.5.2](https://github.com/Livox-SDK/Livox-SDK2/tree/c0796f04c143143899c87a773d9f6b7136453c0b) | 按上游 LICENSE.txt 中列出的组件与条款处理 | 构建时获取源码，项目补丁绑定 UDP 网口、隔离日志符号并设置独立库名。安装时随库保留 LICENSE.txt |
| small_gicp | MIT，LICENSE；包含上游注册测试数据 | 保留版权和测试数据 |
| small_gicp_relocalization | package.xml声明MIT，未附独立LICENSE | 保留声明；权利人需确认本地新增/修改代码授权 |
| teb_local_planner | BSD声明与LICENSE | 保留版权文本、修改源码和插件声明 |
| nav2_theta_star_planner | Apache-2.0声明与源码版权头/许可链接 | 保留原头部，发布前核对所需附带材料 |
| nav2_terrain_layer / teb_msgs | BSD-3-Clause / BSD声明 | 保留；本地新增代码范围需权利人确认 |
| FastDEM / fastdem_ros2 | BSD / BSD-3-Clause包声明，未附主库独立LICENSE | 保留声明，发布前核对主库原作者许可与本地修改 |
| FastDEM/lib/nanoGrid | BSD-3-Clause，LICENSE和UPSTREAM.md | 固定提交058a6a60aa5c4c681be3428f57dbfc5b8fd57f96；源码保留 |
| FastDEM/lib/nanoPCL | MIT，LICENSE | 保留；nanoflann另按其BSD文本 |
| FastDEM/lib/stb | MIT或公有领域双许可文本 | 保留原双许可说明 |
| bringup、tool、配置及本项目文档 | bringup包声明MIT；集成源码有本地新增/修改 | 项目权利人应确认可公开的范围和授权；此记录不代授许可 |

FAST-LIO中ikd-Tree、IKFoM等子库及其他文件自带版权/许可注释，继续按文件材料核对，不能用主包的一行声明覆盖所有嵌入代码。

## 上游核对入口

- [FAST-LIO原项目LICENSE](https://github.com/hku-mars/FAST_LIO/blob/main/LICENSE)、[ROS2 fork](https://github.com/Ericsii/FAST_LIO_ROS2)。本地LICENSE保留GPLv2全文，package.xml的BSD标签未被当作定论。
- Patchwork++当前上游的[根LICENSE](https://github.com/url-kaist/patchwork-plusplus/blob/master/LICENSE)为BSD-2-Clause，而[ROS包声明](https://github.com/url-kaist/patchwork-plusplus/blob/master/ros/package.xml)仍写GPL-3.0；这也不能直接消除本地MIT/GPL标签冲突。
- BBS来源和提交见 [UPSTREAM.md](publish/modules/src/bbs3d_ros2/UPSTREAM.md)；nanoGrid见 [UPSTREAM.md](publish/modules/src/FastDEM/fastdem/lib/nanoGrid/UPSTREAM.md)。

## 发布范围

本仓库仅发布源码、示例配置、文档和测试，不将现场地图或单机参数作为开源数据。公开发布前应完成上述确认，保留必要全文和版权声明。若项目权利人决定整体发布策略，应按确认后的组件授权范围处理，而非统一替换LICENSE文件。
