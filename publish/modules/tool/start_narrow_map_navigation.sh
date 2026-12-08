#!/usr/bin/env bash
set -euo pipefail

# 有图导航内部入口；现场PCD由调用者指定，源码仓库不附带地图。
NAV_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
NAV_PROJECT_DIR="$(cd -- "${NAV_SCRIPT_DIR}/.." && pwd)"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  cat <<HELP
用法：$0 [参数名:=值 ...]

默认关闭底盘，仅观察定位、点云和规划。
  enable_chassis:=false           关闭底盘；确认独立停车/遥控接管后再设true
  visualize:=true                导航RViz；设false关闭
  gicp_visualize:=false           GICP专用RViz
  params_file:=${NAV_PROJECT_DIR}/src/bringup/config/nav2_map_navigation.yaml
  pcd_file:=${NAV_PROJECT_DIR}/PCD/clean_map.pcd
  map_cache_dir:=...              可省略，由实际PCD文件名自动派生
  resolution:=0.10                先验地图栅格10cm
  rebuild_map:=false              复用已有地图缓存
  local_costmap_resolution:=0.05  局部栅格5cm；设0.10可降低负载
  enable_fastdem:=true            保留地面高程链
  enable_local_terrain:=true      局部地形代价层
  enable_safe_forward_retry:=true 受限低速前进尝试；设false关闭
  sensor_height:=0.25             雷达中心离地高度(m)
  robot_height:=1.60              车高(m)
  clearance_margin:=0.10          上方净空余量(m)
  body_to_base_x:=-0.18           雷达/body到车体中心的既有平移(m)
  tracking_frequency_hz:=2.0      GICP跟踪频率(Hz)
  validity_timeout:=8.0           地图匹配有效期(s)
  max_consecutive_failures:=10    地图匹配连续失败上限

速度和规划参数从params_file读取，不能用任意launch参数替代：
  前进/倒车/角速度上限 0.30m/s / 0.10m/s / 0.30rad/s
  线/角加速度 0.30m/s² / 0.40rad/s²
  全局重规划5Hz；局部控制15Hz、速度平滑50Hz、底盘CAN发送200Hz；TEB固定内/外迭代3/2
  全局/局部膨胀0.05/0.10m，TEB软避障/软膨胀0.05/0.08m，前视2.5m
  TEB全局参考点间距0.20m、跟随权重30、最短路径权重0.5
  安全直行指令0.05m/s，软件尝试预算0.10m或2s；失败后按原流程等待2s重试
  全局净空软权重0.35、搜索半径0.50m；完整车体转弯扫掠和有限路径修正
  局部地图5cm，近车实测障碍细几何复核；实际车体55×44cm，局部padding0.5cm
  有图全局/局部/TEB/底盘计算轮廓55×34cm；RViz实际轮廓55×44cm
  同通道净空改善2.5cm参与原3次确认；不同方向的切换仍按原滞回
  同源有效terrain_geometry.npz自动启用；原PCD及terrain_map.npz保留
  全局按1.70m净空阻断低矮上方障碍；分支记忆保持移除

使用pcd_file指定现场PCD；省略map_cache_dir时按实际文件自动生成缓存目录。
HELP
  exit 0
fi

exec "${NAV_SCRIPT_DIR}/start_map_navigation.sh" \
  "params_file:=${NAV_PROJECT_DIR}/src/bringup/config/nav2_map_navigation.yaml" \
  "pcd_file:=${NAV_PROJECT_DIR}/PCD/clean_map.pcd" \
  sensor_height:=0.25 robot_height:=1.60 clearance_margin:=0.10 \
  body_to_base_x:=-0.18 \
  enable_fastdem:=true enable_local_terrain:=true \
  enable_safe_forward_retry:=true \
  resolution:=0.10 rebuild_map:=false \
  local_costmap_resolution:=0.05 \
  tracking_frequency_hz:=2.0 \
  validity_timeout:=8.0 \
  max_consecutive_failures:=10 \
  visualize:=true gicp_visualize:=false \
  enable_chassis:=false \
  "$@"
