<p align="center">
  <a href="https://github.com/VLAIRobotics"><img src="https://raw.githubusercontent.com/VLAIRobotics/.github/main/profile/assets/LOGO.png" alt="VLAI Robotics" width="360" /></a>
</p>

# vlai_nav

VLAI Robotics navigation source workspace for L1 differential-drive and K1 omnidirectional mobile robots.

VLAI Robotics 未来动力 L1 / K1 导航源码交付工程，提供无预先地图导航、有图重定位导航、建图、地图处理、诊断和硬件适配配置。

当前版本为 **v1.1.0**（2026-12-22）。L1 和 K1 均支持 Mid-360L。更新记录见 [CHANGELOG.md](CHANGELOG.md)，原始交付基线见 [SOURCE_BASELINE.json](SOURCE_BASELINE.json)。

## 1. 环境与交付范围

- Ubuntu 22.04、ROS 2 Humble、Python 3.10、Livox Mid-360 系列，目标机为 Orin NX。
- 支持L1两轮差速和K1四轮全向，每种车型都有无图/有图两种导航模式。
- Git仓库仅包含源码、示例配置、文档和测试，不包含build/install、单机参数、现场PCD、录包或地图缓存。
- 无图模式提供实时点到点导航，不包含自动选择探索目标的闭环。不同控制协议的新底盘需要开发适配和实车验收。
- 项目由多许可证组件组成，请保留 [LICENSE.md](LICENSE.md) 和 [THIRD_PARTY.md](THIRD_PARTY.md) 中的原有声明与待核对项，不对整个仓库统一改授MIT/BSD。

## 2. 文件结构

```text
vlai_nav/
├── README.md                          # 使用入口
├── CHANGELOG.md                       # 版本更新
├── VERSION.txt / RELEASE.sha256        # 版本与源码发行指纹
├── LICENSE.md / THIRD_PARTY.md         # 许可范围与第三方材料
├── docs/用户使用文档/                   # 编号操作、生产、维护和交付说明
└── publish/modules/                   # 独立ROS 2源码工作区
    ├── src/                           # 13个运行包及相关测试
    ├── config/robot_hardware.example.yaml
    ├── tool/                          # 构建、四种导航、建图与检查入口
    └── PCD/README.md                   # 地图独立管理说明
```

## 3. 首次配置与整体构建

先按 [部署文档](docs/用户使用文档/03_部署维护与当前参数.md) 准备 ROS 2、rosdep 和 patch。首次构建驱动会下载并校验固定版本的 Livox SDK2。离线机器可提前准备同一份压缩包。

```bash
git clone https://github.com/VLAIRobotics/vlai_nav.git
cd vlai_nav
source /opt/ros/humble/setup.bash
cd publish/modules
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
cp -n config/robot_hardware.example.yaml config/robot_hardware.yaml
```

**L1 和 K1 的无图导航、有图导航、建图均支持 Mid-360L。** 在 `config/robot_hardware.yaml` 的 `hardware.l1.lidar` 或 `hardware.k1.lidar` 中填写 `model: mid360l` 和实际 IP。模板分别以 L1 搭配 Mid-360、K1 搭配 Mid-360L 为例。原有配置省略 `model` 时沿用 `mid360`。

填写本机编号、车型、CAN、雷达IP、主机IP/网卡和安装实测值。单机YAML由Git忽略，生产适配见 [硬件配置与测试](docs/用户使用文档/02_生产硬件配置与测试.md)。修改YAML不会自动配置Linux网络或CAN波特率。

结束导航并确认车辆停稳后，在publish/modules中构建：

```bash
bash tool/build_workspace.sh --dry-run
bash tool/build_workspace.sh
source install/setup.bash
python3 tool/check_workspace.py .
```

构建器使用单编译进程、顺序构建、3500MiB内存限制；新机器应自行构建，不复制其他机器的build/install。换终端后，从仓库根目录加载：

```bash
source /opt/ros/humble/setup.bash
source publish/modules/install/setup.bash
cd publish/modules
```

## 4. 两车型、两种导航入口

以下均在publish/modules、已经加载ROS和本工作区环境的终端执行。先关闭底盘核对感知和定位，每次只运行一套：

```bash
# L1无图
bash tool/start_l1_unmapped_navigation.sh enable_chassis:=false visualize:=true
# K1无图
bash tool/start_k1_unmapped_navigation.sh enable_chassis:=false visualize:=true
```

有图模式需要现场PCD，仓库不附带地图：

```bash
pcd_file="$HOME/maps/site_a/clean_map.pcd"
# L1有图
bash tool/start_l1_mapped_navigation.sh "pcd_file:=$pcd_file" enable_chassis:=false gicp_visualize:=false
# K1有图
bash tool/start_k1_mapped_navigation.sh "pcd_file:=$pcd_file" enable_chassis:=false gicp_visualize:=false
```

只选择实际车型的一条。核对急停/遥控接管、车体轮廓、点云、定位和规划后，结束进程，以同一命令改为enable_chassis:=true再测试。详细启动、建图、保存、CloudCompare编辑和新图接入见 [导航操作文档](docs/用户使用文档/01_导航操作与建图.md)。

## 5. 使用文档

| 文档 | 内容 |
|---|---|
| [01 导航操作与建图](docs/用户使用文档/01_导航操作与建图.md) | L1/K1四种导航、地图采集/保存/编辑和接入 |
| [02 生产硬件配置与测试](docs/用户使用文档/02_生产硬件配置与测试.md) | 单机YAML、网口/IP/CAN、安装量与逐台验收 |
| [03 部署维护与当前参数](docs/用户使用文档/03_部署维护与当前参数.md) | 依赖、构建、架构、参数、排障和回归 |
| [04 源码交付与移植](docs/用户使用文档/04_源码交付与移植.md) | 文件范围、移植边界、指纹、源码包制作和接收 |

## 6. 版本与源码包

Git管理可重建源码；源码包和校验文件作为独立发行附件管理，不将压缩包或现场地图提交Git历史。源码包可从 [Releases](https://github.com/VLAIRobotics/vlai_nav/releases) 获取；没有附件的版本也可直接克隆源码构建。

正式打包前按 [源码交付说明](docs/用户使用文档/04_源码交付与移植.md) 更新版本号与清单，再从仓库根目录运行以下命令。

```bash
PYTHONDONTWRITEBYTECODE=1 python3 publish/modules/tool/check_source_tree.py --check-release
python3 publish/modules/tool/package_release.py
```

源码CI执行无ROS检查，不等于完整Orin编译或实车性能验收；验证边界见交付文档。

## Support / 技术支持

请通过 [VLAI Robotics 官方组织](https://github.com/VLAIRobotics) 的客户支持渠道联系，并提供车型、软件版本、模式和完整错误日志。不要提交单机私有参数、现场地图或账号凭据。
