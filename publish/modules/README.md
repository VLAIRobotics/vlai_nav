# vlai_nav ROS 2源码工作区

从本目录配置config/robot_hardware.yaml并执行tool/build_workspace.sh。源码仓库不携带build/install或现场地图。

- [仓库使用入口](../../README.md)
- [导航、建图与地图操作](../../docs/用户使用文档/01_导航操作与建图.md)
- [生产硬件配置](../../docs/用户使用文档/02_生产硬件配置与测试.md)
- [部署维护、参数和排障](../../docs/用户使用文档/03_部署维护与当前参数.md)
- [源码交付与移植](../../docs/用户使用文档/04_源码交付与移植.md)

从仓库根目录启动的CI和源码检查使用publish/modules/tool路径；导航命令在本工作区执行。单机参数、地图与生成目录由仓库根.gitignore管理。
