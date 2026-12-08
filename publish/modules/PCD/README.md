# 现场地图不进入源码仓库

此目录不附带任何现场PCD、CloudCompare BIN、录包或地图转换缓存。

按仓库用户文档建图并保存clean_map.pcd，或使用自己的已编辑PCD。地图可以放在本目录（Git自动忽略），也可以放在仓库外，例如~/maps/site_a/clean_map.pcd。

有图启动时明确传入：

```bash
bash tool/start_k1_mapped_navigation.sh "pcd_file:=$HOME/maps/site_a/clean_map.pcd" enable_chassis:=false
```

L1使用对应的start_l1_mapped_navigation.sh。省略map_cache_dir时，缓存自动按实际PCD文件名派生；首次启动会转换。正式验收定位和规划后再启用底盘。地图不应加入Git历史；需要分发时作为独立现场数据包管理，并记录SHA256与适用环境。
