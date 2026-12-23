# Passage Map Editor（C++ / Qt）

独立桌面地图与通道编辑器，支持 Qt 5/6 和 yaml-cpp。工具不链接 ROS、Nav2、TDT 或 OSQP；需要试规划时通过 QProcess 调用独立 `passage_cli`。

```bash
cmake -S tools/passage_map_editor -B build-editor -DCMAKE_BUILD_TYPE=Release
cmake --build build-editor --parallel
./build-editor/passage_map_editor --cli "$PWD/install/lc_passage_nav2/lib/lc_passage_nav2/passage_cli"
```

“导入地图”读取 map_server 保存的 YAML 与 PGM/PNG，保留分辨率、origin、yaw、negate 和阈值。三次点击绘制旋转矩形，支持拖动、旋转、缩放、删除、复制、撤销与重做；A/B 默认沿长轴自动放置，可在属性栏调整。A/B 必须仍在长轴中线上，位于区域两侧外部。

“保存/另存为”保存可继续编辑的工程 JSON 和图片；“导出导航通道文件”（Ctrl+Shift+E）输出 `field.passages.json`，加载现有地图后可“导入导航通道文件”（Ctrl+Shift+I）继续编辑。通道导出不包含测试起终点和测试障碍，普通地图文件由原 map_server 加载。

顶部按钮或“文件 → 导出地图 PGM”（Ctrl+Alt+S）将当前底图保存为 8 位灰度 `field.pgm`，同时生成同目录的 `field.yaml`，保留分辨率、origin、yaw 和栅格分类阈值。画墙、擦除后的修改会写入 PGM；通道标注、测试障碍、路径和调试显示不会画进底图。导出不需要先试规划，也不会替代工程保存；通道配置仍需单独导出 JSON。导航启动时将 `map` 参数指向导出的 YAML，并配合对应的 `passage_file` 使用。

接入 Nav2 时请优先“导入地图 YAML”，不要只打开同一张 PGM/PNG：图片没有 origin，默认 `(0,0)` 可能与导航地图相差数米。新版导出附带参考 origin/resolution/yaw；导入通道和离线导航启动都会检查参考是否匹配。通道是米制世界坐标，修改工程的 origin 字段不会自动重算已经画好的区域与端点。仓库的 `rmuc2025.json` 已转换到 `rmuc_2025.yaml` 的世界坐标。

导出前会拒绝偏离长轴中线、处于矩形内部或同侧的 A/B，提示使用“按区域自动对齐 A / B”。独立 CLI 与 Nav2 对中线的横向误差均要求不超过 1 mm。试规划失败时还可从结果 JSON 的 `passage_checks` 查看中线占据、未知或端点膨胀等具体原因。

属性包含方向、准备/释放距离、穿洞速度、变形/恢复停留时间和门梁相对高度过滤范围。可设置起终点、调用 CLI 试规划、查看中间地图与回放通道状态。试规划中的模拟障碍只供测试，不作为导航运行配置。

“同时清除区域内静态未知栅格”默认关闭。只有确认矩形是已知洞口投影时才开启，用于清除门梁边缘中间灰度形成的静态未知；它与“清除区域内静态投影”共同生效，不会清除区域外未知或合并后的实时障碍。此设置同时用于独立试规划与 Nav2 的静态地图处理。

CLI 试规划使用工程内的机器人半径等参数，实车运行参数则来自 nav2_params.yaml，比较两者结果时应保持参数一致。编辑完成后重新启动导航加载通道文件。运行接口详见 [导航说明](../../src/lc_passage_nav2/README.md)。

```bash
ctest --test-dir build-editor --output-on-failure
```

