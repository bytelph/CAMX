# NC 文件材料去除仿真案例（短设计）

- 日期：2026-12-10（2026-12-14 更新）
- 目标：在「仿真 → 实测案例」新增「NC 文件仿真…」：用户在界面上手动选择
  NC 程序和毛坯 STL，刀具固定 Φ33×50 平底刀，做材料去除仿真。
  - 2026-12-10 初版：固定 `O001_ucut_original.nc` 前 6000 行。
  - 2026-12-14 更新：改为界面手动选择 NC/毛坯文件，**不限制 NC 行数**。
  - 参考实测：前 6000 行 = 2,993 个运动块、4,107 次 process 调用、1,901 个圆弧小段；
    完整 `O001_ucut_original.nc` 解析出 55,264 个运动块。
- 数据事实（已核对）：
  - NC 运动块：G0 1,347 / G1 25,322 / G2 20,448 / G3 8,151；A/C 恒为 0，实际三轴；
    坐标范围 X ±629.3、Y ±394.65、Z −374.4…55；全文件 G1 总长约 6.96 km、
    圆弧总长约 7.44 km。
  - 毛坯 STL 为 20 个三角形的轴对齐长方体，z 顶面 5、底面 −379.4，与 NC 坐标一致。
  - 刀具库实际为 D33 R1 牛鼻刀（切削长 275、刃长 50）；本案例按用户指定建模为
    Φ33×50 平底刀，忽略 R1 与 275 长度。
  - 外弧半径不一致的圆弧（数据集记录 509 段）按「起终点半径线性过渡的螺旋」离散，
    保留两端点，避免整段报错。

## 1. 目标与非目标

**目标**

1. 新增 Qt-free 的 NC 解析器：G0/G1/G2/G3、绝对/增量、mm/inch、G17、G53 机器坐标、
   G43.4 刀长补偿、括号注释、模态坐标、前 N 行截断；圆弧按圆心 I/J 与方向解析。
2. 新增 STL 读取（binary + ASCII）与「三角网格 → Z-MAP 高度场毛坯」装料
   （2026-12-15 起三轴 NC 驱动模型改为 Z-MAP；四轴/3+2/五轴联动仍用 Tri-Dexel）：
   - 轴对齐长方体直接填顶面高度；
   - 一般闭合网格沿 +Z 射线求最上方材料区间顶面（本案例为前者）。
3. 新增 NC 仿真 job（Sim 层，Qt-free）：
   - 解析整个 NC（`NcMillingJob::maxNcLines = 0`），不限制行数；
   - 圆弧按弦高容差切分为共线小段，每段用解析刀具下表面扫掠压低 Z-MAP 高度；
   - 每段只更新扫掠 XY 覆盖范围内的网格节点（不分配区间、不做三向布尔）；
   - 每个运动块完成后只标记 XY 变化区域覆盖的 2.5D Chunk（key={x,y,0}）；
   - 初始显示仍使用毛坯 STL 按 XY tile 裁剪直显，未切削 tile 不做高度场重建；
   - 每帧 8 ms 时间预算内尽量多处理 NC 块（只改高度场+标记 dirty），帧末统一重建
     一次脏 tile 并回调一次预览；结束/暂停交给 GUI 显示。
4. GUI：
   - 「仿真 → 实测案例 → NC 文件仿真…」按钮，打开 `NcSimulationDialog`；
   - 对话框内手动选择 NC 程序与毛坯 STL（原生文件选择器），显示固定刀具；
   - 「开始仿真」调用 `SimulationController::runNcMillingDemo(ncUrl, blankUrl)`，
     worker 线程调用 job；
   - 进度/耗时/暂停/重置沿用现有控件；刀具随路径显示；
   - 本场景强制「最终结果式」处理（不做逐段动画、不做时间轴回放、不构建扫掠体）。

**非目标**

- 不做刀具参数输入；刀具按案例固定。NC/毛坯通过文件选择器手动选择，不做路径记忆/工程持久化。
- 不做 5 轴 A/C 运动学；遇到非零 A/C 直接报错。
- 不做 B 样条/NURBS、G18/G19、R 格式圆弧、子程序、刀具半径补偿（G41/G42）。
- 不做与 `design.stl` 的自动比对。
- 不把 55k 段全量运行放进 CTest；CTest 用小型合成 NC/STL。

## 2. 关键取舍

| 问题 | 选择 | 理由 |
|---|---|---|
| 圆弧如何走 GPU | 按弦高容差切成共线小段，每段 `process()` | GPU 单区间路径要求位姿共线；多区间 GPU 不在本轮范围 |
| 弦高容差 | `max(0.05, dexelStep × 0.5)` mm | 1 mm 时 0.5 mm，与数据集 0.25 mm 切削公差同量级；前 6000 行约 1,901 段（全文件约 21 万段） |
| 扫掠几何 | `SweepGeometry::Discrete` + GPU | 连续包络 CPU 采样在 20 万段规模不可行 |
| 毛坯 Chunk 初始化 | 只标记 Dexel 区间端点的表面 Chunk | 全 AABB 会生成 34.7 万 Chunk |
| Chunk 大小 | 20 mm | 减少地图条目与逐段快照/发布开销 |
| 运行中显示 | 每 8 ms 帧片重建脏 tile 并预览 | 计算与视图解耦，一帧跨多块只更新一次网格 |
| 最终结果 | 结束时全量重建脏 Chunk、合并、显示 | 用户选择「全量去除」 |
| 精度 | 沿用「仿真 → 精度」选择（默认 1 mm） | 前 6000 行 1 mm 最终约 5.95M 三角形；2 mm 约 1.5M，建议大毛坯用 2 mm |
| 布尔事务 | 新增 `roiFastPath`：校验后只改 ROI 射线 | 旧路径每段复制/扫描 160 万射线模型；200 块从 78 s 降到 4 s |
| NC 范围 | 整个文件（不限制行数） | 用户指定；完整样例 55,264 块，1 mm 需要数十分钟 |
| 文件输入 | `NcSimulationDialog` 两个原生文件选择器 | 手动选择 NC/毛坯；开始按钮在两个路径都选好后启用 |

## 3. 架构与改动

```
Ribbon「仿真 → 实测案例 → NC 文件仿真…」
  → CamxWindow.openNcSimulationDialog()
  → NcSimulationDialog：选择 NC / 毛坯 STL → 开始仿真
  → CamxWindow.runNcMillingDemo(ncUrl, blankUrl)
  → SimulationController::runNcMillingDemo(ncUrl, blankUrl) [Scenario::NcMilling]
  → worker: runNcMillingJob(job, callbacks)
       解析整个 NC → 读取 STL → Z-MAP 毛坯 → XY tile 毛坯直显
       → 逐 NC 块：圆弧切分 → 解析刀具下表面 Z-MAP 扫掠 → 脏 tile 标记
       → 帧末重建一次 + 预览回调 → 最终重建 + 完成
```

新增文件：

- `src/Sim/NC/nc_program.h/.cpp`：NC 解析、圆弧离散。
- `src/Sim/Stock/stl_reader.h/.cpp`：STL → `TriMesh`。
- `src/Sim/Stock/mesh_stock.h/.cpp`：`TriMesh` → `TriDexelModel`（多轴用）；
- `src/Sim/ZMap/zmap_model.h/.cpp`：`TriMesh` → `ZMapModel` 高度场毛坯。
- `src/Sim/Demo/nc_milling_demo.h/.cpp`：NC 仿真 job（Qt-free，含前 N 行截断）。
- `tests/sim/test_nc_parser.cpp`、`test_stl_reader.cpp`、`test_mesh_stock.cpp`、
  `test_nc_milling_demo.cpp`、`test_roi_fast_path.cpp`、`bench_nc_milling.cpp`
  （手动性能基准）。

修改：

- `src/Sim/Chunk/chunk_manager.h/.cpp`：新增 `markDirtyCoords`。
- `src/Sim/Pipeline/motion_segment_processor.{h,cpp}` / `motion_segment_types.h`：
  新增 `roiFastPath`；`removedRayWorldBounds` 提升为公共函数供两条路径共用。
- `src/Sim/CMakeLists.txt`：加入新源文件。
- `src/Gui/SimulationController.h/.cpp`：新场景与 worker。
- `src/Gui/qml/Ribbon.qml`、`CamxWindow.qml`：新按钮与转发。
- `src/Gui/qml/NcSimulationDialog.qml`：NC/毛坯文件选择对话框（新增）。
- `src/Gui/qml.qrc`：加入对话框资源。
- `tests/sim/CMakeLists.txt`：注册新测试与基准。

## 4. 行为约定

- **NC**：`G53` 块不更新工件坐标；首个工件坐标运动块只初始化起始位姿，不切削；
  其余 G0/G1/G2/G3 按模态坐标生成运动块。`G0` 在毛坯顶面以上时跳过材料去除
  （刀具轴线 +Z、刀具整体在毛坯上方）。
- **圆弧**：`I/J` 相对起点；`G2` 顺时针、`G3` 逆时针；起终点重合按整圆处理；
  半径不一致时半径随角度线性过渡；Z 线性插值（螺旋）。
- **毛坯**：STL 轴对齐长方体直接用包围盒填充；一般网格用三方向射线奇偶求交。
  毛坯坐标即 STL 坐标，不做平移。
- **进度**：总步数 = 所选 NC 的全部运动块数（完整样例 55,264）；进度条与状态按块更新。
- **失败**：单段 `Rejected/Error` 计入失败数并继续；最终摘要报告失败段数。文件缺失、
  STL 无法解析、旋转轴非零、无运动块 → 整体失败。
- **暂停/重置**：每块/每圆弧小段检查取消；暂停保留最后预览，重置清空视口。
- **显示**：本场景不构建扫掠体，不做时间轴回放；始终按 8 ms 帧预算刷新预览，
  「只显示最终结果」时跳过中间帧、只在收尾重建预览。

## 5. 验收

1. 点击「NC 文件仿真…」弹出对话框；NC/毛坯各有一个「浏览…」，选中后路径显示；
   两者都选好前「开始仿真」呈禁用态。
2. 开始后界面不冻结；状态先显示解析/装料/重建毛坯表面，再显示块进度与耗时；
   完整样例总步数为 55,264（不限制行数）。
3. 初始可看到所选毛坯与 Φ33×50 刀具；每帧处理尽量多 NC 块后只重建一次脏网格，
   刀具位姿与材料去除预览按同一帧原子刷新，不出现刀具已前进而切削面片未更新的状态。
4. 暂停显示已处理块数；重置清空仿真显示；取消对话框不启动仿真。
5. 新增 5 个单元/集成测试通过；既有 CTest 全绿（当前 44/44）。
6. 手动基准 `bench_nc_milling` 能跑真实 NC 的前 N 行 / 前 N 块并打印耗时与段统计；
   1 mm、6000 行、无预览时约 86 s（Release）；GUI 1 mm 含 10 次预览与视口刷新约 3.5 min。
