# 模具镶块原始 NC 全量仿真测试案例（短设计）

- 日期：2026-12-10
- 目标：在「仿真」页新增一个固定测试案例：Φ33×50 平底刀，解析
  `O001_ucut_original.nc` 的前 6000 行为刀路（用户指定范围），以
  `blank.stl`（1219.6×730×384.4 mm 长方体毛坯）为初始毛坯，做材料去除仿真。
  - 2026-12-10 用户中途确认：不跑全文件，只截取 NC 前 6000 行。
  - 实测：前 6000 行 = 2,993 个运动块、4,107 次 process 调用、1,901 个圆弧小段。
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
2. 新增 STL 读取（binary + ASCII）与「三角网格 → Tri-Dexel 毛坯」装料：
   - 轴对齐长方体走快速填充；
   - 一般闭合网格走射线奇偶求交体素化（本案例为前者）。
3. 新增 NC 仿真 job（Sim 层，Qt-free）：
   - 只解析前 6000 行（`NcMillingJob::maxNcLines = 6000`）；
   - 圆弧按弦高容差切分为共线小段，每段走现有 GPU 单区间扫掠路径；
   - 三方向结果校验通过后，只对 ROI 射线就地执行事务布尔（`roiFastPath`），
     不复制整个 Tri-Dexel 模型、不构造全尺寸 sweep 网格、不扫描全网格；
   - 每个运动块完成后只标记实际变化射线附近的 Chunk；
   - 初始只标记毛坯表面 Chunk，避免 34.7 万个内部 Chunk 全量重建；
   - 运行中按进度里程碑重建脏 Chunk 并回调预览；结束/暂停交给 GUI 显示。
4. GUI：
   - 「仿真 → 实测案例 → 模具镶块 NC」按钮；
   - `SimulationController` 新增场景，worker 线程调用 job；
   - 进度/耗时/暂停/重置沿用现有控件；刀具随路径显示；
   - 本场景强制「最终结果式」处理（不做逐段动画、不做时间轴回放、不构建扫掠体）。

**非目标**

- 不做通用 NC 导入对话框/参数表单；路径与刀具参数按测试案例固定。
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
| 运行中显示 | 每 10% 重建脏 Chunk 并预览 | 兼顾反馈与全网格合并开销 |
| 最终结果 | 结束时全量重建脏 Chunk、合并、显示 | 用户选择「全量去除」 |
| 精度 | 沿用「仿真 → 精度」选择（默认 1 mm） | 前 6000 行 1 mm 最终约 5.95M 三角形；2 mm 约 1.5M，建议大毛坯用 2 mm |
| 布尔事务 | 新增 `roiFastPath`：校验后只改 ROI 射线 | 旧路径每段复制/扫描 160 万射线模型；200 块从 78 s 降到 4 s |
| NC 范围 | 只读前 6000 行 | 用户指定；约 2,993 块，1 mm 约 80 s 仿真 + 6 s 重建 |

## 3. 架构与改动

```
Ribbon「仿真 → 实测案例 → 模具镶块 NC」
  → CamxWindow.runMoldInsertNcDemo()
  → SimulationController::runMoldInsertNcDemo()        [Scenario::MoldInsertNc]
  → worker: runNcMillingJob(job, callbacks)
       解析 NC → 读取 STL → Tri-Dexel 毛坯 → 表面 Chunk 初始化
       → 逐 NC 块：圆弧切分 → MotionSegmentProcessor → 脏 Chunk 标记
       → 里程碑重建 + 预览回调 → 最终重建 + 完成
```

新增文件：

- `src/Sim/NC/nc_program.h/.cpp`：NC 解析、圆弧离散。
- `src/Sim/Stock/stl_reader.h/.cpp`：STL → `TriMesh`。
- `src/Sim/Stock/mesh_stock.h/.cpp`：`TriMesh` → `TriDexelModel`、表面 Chunk 收集。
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
- `tests/sim/CMakeLists.txt`：注册新测试与基准。

## 4. 行为约定

- **NC**：`G53` 块不更新工件坐标；首个工件坐标运动块只初始化起始位姿，不切削；
  其余 G0/G1/G2/G3 按模态坐标生成运动块。`G0` 在毛坯顶面以上时跳过材料去除
  （刀具轴线 +Z、刀具整体在毛坯上方）。
- **圆弧**：`I/J` 相对起点；`G2` 顺时针、`G3` 逆时针；起终点重合按整圆处理；
  半径不一致时半径随角度线性过渡；Z 线性插值（螺旋）。
- **毛坯**：STL 轴对齐长方体直接用包围盒填充；一般网格用三方向射线奇偶求交。
  毛坯坐标即 STL 坐标，不做平移。
- **进度**：总步数 = 前 6000 行内的 NC 运动块数（实测 2,993）；进度条与状态按块更新。
- **失败**：单段 `Rejected/Error` 计入失败数并继续；最终摘要报告失败段数。文件缺失、
  STL 无法解析、旋转轴非零、无运动块 → 整体失败。
- **暂停/重置**：每块/每圆弧小段检查取消；暂停保留最后预览，重置清空视口。
- **显示**：本场景不构建扫掠体，不做时间轴回放；「只显示最终结果」开关不影响
  本场景（始终按里程碑预览）。

## 5. 验收

1. 点击「模具镶块 NC」后界面不冻结；状态先显示解析/装料/重建毛坯表面，再显示块进度与耗时。
2. 初始可看到 1219.6×730×384.4 的毛坯与 Φ33×50 刀具；运行中刀具沿刀路移动。
3. 至少每 10% 出现一次工件预览；结束后显示最终毛坯，槽/腔几何与 NC 一致。
4. 暂停在数秒内生效；重置清空仿真显示；再运行可重新开始。
5. 新增 5 个单元/集成测试通过；既有 CTest 全绿（当前 44/44）。
6. 手动基准 `bench_nc_milling` 能跑真实 NC 的前 N 行 / 前 N 块并打印耗时与段统计；
   1 mm、6000 行、无预览时约 86 s（Release）；GUI 1 mm 含 10 次预览与视口刷新约 3.5 min。
