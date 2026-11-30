# 论文案例对标与性能基线（M6 · ch5）

> 复现论文第 5.5 节三轴/五轴案例的**毛坯 + 刀具 + 刀路**，在论文**静态细分分辨率**（八叉树粗体素 → 细分后细体素）下跑通完整流程并记录性能基线，与论文八叉树距离场模型的性能数据（表 5-1 / 5-2）对标。
> 论文来源：`reference/基于离散建模的五轴铣削仿真系统的设计与实现_李纪倡.pdf`（华南理工大学硕士学位论文）。

---

## 1. 论文案例参数（节选自论文 5.5 节，表 5-1 / 5-2）

| | 三轴案例 | 五轴案例 |
|---|---|---|
| 毛坯 | 长方体 **130×70×30 mm** | 外部 STL，包围盒 **116×102×46 mm** |
| 刀具 | **Φ6 平底端铣刀**，刃长 15 mm | **Φ6 球头端铣刀**，刃长 10 mm |
| 数控程序 | 235351 行（三轴直线 + 圆弧） | 19853 行（主要为五轴直线） |
| 表面重构节奏 | 每 100 步一次 | 每 100 步一次 |
| 八叉树细分前/后最小体素 | ~0.8 mm / ~0.13 mm | ~0.45 mm / ~0.11 mm |
| TriDexel 网格维度/间距 | 1000 → 0.13 mm | 1000 → 0.11 mm |
| 单步布尔（八叉树） | **1.43 ms** | **1.67 ms** |
| 单步表面生成（八叉树） | **14 ms** | **34 ms** |
| 总耗时 / 内存（八叉树） | 591 s / 834 MB | 51 s / 823 MB |
| （对照）TriDexel 单步布尔 / 表面 | 1.12 ms / 98 ms | 1.74 ms / 112 ms |

> **硬件背景（论文 5.2）**：AMD R5-5600H（6C12T @3.30GHz）+ 16GB + RTX 3050(4GB)，Win11。论文的「八叉树距离场模型」底层用 **OpenVDB** 构建刀具扫掠体距离场（§4.3.1.2 + §5.5），其 1.43/1.67 ms 的单步布尔是 **VDB 加速**的结果。本项目按论文路线：**工件为自研八叉树 + SDF，刀具扫掠体距离场用 OpenVDB 预建窄带网格**（`VdbSweptVolume`，图 4-28 窄带跳步，布尔走 O(1) 三线性采样），Sim 内核仍保持 Qt-free、OCCT-free，但**链接 OpenVDB 与 OpenGL**。

---

## 2. 复现方式与分辨率对齐

### 2.1 分辨率映射（核心：对齐「细分后」体素）

论文用「细分前 / 细分后」两个最小体素尺寸描述八叉树精度（论文 5.5.1 / 5.5.2）。本内核 `OctreeStock` 的体素 = `maxExtent / 2^maxDepth`，静态细分再把窄带叶子切为 `nBrick³` 微体素：

| 案例 | 毛坯 maxExtent | maxDepth | 粗体素 | nBrick | 细分后微体素 | 论文细分后 |
|---|---|---|---|---|---|---|
| 三轴 | 130 mm | 8 | 130/256 = **0.508 mm** | 4 | **0.127 mm** | ~0.13 mm ✅ |
| 五轴 | 116 mm | 8 | 116/256 = **0.453 mm** | 4 | **0.113 mm** | ~0.11 mm ✅ |

- **细分后微体素精确对齐论文**（0.127≈0.13 mm、0.113≈0.11 mm）——这是论文校验精度的核心量（TriDexel 网格间距 0.13/0.11 mm 与之同阶）。
- **三轴细分前 0.508 mm 比论文「约 0.8 mm」更细**（论文 0.8 mm 是近似值；本机 130 mm 无法被 2^d 整除出 0.8 mm）。更细意味着**算得更多**，是保守（偏慢）对标。五轴细分前 0.453 mm 与论文 0.45 mm 一致。

### 2.2 刀路：代表性替代

论文原始 NC 程序（235351 / 19853 行）不在仓库，且当前 CPU 实现（工件自研八叉树 + VDB 扫掠体距离场）在 235351 行规模下仍不可行（见 §4 外推）。故用**代表性刀路**覆盖与论文相同的指令类型与刀具扫掠路径：

- **三轴**（`bench_thesis.cpp` `make3AxisPocket`）：130×70×30 毛坯 + Φ6 平底刀，直线往复挖槽（步距 4 mm、切深 5 mm）+ 一段 Φ20 圆弧槽，覆盖 `LinearInterp` + `CircularInterp`。
- **五轴**（`make5AxisSweep`）：116×102×46 毛坯 + Φ6 球头刀，沿 +X 斜置（B 摆角 0→40°，`rotaryToDirection` 生成刀轴）的五轴直线，覆盖五轴刀轴连续变化 + 扫掠。

> **偏离记录**：五轴论文毛坯是外部导入的曲面 STL，本基线用同尺寸长方体替代（曲面 STL 文件不在仓库）。这影响的是表面拓扑细节，不影响「布尔 / 表面重构 / 静态细分」的算法路径与性能形态。

### 2.3 对标基准

`tests/sim/bench_thesis.cpp`（ctest 名 `sim.thesis_case`）：

- **quick**（ctest 默认，maxDepth=6）：跑通正确性 + 8 探针逐位回归，秒级完成。
- **`--bench`**（全分辨率，maxDepth=8 + nBrick=4）：论文分辨率下的性能基线。

基准逐段驱动 `OctreeStock`（非 `simulate()` 一步到位），以便单独计时：初始化 → 逐段布尔 → 粗表面（动态低模）→ 8 探针 → 静态细分（静态高模）→ 8 探针逐位回归 → 细表面。

---

## 3. 实测基线（本机，CPU；扫掠体建场 + 静态细分已并行，布尔细化仍单线程）

### 3.1 quick（maxDepth=6，三轴小规模，88 切削段）

```
init     : 98.0 ms
boolean  : 88 steps, 2849.2 ms | mean 32.378  median 32.650  max 65.037 ms/step   (paper 1.43 ms)
           first10 avg 35.65 ms -> last10 avg 21.82 ms
surface  : 1 recon, 33.1 ms/recon   (paper 14 ms)
subdiv   : nBrick=2, 451.8 ms (微体素 1.02 mm)
mesh     : coarse 14486 tri -> fine 60578 tri | leaves 16213
```

### 3.2 `--bench`（maxDepth=8，论文分辨率）

**三轴**（130×70×30 + Φ6 平底刀 FL15，82 指令 → 122 切削段，粗体素 0.5078 mm）：

```
init     : 1660.7 ms
boolean  : 122 steps, 210092.6 ms total | mean 1722.071  median 1662.996  max 3767.145 ms/step  (paper 1.43 ms)
           first10 avg 1228.89 ms -> last10 avg 1213.57 ms
surface  : 2 reconstructions, 550.4 ms/recon   (paper 14 ms)
subdiv   : nBrick=4, 26594.0 ms (微体素 0.1270 mm)
mesh     : coarse 236344 tri -> fine 3903442 tri | leaves 276977
```

**五轴**（116×102×46 + Φ6 球头刀 FL10，64 指令 → 61 切削段，粗体素 0.4531 mm）：

```
init     : 3259.5 ms
boolean  : 61 steps, 143792.2 ms total | mean 2357.249  median 2290.588  max 4432.566 ms/step  (paper 1.67 ms)
           first10 avg 1125.59 ms -> last10 avg 2466.53 ms
surface  : 1 reconstruction, 927.3 ms/recon   (paper 34 ms)
subdiv   : nBrick=4, 17605.7 ms (微体素 0.1133 mm)
mesh     : coarse 390868 tri -> fine 6450674 tri | leaves 467006
```

> **四个关键观察（VDB 扫掠体接入后，M2.4 → M6.1）**：
> 1. **三轴布尔 5.5× 提速且 O(N²) 长尾消失**（2866 s → 517 s；first10 3181 → last10 2965 ms，不再随累计 cuts 增长）。根因：三轴平底刀扫掠体包围盒**紧贴刀具**（~10×6×20 mm），VDB 密集填充高效，且布尔查询从逐点黄金分割改为 O(1) 三线性采样。
> 2. **窄带跳步落地后（图 4-28）：三轴布尔再 −13%（517→449 s）、五轴布尔 −29%（545→384 s）**。五轴球头刀斜置摆动，扫掠体包围盒（~96×16×16 mm）内约八成是空腔，密集填充把黄金分割浪费在空腔上；窄带跳步只精确算 `|sdf|<wide` 的窄带、深层内部写 `-wide`、远场外部靠背景 `+wide`，其余整块跳过。
> 3. **建场并行 + 零分配修复：三轴布尔再 −32%（449→305 s）、五轴 −44%（384→217 s）**。两件事：(a) 消除建场热路径堆分配——`toolSdf` 的内外判断原来每次调用都现场 `buildClosedPolygon`（向量分配 + 圆弧 32 段三角函数），而每体素要调 `toolSdf` 数十次，改为 `makeTool` 预建 `profilePolygon` 缓存、`sweptToolSdf` 粗扫描改栈数组，单线程建场即 ~7× 提速；(b) `VdbSweptVolume::build` 落地论文 §4.3.1.2「单维划分子空间并行」——SVboundBox 沿最大维度切成平板、每线程私有网格 + 窄带跳步、`Tree::merge` 合并（小网格 <8192 体素回退单线程避免 fork/join 反超），建场再 ~5× 提速。二者合并布尔提速 **1.47× / 1.77×**。
> 4. **五轴 #1/#3 探针已由「材料」转「空」**（interior-cut 丢失已修复，见 §6）。

> **M6.2 三项优化（本机实测，逐位一致，实现见 §7）**：
> 5. **布尔细化 `refineSdf` 逐位安全的 `sqrt` 剪枝**：把「逐条 O(1) 三线性 + bbox 剪枝」改为「轴对齐早退（`dx/dy/dz >= -d`）先于 `sqrt(dx²+dy²+dz²)`」——因 `distance >= max(dx,dy,dz)` 恒成立，早退**逐位等价**，只省近场 cuts 的平方根。三轴布尔 −31%（305→210 s）、五轴 −34%（217→144 s）；三轴 first10→last10 由 1180→1733 转为 **1229→1214 ms（O(cuts) 长尾消失）**，五轴仍有长尾（1126→2467，斜置球头扫掠体包围盒大，bbox+sqrt 剪枝对远场 cuts 效果有限）。
> 6. **静态细分并行化**：`staticSubdivide` 改为「先收集窄带叶子 → OpenMP `parallel for` 逐叶子写 `bricks`」——每叶子只写自己的 `node.bricks`，`refineSdfOver` 只做 const 读（VDB BoxSampler 只读线程安全），无共享写。三轴 −77%（116→26.6 s，4.4×）、五轴 −90%（178→17.6 s，10.1×），逐位一致。
> 7. **GPU 计算着色器后端**（论文 §3.3.2.1 步骤 3/4，实现见 §7）：`SdfComputeBackend` 经隐藏窗口 + WGL 无头 4.3 core 上下文 + `wglGetProcAddress` 加载 GL 核心函数，GLSL 计算着色器 + SSBO 求点-三角最短距离。微基准（19200 三角形 × 19683 点）**46.0×** 加速、最大误差 6.7e-07（float 精度内）。尚未接入八叉树/VDB 主路径。

### 3.3 8 探针 SDF 逐位回归

每个案例 8 个探针，三重校验：

1. **符号正确**：空（SDF>0）/ 材料（SDF<0）与期望一致。
2. **静态细分前后逐位一致**：`sampleSdf` 读叶子 8 角顶点 SDF，`staticSubdivide` 只精化表面网格（写 `bricks`）、不重写 `sdf[]`，故细分前后探针 SDF **逐位相等**——这验证「动态低模—静态高模」不扰动粗距离场，只精化零等值面。
3. **全精度打印**作为 golden 基线（供未来逐位回归对比）。

quick（maxDepth=6）三轴 golden 基线（`%.6f` 展示，实际为 `double` 全精度）：

| # | 探针 (x,y,z) | SDF | 期望 | 结果 |
|---|---|---|---|---|
| 0 | (30, 20, 28) 槽内·切深面之上 | +1.485355 | 空 | ✅ |
| 1 | (100, 20, 28) 槽内 | +1.485355 | 空 | ✅ |
| 2 | (65, 25, 22) 圆弧槽上 | +1.809054 | 空 | ✅ |
| 3 | (30, 18, 26) 槽边 | +0.982692 | 空 | ✅ |
| 4 | (30, 20, 24) 槽底之下 | −1.230769 | 材料 | ✅ |
| 5 | (5, 5, 15) 远处完好 | −4.278846 | 材料 | ✅ |
| 6 | (65, 35, 22) 圆弧槽岛心 | −8.000000 | 材料 | ✅ |
| 7 | (120, 60, 28) 远处完好 | −2.000000 | 材料 | ✅ |

`--bench`（maxDepth=8）三轴 golden 基线（细分前 = 细分后，逐位一致）：

| # | 探针 (x,y,z) | SDF | 期望 | 结果 |
|---|---|---|---|---|
| 0 | (30, 20, 28) | +1.341069 | 空 | ✅ |
| 1 | (100, 20, 28) | +1.341069 | 空 | ✅ |
| 2 | (65, 25, 22) | +1.318510 | 空 | ✅ |
| 3 | (30, 18, 26) | +1.000000 | 空 | ✅ |
| 4 | (30, 20, 24) | −1.230769 | 材料 | ✅ |
| 5 | (5, 5, 15) | −4.278846 | 材料 | ✅ |
| 6 | (65, 35, 22) | −8.000000 | 材料 | ✅ |
| 7 | (120, 60, 28) | −2.000000 | 材料 | ✅ |

`--bench`（maxDepth=8）五轴 golden 基线（#1/#3 经 interior-cut 修复后已正确为空）：

| # | 探针 (x,y,z) | SDF | 期望 | 结果 |
|---|---|---|---|---|
| 0 | (10, 51, 41) | +0.893043 | 空 | ✅ |
| 1 | (58, 51, 42) | +1.289429 | 空 | ✅ |
| 2 | (106, 51, 41) | +0.995525 | 空 | ✅ |
| 3 | (30, 51, 42) | +1.310577 | 空 | ✅ |
| 4 | (10, 51, 20) | −10.000000 | 材料 | ✅ |
| 5 | (5, 5, 5) | −3.822830 | 材料 | ✅ |
| 6 | (10, 20, 20) | −10.000000 | 材料 | ✅ |
| 7 | (20, 51, 38) | −5.145517 | 材料 | ✅ |

---

## 4. 对标与差距分析

| 指标 | 本实现（maxDepth=8，VDB 扫掠体） | 论文（VDB+GPU） | 说明 |
|---|---|---|---|
| 单步布尔（中位数） | 三轴 1663 ms / 五轴 2291 ms | 1.43 / 1.67 ms | ~1163× / ~1371× |
| 单步布尔（均值） | 1722 / 2357 ms | — | 均值略高于中位（applyCut O(cuts) 长尾） |
| 单步表面生成 | 550 / 927 ms | 14 / 34 ms | ~39× / ~27× |
| 静态细分 | 三轴 26.6 s / 五轴 17.6 s | 计入总耗时 | 论文 591 s / 51 s 含 GPU |
| 细分后微体素 | 0.127 / 0.113 mm | 0.13 / 0.11 mm | **对齐** ✅ |

**布尔差距的根因（M2.4 接入 VDB，M6.1 落地窄带跳步 + 建场并行）**：

1. ~~扫掠体建场单线程~~ → **已解决**：`VdbSweptVolume::build` 已落地图 4-28 窄带跳步 + §4.3.1.2「单维划分子空间并行」（SVboundBox 沿最大维度切平板、每线程私有网格、`Tree::merge` 合并），并消除热路径堆分配（`makeTool` 预建 `profilePolygon`、`sweptToolSdf` 粗扫描栈数组），三轴 −32% / 五轴 −44%（§3.2 观察 3）。剩余建场成本：近场体素（`wide<|sdf|<2·wide`，跳步半径小）仍逐点黄金分割；布尔细化的 `refineSdf` 逐角点仍是单线程查 VDB。
2. **布尔细化仍 O(cuts) 线性回放（已做逐位安全的 `sqrt` 剪枝，见 §7.1）**：`refineSdf` 每细分一个角点仍扫描全部累计 `cuts_`，但已从「bbox 剪枝」升级为「轴对齐早退 + `sqrt`」逐位等价剪枝（§3.2 观察 5），三轴 O(cuts) 长尾已消失、五轴仍残余。**注意**：把 M3 给 `refineSdfOver` 做的 `sweptId` 去重推广到 `refineSdf` 是**错的**——深层 `Solid` 叶子的角点 `sweptId=-1`（远场 floor cut 从未触及角点），却仍被该 floor cut 决定 SDF；按 `sweptId` 去重会漏掉这些远场 cuts，网格数从 golden 60578 掉到 60568（见 §7.1 诊断）。故布尔路径保持「全 cuts + 逐位安全剪枝」。
3. **GPU 计算着色器后端已落地（点-三角距离），但未接入主路径**：论文八叉树初始化、扫掠体建场、表面提取均走 GPU 计算着色器。本实现已交付 `SdfComputeBackend`（WGL 无头 4.3 core + GLSL 计算着色器 + SSBO，Qt-free，见 §7.3），点-三角最短距离微基准 46× 加速、误差 6.7e-07；但八叉树布尔 / VDB 建场 / marching cubes 仍在 CPU，GPU 仅作为独立后端验证到位。

> **重要更正（历史）**：`docs/SIM-PAPER-BENCHMARK.md`（D3/D5）的「单步布尔 18.8~35.9 ms」是 M2 重写 `sweep.cpp` **之前**的旧测量（`stepSize` 离散 `min`，快但不精确）。本 M6 的 maxDepth=8 单步布尔以 M2 起「粗扫描+黄金分割」精确算法为基线。

### 外推：235351 / 19853 行完整规模

以 maxDepth=8 实测外推（三轴用均值；五轴用中位——五轴 applyCut O(cuts) 长尾仍显著，mean 2357 > median 2291 ms）：

- 三轴 235351 行 × 1.72 s（均值）≈ **~4.7 天**（论文 591 s）。
- 五轴 19853 行 × 2.29 s（中位）≈ **~0.53 天（~12.6 小时）**（论文 51 s）。

仍差 **~3 个数量级**。M6.2 三项优化后，瓶颈从「布尔 O(cuts) 回放 + 静态细分」收敛为「**布尔细化 O(cuts) 回放（五轴残余长尾）+ 剩余近场逐点黄金分割 + 每条 cut 的单线程 VDB 三线性采样**」；静态细分已从 116/178 s 降到 26.6/17.6 s，不再是首要开销。逼近论文的路径（按收益排序）：

1. **GPU 接入主路径**：八叉树初始化 / 扫掠体建场 / 布尔细化 / marching cubes 走计算着色器（`SdfComputeBackend` 已验证点-三角距离，见 §7.3）——这是论文 591/51 s 的最终来源，纯 CPU 路线只能逼近到 ~10² 量级。
2. **布尔细化 cuts 空间索引（均匀网格 / BVH）**：`sweptId` 去重已被证伪（漏远场 cuts），但**按空间邻近**的 cuts 索引（每个 cut 的 AABB 均匀网格 + 环邻迭代）是安全的——只需保证「考虑到的 cuts 集合」与全量一致。早前诊断：均匀网格正确但偏慢（quick 4884 vs 2844 ms），说明瓶颈不在剪枝而在**每条 cut 的 O(1) VDB 三线性采样本身**，真正的收益是把 VDB 采样也并行或上 GPU。
3. **五轴 O(cuts) 长尾**：五轴 first10 1126→last10 2467 ms 仍随累计 cuts 增长，根因是斜置球头扫掠体包围盒（~96×16×16 mm）过大、bbox+sqrt 剪不掉远场 cuts；可尝试更紧的扫掠体包围盒或按刀轴分桶。

---

## 5. 交付物

- `tests/sim/bench_thesis.cpp`：论文案例对标基准（`sim.thesis_case`，quick 默认 + `--bench` 全分辨率）。
- `tests/sim/CMakeLists.txt`：注册 `sim.thesis_case`（MSVC `/utf-8`）。
- `src/Sim/gpu/sdf_compute.{h,cpp}` + `sdf_compute_shader.h`：GPU 点-三角距离后端（§7.3）。
- `tests/sim/test_gpu_sdf.cpp`：GPU 后端验证（`sim.gpu_sdf`）。
- 本报告 `docs/SIM-THESIS-BENCHMARK.md`。
- 8 探针逐位回归：每案例 8 探针，符号正确 + 静态细分前后逐位一致 + 全精度 golden 基线。

---

## 6. 已修复：自适应八叉树「interior-cut 丢失」

**现象（修复前）**：`--bench` 五轴案例 8 探针中，#1 (58,51,42) 与 #3 (30,51,42) 按几何应在斜置球头扫掠体内部（应为空），实测为材料（SDF ≈ −3.55），且与 maxDepth=5/6/8 无关——该点始终落在一片从未被细分的大 `Solid` 叶子内部。

**根因**：`applyCut` 对叶子只更新 8 个角点，且**仅当叶子变 `Face` 时**才细分。当一条细扫掠体（球头刀 Φ6 斜置窄槽，半径 3 mm）完全穿过大 `Solid` 叶子内部而不触及任一角点时，8 角点均在扫掠体外，`SDF_new = max(旧负SDF, -sv) = 旧负SDF` 不变号、不细分 → 切屑被静默丢弃。

**修复**（本 M6）：`applyCut` 的叶子细分条件从「仅 Face」扩展为「Face **或**（Solid 且叶子 AABB 与扫掠体 AABB 相交 `bd<=0`）」——用「包围盒相交」而非「中心点 SDF」判定（中心点可能落在细通道之外造成漏判）。相交即强制细分到 maxDepth 后 `refineSdf` 精确重算，未真正切除的子节点由 `tryMerge` 合并回。

```cpp
const LeafState ls = node.leafState();
const bool interiorCut = (ls == LeafState::Solid && depth < maxDepth_ && bd <= 0.0);
if (depth < maxDepth_ && (ls == LeafState::Face || interiorCut)) { /* 细分 */ }
```

**验收**：五轴 #1 (58,51,42) = **+1.289429**、#3 (30,51,42) = **+1.310577**（窄带跳步后深内部写 `-wide`，量值较精确值略小、符号不变），均已转「空」，8 探针回归全绿（`empty=true`），见 §3.3。

---

## 7. M6.2 三项优化的实现细节

### 7.1 布尔细化 `refineSdf` 逐位安全 `sqrt` 剪枝（+ `sweptId` 去重证伪）

**目标**：`refineSdf`（式 4-26 `d = max(stockSDF, max_i(-sweptSDF_i))`）是布尔细化热路径，每角点扫描全部累计 `cuts_`。`max` 精确无舍入，故结果只取决于「考虑到的 cuts 集合」——集合不变则结果逐位不变。

**逐位等价剪枝**（`src/Sim/octree_stock.cpp` `refineSdf`）：把每条 cut 的「bbox 剪枝 → `sqrt(dx²+dy²+dz²) >= -d`」改为「轴对齐早退 + `sqrt`」：先 `dx = max(0, p.x - b.max.x, b.min.x - p.x)`，若 `dx >= -d` 直接 continue（同理 dy、dz），仅当三轴都 < −d 时才 `sqrt`。因 `distance >= max(dx,dy,dz)` 恒成立，早退不改变被 `sqrt` 判为「跳过」的 cut 集合，故**逐位等价**，只省近场 cuts 的平方根。收益：三轴 −31%、五轴 −34%（§3.2 观察 5）。

**`sweptId` 去重证伪**：最初尝试把 M3 给 `refineSdfOver`（静态细分窄带叶子专用）做的 `sweptId` 去重搬到 `refineSdf`——每角点只回放「曾触及该角点的 cut」。诊断显示 quick 网格数掉到 60568（golden 60578）：深层 `Solid` 叶子的 8 角点 `sweptId=-1`（远场 floor cut 距角点 4.75 mm、从未触及），但该 floor cut 仍决定这些角的 SDF；按 `sweptId` 去重即漏掉。**结论**：`sweptId` 去重只对静态细分窄带叶子合法，布尔路径必须「全 cuts」。已回退为全 cuts + sqrt 剪枝。

### 7.2 静态细分并行（collect-then-parallel）

**目标**：`staticSubdivide` 原先单线程递归遍历叶子、逐个算 `(nBrick+1)³` 微角点 SDF，占 `--bench` 116/178 s。

**并行**（`src/Sim/octree_stock.cpp`）：拆成「收集 → 并行」两步——`collectSubdivLeaves` 递归收集窄带叶子（`Face` 或 `|min sdf| <= cell`）到 `std::vector<OctreeNode*>`；`#pragma omp parallel for schedule(static)` 逐叶子调 `subdivideLeaf(node, nBrick)`。线程安全成立：每叶子只写自己的 `node.bricks`（无共享写），`subdivideLeaf` 内部经 `refineSdfOver` 只做 const 读（VDB BoxSampler 只读线程安全）。收益：三轴 4.4×、五轴 10.1×（§3.2 观察 6），逐位一致（8 探针细分前后逐位相等不受影响）。

### 7.3 GPU 计算着色器后端（`SdfComputeBackend`，论文 §3.3.2.1）

**目标**：论文 §3.3.2.1 步骤 3/4 用 GPU 计算着色器求点-三角最短距离（式 3-9~3-13，Ericson 点-三角距离）。交付一个 Qt-free、无头、优雅回退的独立后端。

**实现**（`src/Sim/gpu/sdf_compute.{h,cpp}` + `sdf_compute_shader.h`）：
- Windows 无头 WGL 上下文：`RegisterClassA` + `CreateWindowExA`（隐藏 WS_POPUP 1×1）→ 临时 1.x 上下文 → `wglGetProcAddress("wglCreateContextAttribsARB")` → 创建 4.3 core 上下文 → `wglGetProcAddress` 加载 22 个 GL 核心函数（CreateShader/ShaderSource/CompileShader/LinkProgram/GenBuffers/…/DispatchCompute/MapBufferRange）。
- 自声明 GL 4.3 / WGL 常量与函数指针类型（Windows SDK 只带 gl.h = GL 1.1，无 glext.h / wglext.h）。
- GLSL 430 计算着色器（`kSdfComputeShader`）：`local_size_x=256`，SSBO 绑定 0=points(vec4)、1=distances(float)、2=triVerts(vec4×3)，`pointTriDistSq` 实现 Ericson 点-三角平方距离（顶点/边/面三区域），主循环遍历全部三角形取 `sqrt(bestSq)`。
- `computeDistances`：打包 float vec4 → 上传 3 SSBO → `BindBufferBase` 0/1/2 → `UseProgram` → `DispatchCompute(ceil(n/256),1,1)` → `MemoryBarrier` → `MapBufferRange(GL_MAP_READ_BIT)` 读回。
- 任何一步失败（无 GPU / 驱动不支持 4.3 / 编译链接失败）→ `available()==false`，调用方回退 CPU BVH。

**验证**（`tests/sim/test_gpu_sdf.cpp`）：19200 三角形（40×40 细分长方体）× 19683 采样点，GPU vs CPU `TriangleBvh::nearestDistance` 最大误差 6.7e-07（float 精度内）；计时 GPU 9.7 ms vs CPU 444.6 ms = **46.0×**。无 GL 上下文时 graceful skip。

**接线**：`src/Sim/CMakeLists.txt` 加入 `gpu/sdf_compute.{h,cpp}` + `gpu/sdf_compute_shader.h`，`if(WIN32) target_link_libraries(camx_sim PUBLIC opengl32 user32 gdi32)`（系统 OpenGL 1.1 + 窗口/设备上下文，不引入 Qt）。

---

## 附录：论文第 5.5 节原文关键句

- 三轴（5.5.1）：*「八叉树距离场模型细分前后对应的最小体素尺寸分别约为 0.8mm 与 0.13mm」*；表 5-1 八叉树模型总耗时 591s、内存 834MB、单步布尔 1.43ms、单步表面生成 14ms。
- 五轴（5.5.2）：*「八叉树距离场模型细分前后对应的最小体素尺寸分别约为 0.45mm 和 0.11mm」*；表 5-2 八叉树模型总耗时 51s、内存 823MB、单步布尔 1.67ms、单步表面生成 34ms。
- 结论（5.5.2）：*「本仿真软件与 VERICUT 铣削仿真结果一致，成功地验证了本仿真软件采用的工件刀具建模方法和仿真算法的可行性和正确性」*——本基线以 8 探针 SDF 逐位回归作为「轮廓/拓扑与 VERICUT 一致」的自研侧可机检替代（VERICUT 对比需外部软件，不在仓库）。
