# 仿真内核 1:1 复刻计划（对照李纪倡论文）

> 本计划**取代** `docs/SIM-KERNEL-PLAN.md`（P0–P6）与 `docs/SIM-DEEPEN-PLAN.md`（D1–D5）的范围界定。
> 此前两版把论文读窄了：漏掉了 TriDexel 一整条主线、把八叉树初始化与扫掠体距离场都换成了自研近似、静态细分用暴力回放替代 sweptAttr 精算。
> 本版以论文（`reference/基于离散建模的五轴铣削仿真系统的设计与实现_李纪倡.pdf`，142 页）为唯一依据，**逐算法 1:1 复刻**。

---

## 0. 目标与范围（五大研究内容）

论文摘要可拆为**五项具体研究内容**，本计划以此为唯一组织主线：

| # | 研究内容 | 论文章节 | 里程碑 | 关键公式/算法 |
|---|---|---|---|---|
| 1 | 工件 / 刀具 / 数控指令三大核心数据模型一体化 | ch3 | M1 | TriDexel 式 3-1~3-6；八叉树式 3-7/3-8 + 3-12~3-14；VDB `meshToLevelSet`；回转母线 L1/A1/L2/L3/L4；数控式 3-20 LERP |
| 2 | 基于回转母线参数的**通用**扫掠体生成算法（基座） | 3.4 + 4.1 | M1.4 + M2.1/M2.2 | 直线/圆弧段分解；工具 SDF 式 4-17~4-21；`SV_SDF = min_t Tool_SDF` 式 4-22；位姿 LERP 式 4-23 |
| 3 | TriDexel 五轴扫掠体 OpenGL 表面建模采样 | 4.2.1 | M5.1 + M5.3 | 式 4-1 离散 / 4-2 次数 / 4-3 实例化 / 4-5 屏幕对齐；min/max 深度；FBO 池；Dexel 一维布尔 |
| 4 | 分层模型 VDB 五轴扫掠体距离场 | 4.3.1 | M2 | 工具 SDF + 迭代 SV_SDF；式 4-24/4-25 体素对齐；单维划分并行；窄带；布尔式 4-26 |
| 5 | 差异化精度优化（精度/效率平衡 + 精度固定） | 4.2.2 + 4.3.2 | M3 + M5.2 | TriDexel 母线解析矫正式 4-6~4-12 + 圆弧黄金分割(4-13~4-16)；分层静态细分 sweptAttr + 式 4-27/4-28 |

**核心设计原则（贯穿全文）**：研究内容 2 的`回转母线刀具（直线/圆弧段）`是两条路线的**唯一通用几何基座**；TriDexel 与分层模型因"精度表达与布尔运算策略的本质差异"采用**差异化**算法——TriDexel 走 GPU 渲染管线深度采样（3）+ 母线解析矫正（5a），分层走 VDB 距离场解耦布尔与 SDF（4）+ 静态细分（5b）。两条路线**共享基座、不共享采样/布尔实现**。

摘要的三条性能主线 → 里程碑：**统一数据模型**（M1）、**扫掠体实时算法改进**（M2/M5）、**效率平衡与可变精度**（M3/M5.2）。

- **范围**：完整内核，分层优先。三套工件模型（TriDexel / SDF 八叉树 / VDB）+ 两类扫掠体算法 + 两种表面重构全部复刻。
- **依赖**：链接 **OpenVDB**（VDB 模型与扫掠体）与 **OpenGL**（计算着色器 + 实例化渲染）。Sim 保持 **Qt-free / OCCT-free**（OpenGL ≠ Qt，OpenVDB ≠ OCCT）。
- **顺序**：先分层路线（论文"以 SDF 八叉树为主"），后 TriDexel GPU 路线。

---

## 1. 论文算法 ↔ 模块映射总表

| 章节 | 论文算法 | 现有代码 | 处置 |
|---|---|---|---|
| 3.2 | TriDexel 模型（XYZ 三向 Dexel 链表）+ STL 初始化 | 无 | **新增** `tri_dexel.{h,cpp}` |
| 3.3.2.1 | SDF 八叉树初始化（粗糙八叉树→Z 向 Dexel 判符号→误差 K 合并→GPU 精确距离回填） | `octree_stock.cpp` 走 BVH 有向距离 + 保守自适应 | **重写** init 为论文流程 |
| 3.3.2.2 | VDB 模型（OpenVDB `meshToLevelSet`） | 无 | **新增** `vdb_model.{h,cpp}` |
| 3.4 | 回转母线刀具（五参数→L1/A1/L2/L3/L4）+ 表面网格 + 刀具 SDF | `tool_profile` / `tool_sdf` 已有 | **扩展**（补偿量、多刀、夹持器） |
| 3.5 | 数控指令（G00/G01/G02/G03 + T M6）+ 位姿 LERP + MRR | `instruction.h` 已有类型，无解析器 | **扩展** `cl_data.h` 解析器 + MRR |
| 4.2.1 | TriDexel 扫掠体：OpenGL 实例化渲染 + 深度缓冲 min/max + FBO 池 | 无 | **新增** `tri_dexel_sweep` + GPU 后端 |
| 4.2.2 | 回转母线参数解析矫正深度（直线二次 / 圆弧四次+黄金分割） | 无 | **新增** `generatrix_correct` |
| 4.2.1.4 | Dexel 一维布尔 | 无 | **新增** `dexel_boolean` |
| 4.3.1 | VDB 扫掠体距离场（工具 SDF 迭代求 SV_SDF + 窄带）+ 八叉树布尔 `max(-SDF_SV,SDF_old)` | `sweep.cpp` 离散采样；`applyCut` 实时算 | **重写** 扫掠体为 VDB + 迭代；布尔公式保留 |
| 4.3.2 | 静态细分重构（Bricks + sweptAttr，动态低模-静态高模） | `static_subdivide` / `octree_node` 有骨架，`refineSdf` 回放全部 cuts | **重写** 为 sweptId 精算 |
| 2.4.1 | 四棱柱表面重构（TriDexel 专用 + 动态阈值） | 无 | **新增** `quad_pillar` |
| 2.4.2 | SDF Marching Cubes | `marching_cubes` 已有 | **对齐**（15 配置 + 查找表 + SDF 插值） |

---

## 2. 依赖与构建

### 2.1 根 CMake 接线

- 根 `CMakeLists.txt` 已有 `CAMX_WITH_OPENVDB`（默认 OFF）。本计划把 Sim 的 VDB 相关源文件置于该开关下，`find_package(OpenVDB REQUIRED)`（**无 `COMPONENTS core`** —— vcpkg 的 OpenVDB 端口不提供该 component，用裸 `find_package`）。
- vcpkg 安装：`vcpkg install openvdb:x64-windows`（无 `[core]` feature）。该端口的 Boost/TBB/OpenEXR/Imath/Blosc 均为硬依赖；`tools`/`nanovdb`/`ax` 为可选 feature（默认关闭，会引入 glew/glfw/cuda/llvm），本计划不需要。构建 CAMX 时加 `-DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake`。
- 新增 `CAMX_WITH_SIM_GL`（默认 ON，随 OCCT/GL 环境）。`find_package(OpenGL REQUIRED)`，引入 GL loader（`glad`，vendored 到 `src/3rdparty/glad`，GL 4.3+）。
- OpenVDB 头文件用 `openvdb/openvdb.h`，链接 `OpenVDB::openvdb`；`openvdb::initialize()` / `openvdb::uninitialize()` 在 Sim 生命周期入口/出口调用。

### 2.2 Qt-free 的 OpenGL 上下文

论文在 Qt 应用内用 OpenGL；CAMX 的 Sim 必须 Qt-free，故需要**无头 GL 上下文**：

- 定义抽象 `GpuBackend`（编译着色器、SSBO、FBO、compute dispatch、readback）。
- Windows 实现：**WGL pbuffer** 上下文（`wglCreateContextAttribsARB`，GL 4.3 core）+ GLAD 加载函数指针。置于 `Sim/gpu/` 目录，与 GUI 解耦。
- 后续 GUI 如需共享上下文，可注入自己的 `GpuBackend` 实现（策略模式，复用论文 §5.3.3 的 `TriDexelMilling`/`OctreeMilling` 策略思路）。

> 说明：八叉树初始化的计算着色器（3.3.2.1）属于数据模型层，故 `GpuBackend` 在 M1 就要落地（先只做 compute 路径，渲染路径 M5 再加）。

---

## 3. 里程碑

### M1 — 数据模型层 1:1（ch3）

**M1.1 TriDexel 模型（3.2）** — 新增 `tri_dexel.{h,cpp}`

目标：三向正交 Dexel 链表网格，弥补单向 Dexel 的边缘缺失（图 3-2/3-6/3-7）。

数据结构（对齐图 3-5）：
```cpp
struct DexelNode { double start, end; DexelNode* next; };       // 存采样方向深度区间，next 构成升序链表
struct DexelArray { int N; double unitLength;                    // N×N 网格，UnitLength 即仿真精度
                    double ox, oy, oz; std::vector<DexelNode*> heads; }; // 采样射线起点基准；heads 空指针=无 Dexel
enum class Dir { Z, X, Y };
struct TriDexelModel { DexelArray z, x, y; };                   // 三向可不同 N/unitLength
```

初始化（3.2.2，逐式对齐）：
1. AABB `ModelBox`：遍历 `TriMesh.vertices` 得 `(xmin,ymin,zmin)/(xmax,ymax,zmax)`；`DexelLength = max(maxx−minx, maxy−miny, maxz−minz)`；`UnitLength = DexelLength/N`。Z 向 `Z_DexelArray[i][j]` 射线起点 `P=(xmin+i·UL, ymin+j·UL, zmin)`、方向 +Z（X/Y 向同理，射线起点/方向随采样轴置换）。
2. `ModelHeightArray[N][N]`（`std::vector<std::vector<double>>`）缓存每格交点深度。
3. 逐三角形 `(V0,V1,V2)`：`TriBox` AABB → 投影 XY → 索引范围（式 3-1：`MinXIndex=max(⌊(TriXmin−xmin)/UL⌋,0)`、`MaxXIndex=min(⌈(TriXmax−xmin)/UL⌉,N−1)`，Y 同理）→ 遍历该范围射线：2D 点在三角形内判定（式 3-2~3-4，边向量 `V12/V23/V31` 与点向量 `P1/P2/P3` 叉积 `C1/C2/C3` 符号一致）→ 深度 `Depth=(xn(x1−px)+yn(y1−py))/zn+z1`（式 3-5/3-6；`zn==0` 面片平行采样射线跳过；注意论文式 3-6 缺括号，按语义修正，见 §6.6）→ 压入缓存。
4. 每格深度升序排序 + 相邻去重 → 两两配对 `(start,end)` 建 `DexelNode` 链表（水密模型应得偶数个深度，图 3-3/3-4）。
5. X/Y 向各执行一遍（采样轴置换）。

接口：
```cpp
void init(const TriMesh& m, int Nz, int Nx, int Ny);
const DexelNode* node(Dir d, int i, int j) const;                 // 取链表头
bool isInside(Dir d, int i, int j, double depth) const;           // 奇偶配对判定（供布尔/符号查询）
```

验收：茶壶 9000 面片三向初始化正确、闭合；三向渲染互补无边缘缺失（对齐图 3-9/3-10）。

---

**M1.2 SDF 八叉树初始化重写（3.3.2.1）** — 改 `octree_stock.{h,cpp}`

目标：**解耦空间分割与精确距离场**——CPU 建粗糙树判符号，GPU 只算精确无向距离（论文 saddle 2 万面片 CPU 210s → GPU 9s，加速 23:1）。

数据结构：已有 `OctreeNode{sdf[8], bitState, sweptId[8], bricks, child[8]}`、`leafState()`（0x00 Empty / 0xFF Solid / 其余 Face，论文 3.3.1 用 bitState=0/256）。另给初始化用的 Dexel 节点加两个**面片 id**（`faceIdStart/faceIdEnd`）供临时距离场。

论文流程（**替换**现有 BVH 有向距离 + 保守自适应）：
1. 满细分建**粗糙八叉树**到 `maxDepth`（非自适应，先只建空间结构）。
2. 单向 Z 向 `DexelGrid`（已有，式 3-7/3-8）判 8 角顶点内外 → 填 `bitState`（式 3-8：存在 Dexel 节点使 `dexel_min < zmin+c·voxel_edge < dexel_max` 即内部）。
3. 临时距离场 `Distance_temp`：顶点对应 Dexel 节点保存的两面片 id，算点到两面片最短距离取 min（临时、只用于合并判定）。
4. 自底向上合并：8 子全 Empty / 全 Solid → 合并；8 子全 Face → 父体素 8 顶点临时距离场三线性插值 `Liner_Distance`，与子顶点 `Child_Distance` 比较，**8 个子节点均满足** `|Child_Distance − Liner_Distance| < K` 才合并（`errorK` 正式启用；论文原文"当存在 <K"按"区域平坦 = 全部子节点误差均 <K"理解，否则无意义）。
5. 提取叶子 8 顶点 `OctreePoints`。
6. **GPU 计算着色器**（`GpuBackend`）：SSBO 传 `OctreePoints/TriangleVertex/TriangleIndex/PointDistances`，每线程一个顶点，遍历全部面片算点到三角最短**无向**距离——式 3-11 判投影点是否在三角形内（三叉积符号一致）→ 内则面距离 `dface=|n·P1|/|n|`（式 3-12）、外则点边距离 `dedge=|V21·clamp(t,0,1)−P1|`（式 3-13），取 min；barrier 后回读 `PointDistances`。
7. `SDF_final = sign(Distance_temp) · Distance_Map[Key_Vertex]`（式 3-14，`Key_Vertex` 由 XYZ 组合哈希到无向距离）。

保留：`bitState`/`leafState()`（Empty/Solid/Face）已对齐论文 3.3.1。
删除：保守外接球 `buildAdaptive`、`BVH::signedDistance` 在 init 里的角色（BVH 仍可留作 TriDexel 求交/后续加速）。

验收：saddle（130×92×31，2 万面片）初始化；GPU 相对 CPU 有数量级加速；误差 K 合并减少叶子数。

---

**M1.3 VDB 模型（3.3.2.2）** — 新增 `vdb_model.{h,cpp}`

- `openvdb::tools::meshToLevelSet<openvdb::DoubleGrid>(transform, triangles, quads)`（论文 3.3.2.2 / 4.3.2.2 明确"双精度/double 类型网格"，统一用 `DoubleGrid` 而非 `FloatGrid`）；`Transform::createLinearTransform(voxelSize)`，论文默认 0.5mm、节点配置 5-4-3（中间/中间/叶 = 32³/16³/8³）。
- 封装 `VdbStockModel`：提供 `sampleSdf(world)`（`grid->tree().getValue` + world↔index 反变换）与 `grid()` 访问器，供布尔/重构。
- 生命周期 `openvdb::initialize()` / `openvdb::uninitialize()`。

验收：STL→VDB 体素化 + 距离场填充；与八叉树模型同一毛坯的零等值面一致。

---

**M1.4 刀具扩展（3.4）** — 扩 `tool_profile.{h,cpp}`

- 已有 `ToolSegment{Line/Arc}` 对齐论文 segment 结构：Line 存 `{rad_start, rad_end, cosAng}`（论文存 cos 不存角），Arc 存 `{center_rad, center_height, arc_rad, cosAng_start, cosAng_end}`，segment 存 `{height_start, height_end}`（图 3-22/3-23/3-24）。
- 五参数 → L1/A1/L2/L3/L4（式 3-15/3-16 等）：圆角锥度刀按底到顶 L1(底直线)→A1(圆角弧)→L2(锥面)→L3(竖直刀身)→L4(顶闭合)。平底/球头/圆角/锥度是退化特例。
- 增：`Tool{ compensation, toolNumber }`；`ToolLibrary`（`ToolNumber → index` 映射，对应论文 `ProfileTool`）；夹持器 `Holder`（可选，随装配视图）。
- 工具表面网格（3.4.2）：直线段取两端点绕 Z 轴按 θ 采样（式 3-17，顶点 2(n+1)、面片 2n）；圆弧按 `α=ArcAng/k` 离散（式 3-18/3-19）后再绕 Z 轴采样。供 M5 实例化渲染（注意式 3-19 论文有笔误，见 §6.6）。

验收：五参数（平底/球头/圆角/锥度/锥度圆角）→ 回转母线 → 表面网格正确闭合。

---

**M1.5 数控指令（3.5）** — 扩 `instruction.h` + 新增 `cl_data.{h,cpp}`

- `Posture` 位姿 LERP（式 3-20）：`Position/Direction = Last·(1−t) + Target·t`，direction 插值后归一化。**1:1 默认 LERP**；当前 `sweep.cpp` 的 SLERP 改为选项 `SimOptions::slerpDirections=false`（默认关）。
- 解析器：G00→RapidMove、G01→LinearInterp（XYZ F）、G02/G03→CircularInterp（XY 平面，R 或 I/J；R<0 圆心角>180°；五轴 I/J/K 刀轴矢量）、`T…M6`→ChangeTool。
- `FeedRate` + 工件体积 → MRR（瞬时去除率）。
- 已有 `InstructionType{RapidMove, LinearInterp, CircularInterp, ChangeTool}` 与 `Instruction` 已对齐；补 `arcCenter/arcRadius/arcClockwise` 的 G02/G03 解析与五轴刀轴 I/J/K。

> 注：CLData 是 CAMX 中心 IR（CLAUDE.md）。论文的 G 代码解析器映射到 `Cam/Post` 的 CLData 解析；Sim 内核只消费 `Instruction`。本里程碑在 Sim 内提供 `Instruction → buildCutPath`（已有）与 MRR 接口。

---

### M2 — 分层路线扫掠体（4.3.1）

**M2.1 工具 SDF（4.3.1.1）对齐** — 核对 `tool_sdf.cpp`

- 3D→2D 降维：`Pz=(P−C)·D`、`Px=|((P−C)·D)·D − (P−C)|`（式 4-17~4-19，`C`=刀尖、`D`=刀轴单位矢量）。
- 点到 Line 段：投影落在 SE 上取垂距，否则 `min(|PS|,|PE|)`（图 4-23）。
- 点到 Arc 段：`θ_A = atan2(center_height−Pz, center_rad−Px)`（式 4-20）；`θ_s<θ_A<θ_e` → `|PA|=abs(|PC|−Arc_rad)`（式 4-21），否则取 `min(到起点,到终点)`（图 4-24）。
- 射线法定号：从 P 引平行 +Z 射线，与母线交点个数奇偶判定（偶=外、奇=内），据此给最短距离加符号（图 4-25）。
- 现有 `tool_sdf.cpp` 已基本一致，补齐圆弧段"交点落弧外取端点"分支（`θ_A` 判定）。

**M2.2 扫掠体 SDF 迭代求极值（4.3.1.1）** — 重写 `sweep.cpp`

- `SV_SDF(p) = min_{t∈[0,1]} Tool_SDF(p, lerpPosture(from,to,t))`（式 4-22 定义 + 式 4-23 位姿 LERP）。
- 迭代法（论文"梯度下降或黄金比例搜索等迭代算法"）：对 t 做少量**粗扫描**定位各峰（Tool_SDF(t) 非严格单峰）→ 对每峰用**黄金分割（0.618）**细化 t → 返回全局最小 Tool_SDF。替换现有 `sweepSamples` 离散取 min。
- `sweepSamples` 保留给 M5（TriDexel 实例化渲染的位姿离散）。
- 统一入口 `double sweptToolSdf(const Tool&, const Posture& from, const Posture& to, double stepSize, Vec3 p, bool slerpDirections = false)`：`stepSize` 仅决定粗扫描密度（`nCoarse = clamp(sweepSamples(...), 8, 32)`），精度由黄金分割保证、与 stepSize 解耦；`slerpDirections=false` 默认 LERP（式 3-20/4-23），true 时刀轴改 SLERP（与 LERP 扫出同一大圆弧，仅参数化不同）。
- `sweptToolBounds` 同步加 `slerpDirections` 参数；`OctreeStock::subtractSweptTool`、`staticSubdivide`、`VdbSweptVolume::build`、`simulate()` 均透传该选项。
- 新增测试 `test_sweep_extrema.cpp`：粗 stepSize 下（离散采样仅 2 样本）仍精确收敛到解析真值。

**M2.3 VDB 扫掠体距离场模型（4.3.1.2）** — 新增 `vdb_sweep.{h,cpp}`

- 体素大小与八叉树对齐：`VoxelSize = max(maxLen, maxWid, maxHei) / 2^N`（式 4-24，N=八叉树最大层数）。
- `SVboundBox` 对齐偏移（式 4-25）：八叉树采样点在**角顶点**非中心，故 `VoxelCountMin=⌊(SVbox.min.X−Stock.min.X)/voxelSize⌋`、`VoxelCountMax=⌈…⌉`，`SVbox.min.X = Stock.min.X + (VoxelCountMin−0.5)·voxelSize`（max 同理），使体素中心与角顶点对齐。
- 按**最大维度**单维划分子空间并行（论文以 X 最大为例按间距 k 分割，其余两维串行等距；实现 OpenMP/TBB）。
- 每体素**中心**采样 `SV_SDF`，**双精度**存 `openvdb::DoubleGrid`（4.3.2.2 亦用 double）。
- **窄带优化**（图 4-28）：`|sdf|<wide` → 更新体素 + 继续相邻；`|sdf|>wide` → 跳过 `(abs(sdf)−wide)` 范围内体素。
- 输出 `VdbSweptVolume`（`DoubleGrid` + `sampleSdf(world)` 访问器）。

**M2.4 八叉树布尔（4.3.2.1）** — 改 `octree_stock.cpp` 的 `applyCut`

- 更新式：`SDF_new = max(−SDF_SV, SDF_old)`（式 4-26，内负外正，当前已对）。
- 从根逐层向下，按子节点 `NodeBox` 与 `SVboundBox` 在 **xy / xz / yz 三平面投影均相交** 剪枝（当前 `cutBounds_` bbox 剪枝等价）。
- Leaf 分类处理（图 4-32）：
  - Empty → 若存在顶点 `|SDF|<wide` 则更新窄带顶点，更新后仍含窄带顶点则保留、否则删除。
  - Solid/Face → 更新 8 顶点；全正 → 转 Empty（走 Empty 流程）、全负 → Solid 结束、有正有负 → Face（达 `maxDepth` 直接结束，否则三线性插值 `Distance_liner` vs 直接扫掠体 `Distance_SV` 差 `<K` 则停、否则继续细分）。
- **布尔时写 sweptAttr**：`{IDtool, InsIDlast, InsIDend}` 存入全局 `SweptAttributeArray`；每顶点 `sweptId[8]` 写对应 `ID_swept`（已有 `sweptId[8]`，改为指向该数组）。

验收：五轴直线扫掠体布尔正确（对齐图 4-29）；窄带剔除与无窄带结果逐位一致（剪枝精确）。

> ✅ **已实现（M2.4）**：`OctreeStock` 的布尔/细化改走 VDB 扫掠体距离场——`subtractSweptTool` 每切一刀先 `VdbSweptVolume::build`（式 4-24/4-25 对齐八叉树角顶点），`applyCut`/`refineSdf`/`refineSdfOver` 经新增 `sweptSdfAt(i,p)` 做 O(1) 三线性采样，替代逐角点黄金分割求极值。因 VDB 节点恰落在角顶点格上，角点采样结果与 `sweptToolSdf` 逐位一致；对齐包围盒外返回 +inf（不受该扫掠体切除），规避 VDB 窄带背景值 `wide` 误切深处材料。无 OpenVDB 构建（`CAMX_WITH_OPENVDB=OFF`）自动回退精确 `sweptToolSdf`。全量回归 `test_sim_octree_boolean/sweep/sweep5/subdivide/subdiv_dedup/vdb_sweep` 通过；`--bench` 三轴/五轴性能基线见 `SIM-THESIS-BENCHMARK.md`。

---

### M3 — 静态细分重构 1:1（4.3.2）

改 `static_subdivide.cpp` + `octree_stock.cpp`：

**八叉树路径（4.3.2.1）**
1. 遍历叶子：非 Face 且 `min(|SDF|) > wide` → 跳过（算法 4-4 步2）。
2. Face + 窄带 Empty 叶子 → 建 `Bricks N_brick³`（`N_brick` 即细分粒度，动态低模→静态高模的"高模"）。
3. 微体素采样点 `p = LeafVertexMin + IndexBrick · VoxelSize/N_brick`（式 4-28，`IndexBrick=(nx,ny,nz)`）。
4. 微体素 SDF 以布尔更新式 4-26 `SDF_new = max(−SDF_SV, SDF_old)` 为**唯一符号约定**，对叶子 8 顶点各自 `sweptId[8]` 去重后的扫掠体计算：`SDF_micro = max_i(−SV_SDF(p, SV_i))`（≡ `−min_i SV_SDF`）。论文式 4-27 写作 `min SV_SDF`、算法 4-4 步12 写作 `min(−SDF)`，两者符号与 4-26 互相矛盾，实现以 4-26 为准——**只遍历该叶子 8 顶点 `sweptId[8]` 去重后的扫掠体，不再回放全部 cuts**（修掉 D3/D5 记录的 O(N²)）。
5. 全部微体素 `>0` → 标 Empty 删除；否则挂 `bricks`。递归压缩删除 Empty 叶子（算法 4-4 步15-18）。

> ✅ **八叉树路径已实现**：`OctreeStock::subdivideRec` 现收集叶子 8 顶点 `sweptId` 去重集，经新增私有 `refineSdfOver(p, cutIds)`（仅遍历子集，带同款空间剪枝）计算 `SDF_micro = max(毛坯SDF, max_i(−SV_SDF_i))`，并据 `allOutside` 标 Empty 删除空叶子；`refineSdf`（全量回放，供布尔细化）保留。测试 `test_static_subdivide_dedup.cpp` 验证两把重叠钻孔的并集去重后正确重构（顶/底壁 minDist=0）。

**VDB 路径（4.3.2.2）**：VDB 不支持体素内嵌 Bricks → 另建高精度 `StaticStockGrid`（体素 `StaticVoxelSize`）；对每个微体素转 `StockVoxelIndex`，取 **3×3×3=27 邻域**体素、提取 sweptId 去重，按式 4-26 求 `SDF_new` 写入微体素（StockGrid 用 double、SwpetGrid 用 Vec3i 存 `{IDtool, InsIDlast, InsIDend}`）。

> ✅ **VDB 路径已实现**：`VdbStockModel` 扩展为完整 VDB 工件模型——`initialize(mesh, maxDepth)` 按式 4-24 求体素并留存毛坯网格；新增 `subtractSweptTool(SweptCut, stepSize, slerp)` 布尔（式 4-26 遍历扫掠体活跃体素映射到工件同角顶点，`setValueOn` 同步更新 `StockGrid` double 与 `SweptGrid` `Vec3IGrid{IDtool,InsIDlast,InsIDend}`）；新增 `staticSubdivide(staticVoxelSize)` 构建高精度 `StaticStockGrid`（`meshToLevelSet` 对齐 bounds.min），对毛坯包围盒内每个微体素转 `StockVoxelIndex`、取 27 邻域 swept 属性去重、按式 4-26 重算 `SDF_micro = max(毛坯SDF, max_i(−SV_SDF_i))`（不回放全部 cuts），`reconstructSurface()` 用 `volumeToMesh` 提面。测试 `test_vdb_subdivide.cpp` 验证两把重叠钻孔的并集去重后正确重构（顶/底壁 minDist=0.16、重叠区空洞 ≈√3）。

验收：`staticSubdivide(subdivN)` 在 demo/案例默认启用；动态 0.48mm → 静态 0.16mm（图 4-37/4-38）、1.0→0.2→0.1mm 与 VERICUT 一致（图 4-39）；BDD 0.48→0.2mm 细分 4.5s、→0.1mm 23s（§4.4.1）；单次细分耗时不再随累计 cuts 二次增长。

---

### M4 — 表面重构（2.4）

- **Marching Cubes（2.4.2）** — 服务分层模型（八叉树叶子 + VDB），改 `marching_cubes.cpp`：
  - 256 种顶点内外状态去重 → **15 种基本配置** + 预建查找表（图 2-15）。
  - 三角形顶点用 8 顶点 SDF **线性插值**：`t = |sdf_a| / (|sdf_a|+|sdf_b|)`，`v = a + (b−a)·t`（利用 SDF 梯度信息，比纯符号更逼近理想表面，图 3-19 vs 3-20）。
  - 现有实现核对/补齐插值与查找表。

- **四棱柱（2.4.1）** — TriDexel 专用，新增 `quad_pillar.{h,cpp}`：
  - 相邻 4 条 Dexel 构成一个四棱柱（图 2-14）；对 4 条棱柱深度做布尔运算求交并，取**灰域**选点，去除重叠保证**水密**，与柱壁三角化生成面片。
  - 三向各自重构；**动态阈值剔除**：面片法向与采样方向夹角超阈值（接近垂直/坡度大）→ 丢弃该向生成的面片，靠其余两向互补（论文 3.2.2.4 / 2.4.1，避免垂直边缘扭曲）。

> ✅ **MC 已对齐**：`marching_cubes.cpp` 增补 15 配置展开说明（三角面片数 0/1/2/3/4/5 → 2/16/50/80/76/32 个状态，合计 1+1+3+3+4+3=15 配置）；新增 `marchingCubesLookupTableValid()` 核对 kEdgeTable/kTriTable 自洽（边索引 ∈[0,12) 且 ∈ 该状态被切边掩码、面片数分布吻合），`interpolate` 通用 iso 形式在 iso=0 时与 `t=|sdf_a|/(|sdf_a|+|sdf_b|)` 严格等价。测试 `test_marching_cubes.cpp` 新增查找表自洽核对 + 单个体素插值点核对（边交点恰在 t=1/4）。
>
> ✅ **四棱柱已实现**：`quad_pillar.{h,cpp}` 对单方向 Dexel 网格按 2×2 单元格(四棱柱)逐层配对生成顶/底面 cap 面片(不建侧面,侧面由其余两向互补),`emitQuad` 按几何法向符号自动翻转绕向保证外法向一致;`triDexelQuadPillar` 三向各自重构 + 动态阈值(`|n·axis|<cosThreshold` 丢弃陡峭面片,默认 cos45°)。重建补齐 N 个单元格到包围盒边界(角落锚定射线下最后一个单元不丢失),立方体重构体积精确 =1.0。测试 `test_quad_pillar.cpp` 验证立方体水密(体积 1.0、外法向一致)、球体体积 ≈4π/3、阈值剔除使三角形数显著减少(19224→30)。

验收：TriDexel 茶壶四棱柱重构无垂直边缘扭曲（对齐图 3-9/3-10）；分层 MC 重构平滑、细分后逼近理想表面（图 4-36 黑弧线 vs 红折线）。

---

### M5 — TriDexel GPU 路线（4.2）

**M5.1 OpenGL 实例化渲染采样（4.2.1）** — 新增 `tri_dexel_sweep.{h,cpp}` + `gpu/`

- 离散次数 `N = (max{(sxmax−sxmin),(symax−symin),(szmax−szmin)} / UnitLength) · k`（式 4-2，k>1 可调）；位姿集 `CurrPostureSet` 按 LERP（式 4-1，`(N−n)/N` 与 `n/N` 权重）。
- SSBO 传 `ModelMatrixSet`；顶点着色器 `WorldVertex = ModelMatrixSet[InstanceID] · CutterVertex`（式 4-3）；屏幕空间变换对齐 Dexel 网格中心（式 4-5，`ViewVertex.x/y/z = 2·(…) / (sxmax−sxmin) − 1`），并做 **XYZ 分量置换**使采样轴对齐深度方向。
- 深度测试取 **min**（`FragementVertex.z` 最小通过，图 4-6）；取 **max** 时顶点着色器末段 z 取反、片元着色器再取反还原。
- 写入 `GL_RG32F` DepthTexture；回传 CPU。
- **FBO 池**（图 4-7/4-8）：`FBO_Pointers[M][N]` 空指针二维数组，按 `P=⌈W/100⌉·100`、`Q=⌈H/100⌉·100` 梯度**延迟初始化 + 复用**，避免频繁创建销毁。

**M5.2 回转母线参数解析矫正（4.2.2）** — 新增 `generatrix_correct.{h,cpp}`

- 顶点 VBO 带 `Segment_ID`（母线段索引）；SSBO `ToolSegmentData` + `ToolOffset`（多刀时按 ToolIndex 偏移）；片元着色器按 `Segment_ID + Instance_ID` 取线段参数。
- 逆变换射线到刀具局部坐标系：`pixelStart = inverse(ModelMatrixSet[InstanceID])·WorldVertex`、`pixelEnd = inverse(…)·(WorldVertex+PixelDir)`（式 4-6/4-7）。
- 直线段：一元二次 `a·t²+b·t+c=0`（式 4-8~4-11，k/m 由相似三角形给出）→ t → `BottomDepth=WorldVertex.z−InterSectorLength`、`TopDepth=WorldVertex.z+InterSectorLength`（式 4-12）。
- 圆弧段：一元四次方程（式 4-13~4-16）用 Ferrari 精度差 → **黄金分割**在 θ∈[θ1,θ2] 迭代，以 `LengthPS`（交点距 pixelStart）最大为条件逼近理想交点（图 4-17，对齐论文结论）。

**M5.3 Dexel 一维布尔（4.2.1.4）** — 新增 `dexel_boolean.{h,cpp}`

- 扫掠体在采样方向交 `(Hbot, Htop)` 与 Dexel 链表节点 `(start,end)` 做一维差运算（图 4-9 五类情况）；节点被完全删除则链前后节点、部分删除则截断、必要时插入新节点（利用链表 O(1) 增删）。

> ✅ **M5.1 已实现**：`tri_dexel_sweep.{h,cpp}` 提供 CPU 端几何/数据准备 —— `Mat4`（列主序 + 刚体精确求逆）、`discretizeCount`（式 4-2，`⌈(maxExtent/UnitLength)·k⌉`）、`discretizePostures`（式 4-1 LERP）、`buildModelMatrixSet`（式 4-3）、`toolLocalBounds`/`computeSweptBox`（8 粗采样估 N + 全位姿集精确扫掠盒）、`sweepGridRange`（式 4-4）、`screenTransform`（式 4-5）、`FboPool`（图 4-7/4-8，`⌈W/g⌉·g` 梯度延迟初始化 + 复用）、`SweptDepth` 结果类型、`prepareSweepSample` 公共准备；`sampleSweptDepthCpu` 为等价于 GPU 实例化渲染 + 深度测试的**未矫正面片深度**参考采样（无 GL 环境可测）。`gpu/sweep_shaders.h` 内嵌 GLSL（顶点 min/max + 片元写 `GL_RG32F`，含 XYZ 分量置换 `uSwap`）。
>
> ✅ **M5.2 已实现**：`generatrix_correct.{h,cpp}` 提供回转母线解析求交 —— `intersectLineRevolute`（圆盘/圆柱/圆台，式 4-8~4-11 的一元二次 + 水平/竖直退化分支）、`intersectArcRevolute`（球面特例用二次、一般圆环用采样+二分求 `g(t)=0`，替代数值不稳的一元四次式 4-16，等价黄金分割思想 + 圆弧扫掠角过滤）、`intersectToolAnalytic`（遍历母线线段取最近/最远命中，去重）、`sampleSweptDepthAnalytic`（算法 4-2 的 CPU 端：逆矩阵变换射线到刀具局部系 → 解析求交 → 理想深度）。
>
> ✅ **M5.3 已实现**：`dexel_boolean.{h,cpp}` 提供 `dexelSubtractSegments`（区间级五类情况）与 `dexelArraySubtract`（DexelArray 单射线就地链表重建：复用节点重写 start/end/next、分裂时追加新节点，O(节点数) 增删）。

验收：球头刀三轴/五轴 TriDexel 仿真，矫正后平均每节点深度误差 `(V_ideal−V_new)/N ≈ 0.00019mm`（未矫正 `(V_ideal−V_old)/N ≈ 0.00219mm`，精度提升 11×，表 4-1）；FBO 池复用无泄漏。

---

### M6 — 论文案例对标与性能（ch5）

- **三轴**：130×70×30 长方体，Φ6 平底刀（FL 15），NC 235351 行（直线+圆弧）。八叉树细分前 0.8mm、细分后 0.13mm。
- **五轴**：116×102×46 STL 毛坯，Φ6 球头刀（FL 10），NC 19853 行（五轴直线）。八叉树 0.45→0.11mm。
- **性能基线**（对齐表 5-1/5-2）：八叉树单步布尔 ~1.43/1.67ms，单步表面生成 ~14/34ms；每 100 步一次重构。
- **对比**：轮廓/拓扑与 VERICUT 一致；8 探针 SDF 逐位回归。
- 输出 `docs/SIM-THESIS-BENCHMARK.md`。

> ✅ **M6 已实现**：`tests/sim/bench_thesis.cpp`（ctest `sim.thesis_case`，quick 默认 + `--bench` 全分辨率）在论文静态细分分辨率下跑通两案例 —— maxDepth=8 → 三轴粗体素 0.508mm（比论文 0.8mm 更细、更保守）/ 五轴 0.453mm（=论文 0.45mm），nBrick=4 静态细分 → 0.127/0.113mm（对齐论文 0.13/0.11mm）；每 100 步一次重构；逐段驱动 `OctreeStock` 单独计时（初始化/布尔/粗表面/静态细分/细表面）。每案例 8 探针 SDF 三重校验：符号正确 + 静态细分前后逐位一致（`staticSubdivide` 只精化表面网格、不重写叶子 `sdf[]`）+ 全精度 golden 基线。基准与对标分析见 `docs/SIM-THESIS-BENCHMARK.md`。

---

## 4. 顺序与依赖

```
M1(数据模型 1:1) ──► M2(分层扫掠体) ──► M3(静态细分) ──► M4(表面重构) ──► M6(案例对标)
     │                                                        ▲
     └──────────► M5(TriDexel GPU 路线) ──────────────────────┘
```

- M1 是地基；M1.2/M2 需 `GpuBackend`（compute 路径）。
- M2/M3 是分层路线核心（论文"主研究内容"）；M4 的 MC 服务于分层，四棱柱服务于 M5。
- M5 依赖 M1.1（TriDexel）、M1.4（刀具表面网格）、M4（四棱柱）。

---

## 5. 测试与验收策略

- **单元**：Dexel 求交/排序去重、八叉树误差 K 合并、工具 SDF（直线/圆弧段、射线法定符号）、SV_SDF 迭代极值、VDB 扫掠体窄带剪枝精确性、静态细分 sweptId 精算（不回放全部 cuts）、MC 插值、四棱柱阈值、回转母线矫正（直线二次/圆弧黄金分割）。
- **回归**：现有 12 个单测保持全绿（分层路线重构后应兼容或更新断言）。
- **对标**：M6 论文三轴/五轴案例，轮廓 + 性能 + VERICUT 对比。

---

## 6. 明确记录的"偏离/澄清"（不再默默偏离）

1. **刀轴插值**：论文式 3-20/4-23 用 LERP；当前 D1 用了 SLERP。**默认改回 LERP**，SLERP 保留为 `SimOptions::slerpDirections`（默认关）。
2. **SV_SDF 求极值**：论文"梯度下降/黄金分割"；实现用"粗扫描 + 黄金分割/抛物线细化"（因 Tool_SDF(t) 非严格单峰，纯黄金分割易落局部）。
3. **G 代码解析器位置**：论文在系统层；CAMX 因 CLData 为中心 IR，解析器落 `Cam/Post`，Sim 只消费 `Instruction`。
4. **OpenGL 上下文**：论文用 Qt 的 OpenGL；CAMX 用 WGL 无头上下文 + GLAD，保持 Sim Qt-free。
5. **静态细分微体素 SDF 符号**：式 4-26 `SDF_new = max(−SDF_SV, SDF_old)` 是唯一明确约定；式 4-27（`min SV_SDF`）与算法 4-4 步12（`min(−SDF)`）符号互相矛盾。实现取 `SDF_micro = max_i(−SV_SDF)`（≡ `−min_i SV_SDF`），详见 M3 步骤 4。
6. **论文笔误按语义修正（不照抄）**：式 3-6 缺括号（应为 `(xn(x1−px)+yn(y1−py))/zn + z1`）；式 3-19 圆弧采样 Y 分量圆心应取 `center_height`、角度应取 `StartAng+t·α`（原文误写 `center_rad`/`EndAng`）。"1:1 复刻"指复刻算法语义，不复制排版笔误。
7. **圆角锥度刀底平面半径 r_b 按 ISO 几何反解（偏离论文文字）**：论文正文写 `L1_rad_end = D/2`、`A1_center_rad = R`，仅在球头刀（`2R=D`）时自洽；对锥度刀（A≠0）二者矛盾且不保证刃部顶端（FL 处）半径恰为 `D/2`。实现改由「锥面顶端半径 = D/2」反解底平面半径：`r_b = D/2 − R·cosA − (FL − R(1−sinA))·tanA`（`r_b<0` 时退化为 0，即球头/圆角刀尖点）；圆角顶端半径 `r_c = r_b + R·cosA`、顶端高度 `h_c = R(1−sinA)`（式 3-15/3-16 保留）。A=0 时退化为论文原式 `r_b = D/2 − R`。
8. **VDB 扫掠体采样点 = 八叉树角顶点（澄清式 4-25 的 −0.5）**：OpenVDB `BoxSampler` 的三线性插值以**节点（整数索引）**为采样点（`floor(coord)` 起取 8 邻居），非「体素中心」。故网格变换使节点 `i` 落在 `Stock.min + (VoxelCountMin+i)·voxelSize`（角顶点），而非 cell 边界；式 4-25 的 `SVbox.min = Stock.min + (VoxelCountMin−0.5)·voxelSize` 是 cell 边界盒（用于裁剪/包围盒），节点原点另有 `nodeMin = Stock.min + VoxelCountMin·voxelSize`。二者相差半体素，若把 SDF 算在 `(i+0.5)` 却存到节点 `i`，采样整体偏移半体素。
9. **VDB 扫掠体暂用「SVboundBox 密集填充」替代窄带跳步（图 4-28，性能优化后置）**：`SVboundBox` 仅包住单条切削段的刀具扫掠体（体积小），当前对盒内每个节点都算 `SV_SDF` 存 `DoubleGrid`（内负外正，深层内部自然为负），无需 `sdfInteriorMask` 洪泛。论文图 4-28 的「`|sdf|>wide` 沿扫描轴跳步」是稀疏窄带优化，后续以洪泛内域 + 稀疏窄带补齐；语义等价（同一零等值面/符号），仅速度差异。
10. **SweptAttributeArray 与 cuts_ 平行存储（M2.4）**：论文 `SweptAttributeArray` 只存 `{IDtool, InsIDlast, InsIDend}` 三索引，解析后的刀具/位姿数据在 `InstructionArray`/刀具数据模块，叶节点仅存 `ID_Swept`。CAMX 的 `SweptCut`(即 `cuts_`) 已自包含解析结果 `{tool, from, to}`（等价 InstructionArray），故新增平行的 `sweptAttributes_` 存三索引，`sweptId[i]` 指向该数组（与 `cuts_` 同下标）。`SweptCut` 额外携带三索引以穿越 `buildCutPath → simulate → subtractSweptTool` 交接；`IDtool` 取刀具在 `tools` 向量中的索引，`InsIDlast/InsIDend` 取 `program` 中提供起/终位姿的指令下标（圆弧各离散段共用同一 `InsIDend`）。布尔重细分（`refineCorners`）按 `argmax(−SDF_SV)` 记录改写该顶点的扫掠体索引，使 `sweptId` 在再细分路径下仍有效。
