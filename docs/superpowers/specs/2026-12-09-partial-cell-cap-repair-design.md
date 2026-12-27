# 部分单元 cap 补全与可信闭合 —— 设计文档（Approach A）

日期：2026-12-09
状态：待评审
依据：`docs/superpowers/specs/2026-12-08-tri-dexel-four-prism-reconstruction-design.md`
的 §6.2.2（自适应子单元）、§6.7（材料场/归属裁剪）、§6.8（闭合）规则；
`docs/基于 Tri-Dexel 四棱柱法的工件表面重建技术方案.md` 的 §4.4/§5.4/§9。
定位：在现有「每格四角匹配 + cap」管线上增量修复，不替换为完整四棱柱管线。

## 1. 意图与原因

现象：圆弧边（圆柱孔/环形槽）处，一个 cell 的四个角中只有 2~3 个角在同一个深度簇
里有区间端点。现有 `emitCellCap`（`src/Sim/Surface/dexel_surface_reconstructor.cpp:83`）
要求四角齐全才发 quad，于是整格被丢弃，孔底面与孔壁的三角面片断链、留下孔洞。

目标：修复后的网格要作为可信几何使用（导出、检测、再参与布尔），因此：

- 缺失的面必须由 Dexel 端点数据推导，不能靠 CGAL `triangulate_hole` 之类的
  「沿开放边界环生成猜测面」来闭合；
- 修复只允许做：按占用模式生成部分 cap、拆分已有面、插入已有边上的顶点、容差内
  焊接顶点、删除内部/重复/退化面；
- CGAL 只用于不产生新几何的修复/验证（精确 stitch、闭合/流形/自交校验），不作为
  面的生成器。

## 2. 目标 / 非目标 / 反目标

### 2.1 目标

1. 所有方向的顶/底 cap 在四角占用不完整时，按 4-bit 占用掩码生成占用多边形，
   不再整格丢弃。
2. 三向合并后：材料场只读分类删除内部面/伪面；近共面归属裁剪消除双覆盖；
   容差焊接 + T 型接点/交线拆分把跨方向缝隙闭合。
3. **可信几何路径**（全模型 `reconstruct(model)` / 导出）的验收夹具（`flat circle
   0.5 mm`、立方体、双板、圆柱/带孔圆柱、现有切削 demo）：开放边 = 0、非流形边 = 0；
   若某夹具在容差内无法达到 0，停止并报告实测数字与位置，不得用补面降低阈值。
4. 动态显示继续走 Chunk 局部重建：本轮只做部分 cap 补全 + 现有重叠解析，**不保证
   单 Chunk 网格水密**（裁剪边界天然开放）；材料场/归属裁剪/闭合只在全模型/导出
   路径执行，不逐段运行。Chunk 接口不变。
5. CGAL 6.1.3（`src/3rdparty/CGAL_6.1.3`）用于：
   - 合并网格的精确 `stitch_borders`（chunk 接缝）；
   - `is_closed` / `is_valid_polygon_mesh` / 自交检查等独立校验；
   - 可选 `corefine`/`autorefine` 处理交叉面片。
   明确不调用 `triangulate_hole` / `triangulate_refine_and_fair_hole`。
6. 性能：单 Chunk 重建时间不劣于现有实现 1.5 倍（`bench_chunk_size` 对照）。

### 2.2 非目标

- 不实现完整 `PrismBuilder` / `PrismBoolean` / 灰域提取；不重写 Chunk、GPU、GUI。
- 不追求与解析圆柱面严格一致；精度受 Dexel 离散化限制。
- 不引入 Marching Cubes、全局平滑或体素化主路径。
- 不承诺任意五轴极端案例水密；无法闭合时报告，不补面。
- 不要求每段切削后刷新的单 Chunk 网格水密；可信闭合只在全模型/导出路径执行。
- 不修改 `.ccpj`、CLData、App 层接口。

### 2.3 反目标（即使「能显示」也算失败）

- 用 `triangulate_hole`、中心扇形、任意插值面把洞糊上。
- 只让 `openEdges` 计数变好，却留下双层面或把内部面交给渲染器遮挡。
- 表面 Mesh 反向修改 Tri-Dexel 材料状态。
- 在 Chunk 裁剪边界上做闭合，制造人工隔墙。

## 3. 约束

- `src/Sim` 核心保持 Qt-free / OCCT-free；CGAL 只出现在单独的编译单元与可选目标中，
  由 `CAMX_WITH_CGAL` 控制（默认 ON：目录存在且能找到 Boost 头文件）。
- CGAL 的 Polygon Mesh Processing 包是 **GPL-3**；用户已确认 CAMX 为开源/GPL
  兼容，CGAL 默认加入发布构建。构建选项仍保留 `CAMX_WITH_CGAL` 以便移植/降级，
  但验收在 ON/OFF 两种配置下都必须通过。
- Boost：`CAMX_BOOST_INCLUDE_DIR` 指向 Boost 头文件（默认尝试
  `E:/ProjectSpace/boundederrorsimulation/ThirdPart/boost_1_89_0`）。
- C++17、MSVC 2022、`#include "Sim/..."`；几何计算使用 double。
- 公共入口保持不变：
  `DexelSurfaceReconstructor::reconstruct(...)`、`reconstructAxis(...)`、
  `ChunkMeshBuilder::build(...)`。

## 4. 候选方案与选择

- **方案 A（选中）：增量部分 cap + 材料场 + 归属裁剪 + 容差闭合；CGAL 验证/精确 stitch。**
  改动集中在 Surface 模块；复用现有三向互补和 Chunk 流程；可逐阶段验收。
- **方案 B：按 2026-12-08 spec 全量替换四棱柱管线。** 更彻底，但工期最大；若 A 的
  闭合阶段证明跨方向缝隙无法稳定闭合，再升级到 B 的闭合模块。
- **方案 C：CGAL `triangulate_hole` 直接补洞。** 排除：生成猜测面，与可信几何和
  用户此前明确否决的补面同类。
- **方案 D：CGAL 把 Dexel 区间当盒子求并。** 排除：结果块状、面数巨大、每段更新
  无法交互。

## 5. 技术设计

### 5.1 部分单元 cap（`emitCellCap` 改造）

对每个方向、每个 cell、顶（`useEnd`）与底（`useBegin`）分别处理：

1. 收集四角在该侧的全部区间端点，按现有 `matchEps` 聚类（保持多区间行为）。
2. 对每个簇计算 support mask：
   `mask = has[0] | has[1]<<1 | has[2]<<2 | has[3]<<3`，
   角序 `0=(i,j) 1=(i+1,j) 2=(i,j+1) 3=(i+1,j+1)`。
   这里 `has[c]` 表示「该角在当前簇深度上有一个**区间端点**」，不是「该深度处有
   材料」：cap 只存在于射线材料边界处；某角区间横跨该深度但没有端点时，该 cap
   在该角上是内部面，必须排除。深度 slab 的材料占用只用于将来的 SubCellBoundary
   竖壁，不用于本节的 cap 掩码。
   **台阶阻断（rim 正确性的前提）**：非占用角若为空射线，或它在本侧的最近端点与
   簇深度的差 > `0.5 × cell`，记为 blocked。blocked 角不插入中点，cap 边界退到
   占用角/cell 边缘，避免上/下平面越过台阶伸进孔里或伸到材料内部。只有连续曲面
   （非占用角有材料且端点接近簇深度）才插中点。
3. `mask == 0b1111` → 现有 quad（固定对角线 `(0,1,3)+(0,3,2)`）。
   `mask == 0` → 跳过。
   其它 14 种 → 在 cell 的 (u,v) 正方形内构造**占用多边形**：
   - 单角（1/2/4/8）：角点 + 两条混合边中点 → 三角形；
   - 相邻双角（3/5/10/12）：两角点 + 两条对边中点 → 半格矩形；
   - 三角（7/11/13/14）：完整正方形去掉空气角的小三角形 → 五边形；
   - 对角双角（6/9）：`Connected` → 六边形（cell 去掉两个空气角三角形，面积
     3/4，记 `saddleAmbiguous`）。例如 mask 9（占用角 0、3）的顶点依次为
     `c0 → mid(e01) → mid(e13) → c3 → mid(e32) → mid(e20)`；该区域包含 cell
     中心，但中心**不是**多边形顶点。`Separated` → 两个三角形（各 1/8）。
     默认 Connected。
4. 顶点深度：
   - 占用角：该角在当前簇内的区间端点深度；
   - 占用-空气边中点：该占用角的深度（不向空气插值）；
   - cap 多边形不产生占用-占用边中点（两角都占用时直接连角点）；占用-占用中点
     平均规则留给将来的 SubCellBoundary 竖壁；
   - 六边形没有中心顶点。
5. 多边形按 Newell 法向定向到 desired normal（顶 = `+dir`，底 = `-dir`）；凸多边形
   用扇形三角化；退化三角形丢弃；整多边形法向可靠性不达标时整块剔除（沿用
   `|n·d| >= faceReliabilityCosThreshold`）。
6. V1 **不生成**部分单元的局部竖壁：竖直面继续由其它方向 cap 提供（竖直壁在采样
   方向上的 `|n·d|≈0`，本就会被可靠性筛选删除）。若实测显示部分单元处仍缺壁，
   再按 spec §6.2.2 追加 `SubCellBoundary` 竖壁（需同时接入材料场/归属裁剪）。

新增配置：

```cpp
bool partialCellCaps = true;
enum class SubCellSaddleMode { Connected, Separated };
SubCellSaddleMode subCellSaddleMode = SubCellSaddleMode::Connected;
```

### 5.2 材料场分类（只读）

新增 `Sim/Surface/material_field_classifier.{h,cpp}`：

```cpp
enum class MaterialVote { Material, Air, Unknown };
MaterialVote materialVoteAt(const TriDexelModel&, const Vec3& p, double tol);
enum class FaceClass { Internal, Boundary, Spurious };
FaceClass classifyFace(const TriDexelModel&, const Vec3& centroid,
                       const Vec3& unitNormal, double sampleEps, double tol);
```

- `materialVoteAt`：对每个方向，把点投影到 (u,v)，取**周围 4 条射线**（不是最近
  一条）；4 条射线的材料区间在深度上都覆盖该点 → Material；都不覆盖 → Air；
  混合 → Unknown。三个方向中任一方向为 Unknown → 整体 Unknown。
  取 4 条射线而不是最近射线，避免曲面外侧半格内的「伪材料围裙」。
- `classifyFace`：在 `centroid ± sampleEps·n` 采样。两侧都 Material → Internal；
  两侧都 Air → Spurious；其它（含 Unknown）→ Boundary。
  **保守策略**：只有三个方向一致时才删除面；Unknown 一律保留，交归属裁剪处理。
- 合并阶段只删除 Internal/Spurious；不修改 Tri-Dexel。
- `sampleEps = max(vertexWeldEpsilon, materialSampleEpsilonCells * max(du,dv))`，
  默认 `materialSampleEpsilonCells = 0.02`。

### 5.3 近共面归属裁剪

扩展 `prism_overlap_resolver`，新增：

```cpp
OverlapResolveResult resolveNearCoplanarOverlaps(
    const std::vector<PrismTriangle>& facesInPriorityOrder,
    double normalAngleCos, double planeDistance, double areaEps);
```

- 输入按 reliability 降序（`|n·d|`；部分单元 cap 与普通 cap 同规则），先处理者
  拥有重叠区域。
- 判据：法向夹角 ≤ `duplicateNormalAngleDeg`（默认 20°）且平面距离 ≤
  `duplicatePlaneDistanceCells × cell`（默认 0.5）。
- 把较早面（owner）投影到**当前候选面自己的平面**内做 2D 凸多边形差集；剩余片段
  仍留在候选面平面内，只裁剪、不搬移。切口与 owner 的亚单元错位由 §5.4 闭合处理；
  这样不会把候选面整体拉到 owner 平面上，也不会破坏它与同向邻居的连接。
- 可信路径用它替换现有 `resolvePrismOverlaps` 调用；旧函数签名与行为保留（供旧
  回归）。输入顺序：reliability 降序，同 reliability 按 X→Y→Z 固定顺序。

### 5.4 容差闭合（只拆分/焊接，不造面）

新增 `Sim/Surface/surface_closure.{h,cpp}`：

1. **顶点焊接**（只用于全模型可信路径）：对开放边顶点做空间哈希，只有同时满足
   以下条件才并查集合并：
   - 两侧面来自不同采样方向，或同方向相邻墙 cap 的同一条 rim/侧缝（允许同方向
     焊接，否则墙 cap 的侧缝永远闭合不了）；
   - 距离 ≤ `crossAxisWeldTolerance = crossAxisWeldToleranceCells × max(du,dv)`
     （默认 0.5 cell；0.5 mm 平底刀铣圆验收显式用 1.0 cell，见 §6.2）；
   - 两侧相邻面的法向**不相反**（`n1·n2 > -0.3`）：真实窄槽/薄壁的两壁法向相反，
     不能焊死；
   - **rim 配对**：水平 cap（|n_z| > 0.9）与竖直壁（|n_z| < 0.2）只允许在**同一 z**
     上配对：上平面（z=top）只接壁的上圆，下平面（z=floor）只接壁的下圆；禁止
     上↔下。z 容差 = `max(intervalMergeEpsilon, vertexWeldEpsilon)`；
   - 试合并后不得产生新的非流形边；若会产生，撤销该对合并。
   合并位置取 reliability 较高方向的顶点（同优先级取平均）。
2. **T 型接点**：若开放顶点落在另一条开放边内部、距离 ≤ 容差，且满足上面的
   rim 配对（水平 cap 只能插入同 z 的壁圆边），拆分该边所属三角形。
3. **交线拆分**：AABB + 平面快速拒绝；Möller 三角形-三角形求交；交线段端点插入
   两侧三角形并重三角化（面积守恒）。
4. **非流形边**：若焊接/拆分后出现 >2 面共享的边：
   - 若能按法向一致性把入射面分成两组（组内法向夹角 ≤ 30°，组间 > 60°），复制
     边顶点把两组拆成两个边界（拓扑分离，不删面）；
   - 若是完全重复面或材料场判定的 Internal/Spurious 面，按 §5.2/§5.3 删除；
   - 否则保留并写入 warning，不删除真实面。
5. 迭代 ≤ `closureIterations`（默认 3）；每轮后重新统计开放边/非流形边。
6. 仍有开放环 → 写入 warning（顶点坐标、所属方向、环长度），**不补面**。
7. 本轮不在 Chunk 路径执行闭合；单 Chunk 输出允许在裁剪边界开放。
8. 全模型/导出路径：直接对完整 `TriDexelModel` 调 `reconstruct(model)`（无 clip），
   不消费 `ChunkMesh`（后者是 float32、逐三角形复制、丢失方向/reliability 来源）。
   若必须从已合并的 Chunk 网格出发，先做 CGAL 精确 `stitch_borders`（只合并坐标
   完全一致的 chunk 接缝），再执行上述闭合。

### 5.5 CGAL 集成

新增独立编译单元 `Sim/Surface/cgal_mesh_repair.{h,cpp}`（`CAMX_WITH_CGAL` 时编译）：

```cpp
struct CgalValidation { bool closed; bool valid; std::size_t selfIntersections; };
CgalValidation validateWithCgal(const SurfaceMesh&);
bool stitchExactBorders(SurfaceMesh&);   // 只合并坐标完全一致的边界半edge
```

- 用 `CGAL::Surface_mesh<CGAL::Epick::Point_3>` 由 `SurfaceMesh` 构建；用
  `CGAL::Polygon_mesh_processing::stitch_borders` 合并精确重合的边界；
  `is_closed` / `is_valid_polygon_mesh` / 自交检查做独立校验。
- `stitch_borders` 只处理坐标相等的边界顶点，不能闭合真实缝隙；真实缝隙由 §5.4
  的容差焊接处理。这是有意为之：不给 CGAL 机会生成面。
- 若 `CAMX_WITH_CGAL=OFF`，精确 stitch 由自研的坐标相等焊接实现，闭合与
  `validateMesh` 不受影响；CGAL 只是独立交叉校验。验收必须在两种配置下都通过。

### 5.6 集成点与配置

修改：

- `src/Sim/Surface/dexel_surface_reconstructor.h/.cpp`：`emitCellCap` 改造；增加
  配置字段；全模型 `reconstruct(model)` 路径接入材料场/归属裁剪/闭合。
- `src/Sim/Chunk/chunk_mesh_builder.cpp`：只走部分 cap + 现有重叠解析，**不做**
  材料场/闭合，保持每段刷新性能。若将来需要显示网格本身水密，再增加按需的全模型
  重建/导出路径，而不是逐 Chunk 闭合。
- `src/Sim/Surface/prism_overlap_resolver.{h,cpp}`：新增近共面裁剪。
- `src/Sim/CMakeLists.txt`：新增文件；`CAMX_WITH_CGAL` 时加入 CGAL TU。
- 根 `CMakeLists.txt`：`CAMX_WITH_CGAL` 选项、`find_package(CGAL CONFIG)`、Boost
  include、GPL 注释。

新增配置字段（`SurfaceReconstructionConfig`）：

```cpp
bool partialCellCaps = true;
SubCellSaddleMode subCellSaddleMode = Connected;
bool materialFieldClassify = true;
double materialSampleEpsilonCells = 0.02;
bool ownershipClip = true;
double duplicateNormalAngleDeg = 20.0;
double duplicatePlaneDistanceCells = 0.5;
bool closeSeams = true;
double crossAxisWeldToleranceCells = 0.5;
int closureIterations = 3;
```

## 6. 测试与验收

### 6.1 单元测试

| 测试 | 覆盖 |
|---|---|
| `test_partial_cell_caps.cpp` | 16 种掩码的占用多边形面积/顶点深度/法向；相邻 cell 平铺无缝；多区间；鞍点 Connected/Separated |
| `test_material_field.cpp` | 4 射线投票 + 三方向一致；Internal/Boundary/Spurious/Unknown；只读性；退化输入 |
| `test_ownership_clip.cpp` | 近共面完全覆盖/部分覆盖；法向超阈值保留；非共面保留 |
| `test_surface_closure.cpp` | T 型接点；交叉面片；真实缝隙（>容差）不补面且报 warning；幂等 |

### 6.2 集成测试

- `test_flat_circle_demo.cpp` 增加可信路径检查：对全模型 `reconstruct(model)` 的
  网格 `openEdges == 0 && nonManifoldEdges == 0`（0.5 mm 网格）；验收显式配置
  `crossAxisWeldToleranceCells = 1.0`（0.5 mm 网格 = 0.5 mm 焊接容差），默认
  0.5 cell 保持保守。单 Chunk 显示网格不做水密断言。CGAL 校验仍报告
  self-intersections warning：闭合/流形已满足，但重叠方向面仍有自交，暂不纳入
  open/nonManifold 验收。
- `test_surface_reconstruction.cpp`：轴对齐夹具保持精确断言；球/圆柱的全 cell cap
  顶点保持 `1e-9`；部分 cap 产生的边缘中点/saddle 顶点放宽到 cell 级误差界
  `0.5 * max(du,dv) * slope + 1e-9`（用户在方案选择时已接受子单元内的确定性中点
  近似）。
- 新增带孔圆柱/环形槽夹具的水密断言（若无法 0，按 §2.1.3 报告）。
- 现有切削 demo、Chunk、扫掠、布尔测试全部通过。
- GUI：运行「平底刀铣圆」，目视确认圆弧处无孔洞、无翻边、无 z-fighting；截图保存
  到 `build/`（不提交）。

### 6.3 性能

`bench_chunk_size` 对照现有基线，单 Chunk 重建 ≤ 1.5×；闭合只对开放环附近做
局部空间哈希，不退化为全网格 O(n²)。

## 7. 风险与应对

| 风险 | 影响 | 应对 |
|---|---|---|
| 部分 cap 多边形非平面/自交 | 三角化失败或翻面 | Newell 法向 + 凸多边形断言；失败计数并报告，不猜 |
| 跨方向缝隙 > 焊接容差 | 开放边不为 0 | 报告坐标/长度；可调 `crossAxisWeldToleranceCells`；仍不行则升级 B 的闭合模块 |
| 材料场在薄壁/曲面外侧误判 | 删掉真实面 | 4 射线投票 + 三方向一致才删；Unknown 保留；薄壁歧义计数入 warning |
| 容差焊接把真实窄槽焊死 | 人工墙 | 只焊跨方向、法向不相反、试合并不产生非流形；加窄槽回归夹具 |
| Chunk 显示网格有开放边 | 被误当缺陷 | 明确可信闭合只走全模型；Chunk 不做水密断言 |
| CGAL 编译时间/二进制膨胀 | 构建变慢 | 独立 TU；`CAMX_WITH_CGAL=OFF` 可完全关闭 |
| CGAL PMP GPL-3 | 闭源分发受限 | 用户已确认开源/GPL 兼容，CGAL 默认开启；README 标注 GPL-3 |

## 8. 留给实施者的决定

- 占用多边形顶点顺序与固定对角线细节；鞍点 Separated 模式的默认值（默认关闭）。
- 空间哈希桶尺寸、焊接优先级 tie-break、警告字符串格式与上限。
- 材料场 4 射线投票的边界处理（点正好落在网格线上时）与薄壁容差细节。
- 是否在 V1 就加入部分单元局部竖壁（当前计划先不加，用实测决定）。
- CGAL 目标的具体组织（并入 `camx_sim` 还是独立 `camx_cgal_repair`）。
- GPL 已确认：CAMX 开源/GPL 兼容；CGAL 默认开启，`CAMX_WITH_CGAL` 保留作移植/
  降级开关。
