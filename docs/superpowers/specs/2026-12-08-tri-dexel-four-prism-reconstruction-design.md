# Tri-Dexel 四棱柱法表面重建 —— 设计文档

日期：2026-12-08  
状态：待评审（已按评审意见修订：自适应子单元 + 严格水密闭合）  
依据：`docs/基于 Tri-Dexel 四棱柱法的工件表面重建技术方案.md`（v2.0）  
替代：`SurfaceReconstructionConfig::stitchRimCracks` 及其全部补丁式后处理

## 1. 意图与原因

现有 `DexelSurfaceReconstructor` 只从每个采样方向生成「顶/底 cap 面片」，再用
`stitchRimCracks` 做一整套事后修补（剔除冲突斜坡、Rim 顶点焊接、条带缝合、T 型接点
拆分、小孔扇形填充）。这套方法能通过现有回归测试，但存在结构性缺陷：

- 没有显式四棱柱、没有棱柱交并关系，内部面/外露面靠 cap 生成规则间接保证；
- 侧壁由横向轴的 cap 近似，切削 Rim 的裂缝靠后处理猜测性补面掩盖；
- 多区间只按端点深度聚类，缺少「同一材料层」的显式对应；
- 不符合文档 §15 的多条硬约束（不得猜测补面、不得只处理首区间、不得把三向网格
  无条件 Append 等）。

本次改进**抛弃 cap + stitch 方法**，按文档 v2.0 重建为四棱柱管线。目标不是再补几个
特例，而是把表面重建的核心换成文档定义的几何流程，使内部面剔除、外露面提取、多区间
匹配、方向互补和网格校验都由显式规则完成，后处理只保留拓扑焊接，不再生成猜测面。

## 2. 目标 / 非目标 / 反目标

### 2.1 目标

1. 按文档实现：`PrismBuilder`、`PrismBoolean`、`GrayRegionExtractor`、
   `PrismFaceExtractor`、`TriangleBuilder`、`DirectionalSurfaceBuilder`、
   `TriDexelSurfaceMerger`、`SurfaceMeshValidator`。
2. 每个采样方向由相邻四条 Dexel 射线的**材料区间对应关系**构造四棱柱；多区间按深度
   重叠匹配，不按区间下标，且不得把不同材料层连成一个棱柱。
3. **四棱柱不是 cell 的唯一重建单元**。四角占用完整时使用四棱柱；四角占用不完整时，
   由 4-bit 材料占用模式先在 cell 内构造二维子单元占用多边形（自适应子单元），再沿
   深度构造局部边界。不得因四角不全直接丢弃 cell。
4. 显式判断候选面的 Internal / External / Partial：内部面删除，外露面保留，部分覆盖
   按深度区间/占用多边形裁剪。
5. 由外露面边界提取灰域候选顶点并焊接；三角形法向由材料侧显式定向。
6. XYZ 三方向按可靠性/材料场分类后合并：内部面剔除、近共面重复面裁剪、顶点焊接、
   法向统一。
7. 保持 Chunk 局部重建、GPU 扫掠、GUI 显示接口不变；不得每次切削重建整个工件。
8. 最终网格通过 `validateMesh`：轴对齐实体（立方体/长方体/双板）水密且体积精确；
   圆柱、球、圆锥满足顶点落曲面与外法向；**所有切削验收夹具开放边 = 0、非流形边
   = 0**（五轴 S 件同样是硬性 0，不允许用猜测补面达成）。

### 2.2 非目标

- 不修改 GPU 扫掠体采样、回转母线深度修正、Tri-Dexel 区间布尔差（文档 Phase F 已完成）。
- 不实现刀具解析曲面与三角网格的精确求交；Rim 顶点仍来自 Dexel 端点。
- 不引入 Marching Cubes、全局平滑或体素化主路径。
- 不承诺任意未列入验收的复杂五轴案例严格水密；验收夹具（§9.2）必须闭合，其它真实
  案例若残留开放边只能报告，不能猜测补面。
- 不重写 Chunk 缓存、异步构建、版本号或 GPU 上传。
- 不改变 `.ccpj`、CLData、App 层接口。

### 2.3 反目标（即使「能显示」也算失败）

- 用中心扇形/任意插值面把洞糊上，让开放边统计变好看。
- 只用面片中心点判断部分重叠，导致局部残留或双层面。
- 把三向三角形数组直接 Append 后声称互补完成。
- 把内部面或重复面留给渲染器用深度测试掩盖。
- 表面 Mesh 反向修改 Tri-Dexel 材料状态。

## 3. 约束

- `Sim` 必须保持 Qt-free / OCCT-free / 无第三方依赖，可在 Worker 线程独立编译测试。
- C++17、MSVC 2022、现有 `src/` 根 include 约定（`#include "Sim/..."`）。
- 公共入口保持：
  - `DexelSurfaceReconstructor::reconstruct(const TriDexelModel&)`
  - `DexelSurfaceReconstructor::reconstruct(const TriDexelModel&, const Aabb* clipBounds)`
  - `DexelSurfaceReconstructor::reconstructAxis(const DexelGrid&, DexelAxis)`
  - `ChunkMeshBuilder::build(const ChunkSnapshot&)`
- `SurfaceMesh`（positions + triangles + faceNormals）与 `validateMesh` 保留。
- Chunk 快照 halo 至少 1 个采样单元；相邻 Chunk 的边界顶点必须由全局网格坐标导出。
- 性能：单 Chunk 重建不得退化为全工件 O(n²) 扫描；棱柱/面配对使用空间哈希或
  规则网格邻域。现有 `bench_chunk_size` 不得明显回退。

## 4. 候选方案与选择

### 方案 A：原地替换重建器内部（选中）

保留 `DexelSurfaceReconstructor` 和 `ChunkMeshBuilder` 公共接口，在 `src/Sim/Surface/`
新增四棱柱模块，把 `reconstruct` 改成新管线，最后从工作区删除旧 stitch 代码。

- 优点：Chunk、GPU、GUI、测试夹具全部复用；改动面集中在 Surface 模块；旧实现可由
  git diff 追溯。
- 缺点：新管线在第一版测试通过前，旧回归会暂时失败，需要同步改写测试。

### 方案 B：新旧并行 + 配置开关

新增 `PrismSurfaceReconstructor`，用配置在旧/新之间切换，等新管线稳定后删除旧代码。

- 优点：可以逐案例对照旧基线。
- 缺点：用户已明确抛弃旧方法；两套代码同时维护、配置分支污染测试；对照价值可由
  现有测试阈值替代。不采用。

### 方案 C：连同 Chunk/GUI 接口一起重写

重新设计 SurfaceMesh、Chunk 快照、渲染上传接口。

- 优点：可以一次性引入更完整的版本化与增量校验。
- 缺点：超出文档 Phase B–E 范围，Chunk/GPU 已稳定，收益低、风险大。不采用。

**结论：方案 A。** 旧代码只保留 `prism_overlap_resolver`（它已经是文档 §5.4 的共面
部分裁剪实现）和 `validateMesh`；其余 stitch 函数全部删除。

## 5. 总体架构与数据流

```text
DexelGrid (单方向)
    │
    ▼
PrismBuilder ───────────────► 每个 cell 的材料区间对应组 → PrismCell[]
    │                          （四角 begin/end、cell 索引、layer、AABB）
    ▼
PrismBoolean ───────────────► 顶/底 cap 外露；四侧壁 Internal/External/Partial
    │                          （邻居 cell 的区间覆盖判断 + 深度裁剪）
    ▼
GrayRegionExtractor ────────► 外露面边界顶点集合、来源 prism、诊断
    │
    ▼
PrismFaceExtractor / TriangleBuilder ──► 外露多边形 → 三角形（耳切/固定对角线）
    │
    ▼
DirectionalSurfaceBuilder ──► 单方向 SurfaceMesh + 可靠性筛选 + 统计
    │
    ▼
TriDexelSurfaceMerger ──────► 三方向筛选结果 → 共面裁剪 → 焊接 → 去重 → 法向 → 校验
    │
    ▼
ReconstructionResult { SurfaceMesh, warnings, validation }
```

X/Y/Z 三个方向各自独立执行上半段，仅共享无状态工具函数（轴投影、多边形三角化、
空间哈希）。方向之间不读写对方状态，便于并行化。

## 6. 算法设计

### 6.1 深度事件、占用模式与多区间匹配

对每个二维 cell，取四角射线 `R00/R10/R01/R11` 的全部区间端点，排序去重得到深度
事件 `e0 < e1 < …`。相邻事件之间的 slab 内，每个角的材料占用状态是常量。对每个 slab：

1. 计算 4-bit 占用掩码（角序 `0=(i,j) 1=(i+1,j) 2=(i,j+1) 3=(i+1,j+1)`）。
2. 掩码 `1111`：四角都有材料，进入四棱柱路径（§6.2.1），使用该 slab 内四角各自
   区间的 `begin/end` 作为下/上深度。
3. 掩码 `0000`：无材料，跳过。
4. 其它掩码：进入自适应子单元路径（§6.2.2），由掩码构造 cell 内二维占用多边形。
5. 同一射线的材料区间互不重叠，因此一个 slab 内每个角至多一个区间；旧实现担心的
   “桥接区间”被深度事件自然拆成多个 slab，分别按占用模式重建，不再直接丢弃 cell。
6. 一个 cell 的多个 slab/材料层分别处理；不同层独立生成 cap 与局部边界。

`epsilon` 使用 `SurfaceReconstructionConfig::intervalMatchEpsilon`（默认
`GeometryTolerance::intervalMergeEpsilon`，1e-9）。匹配只看材料占用，不按区间下标，
不使用「第一条区间」捷径。

与旧实现「四角端点深度聚类」的差别：旧实现要求四角端点落在同一容差簇才生成 cap，
四角占用不全时直接丢 cell；新实现用深度事件 + 占用掩码，四角完整时保留四棱柱的四角
真实端点插值，四角不全时用自适应子单元构造局部边界。可靠性由 §6.6 处理，不在匹配
阶段强行削平。

### 6.2 四棱柱与自适应子单元构造

#### 6.2.1 四角完整：PrismCell

对掩码 `1111` 的 slab 生成 `PrismCell`：

```cpp
struct PrismCell {
    Vec3 bottom[4];      // 角序 0=(i,j) 1=(i+1,j) 2=(i,j+1) 3=(i+1,j+1)
    Vec3 top[4];         // 对应的区间 end
    DexelAxis axis;
    int cellU, cellV;
    int layer;           // cell 内深度层序号（用于诊断）
    Aabb bounds;         // 8 顶点 AABB
};
```

- 世界坐标 = `unproject(u, v, depth, axisProjection(axis))`；所有计算用 double。
- `bottom` 用该角区间 `begin`，`top` 用 `end`；不把四角强行归到同一深度。
- 保存 cell 索引与 layer，便于后续邻接查询、Chunk 裁剪和诊断；不保存全局指针。
- 顶点由射线的 (u,v) 与深度直接计算，不使用相邻 cell 插值，保证同一网格线的顶点
  坐标一致。

#### 6.2.2 四角不完整：SubCellLayer（自适应子单元）

对非 `1111`/`0000` 的 slab，由 4-bit 掩码在 cell 的 (u,v) 正方形内构造**材料占用
多边形**，再据此构造局部边界：

1. 占用角为多边形角点；相邻“占用/空气”角之间的 cell 边取**中点**作为边界交点。
2. 16 种掩码查表生成 0、1 或 2 个多边形：
   - 单角 → 三角形（角点 + 两条相邻边中点）；
   - 相邻双角 → 半格矩形（两角点 + 两条对边中点）；
   - 三角 → 去角四边形（完整正方形去掉空气角的小三角形）；
   - 对角双角（掩码 0101/1010）是鞍点：默认取「经 cell 中心连通」规则（两占用角
     与中心连成对角带），并记 `SaddleAmbiguity` 警告；配置
     `subCellSaddleMode = Connected | Separated` 显式选择，默认 `Connected`。
3. 顶点深度：
   - 占用角使用该角区间在当前 slab 的 `begin/end`；
   - 两占用角之间的边中点按两端深度线性插值；
   - 占用/空气过渡边的中点、鞍点中心取参与构造的占用角深度平均（不向空气插值）。
4. 每个 slab 生成一个 `SubCellLayer`（顶/底多边形 + 深度范围）：

```cpp
struct SubCellLayer {
    Vec2 footprint[8];   // cell 局部 (u,v) 多边形，最多 8 顶点
    double topDepth[8];  // 对应顶点顶深度
    double bottomDepth[8];
    int vertexCount;
    DexelAxis axis;
    int cellU, cellV;
    int layer;
    bool saddleAmbiguous;
    Aabb bounds;
};
```

5. 局部边界：
   - 顶/底 cap：占用多边形按深度三角化；
   - **子单元局部壁**：占用多边形中位于 cell 内部的边（材料/空气过渡边）对应的竖直
     壁，沿 slab 深度范围生成。它表示 cell 内不完整的材料边界，不是 cell 邻接面；
   - 相邻 slab 掩码变化时，沿多边形边界的并集/差集生成过渡壁。
6. 这类面标记为 `FaceKind::SubCellBoundary`，与四棱柱面分开统计；后续由材料场分类
   与跨方向归属裁剪决定保留/裁剪（§6.7）。

工程说明：这是文档 §4.4/§5.4 对“四角不全/复杂拓扑”的确定性工程扩展。占用多边形
只使用四角占用模式与已知端点深度，不对 cell 内未知几何做随机猜测；鞍点规则是显式
配置，不是隐式猜测。实现时必须在注释中与论文原理分开标注。

### 6.3 候选面分类与裁剪

**不把所有候选面直接三角化**。四棱柱与 `SubCellLayer` 分别处理。

#### 顶面 / 底面

- 四棱柱顶/底面是四个 `top[]`/`bottom[]` 顶点构成的四边形；子单元是占用多边形。
- 同一射线上的材料区间互不重叠，顶面之上、底面之下在对应角处必为空气，因此 cap
  按构造即外露；同一 cell 的上下层之间隔着空气（或独立材料层），各自 cap 都是真实边界。
- cap 直接进入外露面集合，不做邻居判定；仍会经过 §6.6 与 §6.7 的筛选/分类。

#### 四棱柱侧壁（cell 邻接面）

侧壁位于 cell 边界竖直平面：沿 cell 某条边，连接两角的 `bottom/top`。其法向恒垂直
于该方向采样轴（例如 Z 棱柱侧壁 `n_z = 0`），这是几何事实。

对每条 cell 边，取两侧 cell A、B（共享两个角射线），按深度事件分类：

1. 收集 A、B 在该边两角处的深度覆盖区间。
2. 取并集事件，把侧壁深度范围切成 slab。
3. 每个 slab：A 有、B 无 → 外露（朝 B）；B 有、A 无 → 外露（朝 A）；
   两者都有 → Internal，删除；都没有 → 不生成。
4. Partial 情况按 slab 拆成多个四边形，不做「中心点判断」。
5. 网格外边界（没有相邻 cell）**不生成侧壁**：毛坯外表面由其它方向 cap 表示，
   在采样线处生成竖直壁是错误几何。

#### 子单元局部壁与 cell 邻接面

- **局部壁**：`SubCellLayer` 占用多边形中位于 cell 内部的材料/空气过渡边，按 slab
  深度生成竖直壁。它按构造即外露，直接进入候选集，标记 `FaceKind::SubCellBoundary`。
- **cell 邻接面**：子单元占用多边形与共享 cell 边的交集是一个或两个线段区间。对每个
  slab，计算 A/B 两侧占用多边形在该边上的 1D 覆盖区间，用区间差得到“仅一侧占用”的
  子区间并生成四边形；两侧都有 → Internal。这样 partial 覆盖按实际多边形边界裁剪，
  不依赖中心点。

#### 侧壁与筛选

四棱柱侧壁的 `|n·d| = 0`，会被 §6.6 方向筛选删除（正确：竖壁由其它方向 cap 表示）。
但 `SubCellBoundary` 局部壁是**闭合所必需的边界证据**，不套用同一硬阈值；它们进入
§6.7 的材料场分类与归属裁剪：若其它方向有更可靠的 cap 覆盖，则被裁剪/删除；若没有，
则保留用于闭合。该例外必须在代码注释中标注为自适应子单元的工程扩展。

侧壁/局部壁输出到 `PrismBooleanResult`，供 `GrayRegionExtractor`、闭合并和单元测试
使用。最终外表面仍以三个方向的 cap 为主，子单元局部壁作为闭合兜底。

### 6.4 灰域候选顶点

文档没有给出灰域的完整数学定义。本设计把「灰域」定义为**外露面边界顶点的交集与
焊接候选集**，规则明确、可测试：

1. 收集所有外露 cap / 侧壁四边形的顶点；
2. 按来源记录 `(axis, cellU, cellV, layer, corner)`；
3. 同方向按 `vertexWeldEpsilon` 空间哈希去重；
4. 跨方向只输出「空间距离 ≤ `grayWeldEpsilon`」的候选对，由合并阶段决定是否焊接；
   `grayWeldEpsilon` 默认 `vertexWeldEpsilon`，不在此阶段做任何插值或猜测顶点。
5. 输出 `GrayRegionResult { boundaryVertices, exposedPolygons, sourcePrismIds }`，
   供诊断和合并阶段使用。

不在此阶段删除「材料内部」的顶点之外再做额外几何规则；内部面已由 §6.3 删除。

### 6.5 三角化与法向

- 四边形使用固定对角线 `(0,1,3)` + `(0,3,2)`，与 cell 角序一致，保证相邻面片共享边
  剖分方式确定。
- 一般外露多边形（部分裁剪产生）投影到法向最大的坐标平面，先用耳切；失败则报告
  警告并丢弃该多边形，不生成猜测三角面。
- 法向由棱柱材料侧显式决定：
  - 顶面：背离材料（沿采样轴正向）；
  - 底面：沿采样轴负向；
  - 侧壁：朝向无材料的一侧 cell。
  生成三角形时按目标法向调整绕向；合并后按叉积重算单位法向。
- 退化三角形（面积 ≤ `degenerateTriangleArea`）直接丢弃。

### 6.6 单方向可靠性筛选

对单方向生成的四棱柱面**按整个 quad/多边形**计算：

```text
r = |n · d|,  d = 该方向单位采样向量
若 r < faceReliabilityCosThreshold（GeometryTolerance，默认 0.2）→ 整个 quad 剔除
```

- 不允许只剔除 quad 的两个三角形中的一个（会造成半个 quad 与裂缝）。
- `FaceKind::SubCellBoundary` 不套用该硬阈值（闭合兜底），交由 §6.7 材料场分类与
  归属裁剪决定；这一例外只在自适应子单元路径出现。
- 剔除计数写入 `DirectionalStats.droppedUnreliable`。
- 不对被剔除区域做任何本方向的补面；由另外两个方向补足（文档 §7.2）。
- 每个方向结果保存 `axis`、三角形数、剔除数、子单元层数、鞍点歧义数、外露侧壁数。

### 6.7 XYZ 合并、材料场分类与归属裁剪

`TriDexelSurfaceMerger` 输入三个方向网格 + Tri-Dexel 材料真值（只读）：

1. 每个面保留 `axis`、`FaceKind`、`reliability = |n·d|`、AABB。
2. **材料场分类**（文档 §5.5 灰域判定的工程实现）：
   - 对三角形质心沿法向 ±ε 采样 Tri-Dexel 材料状态（三轴最近射线，2/3 多数表决；
     `ε = max(vertexWeldEpsilon, 0.02 × cell)`）；
   - 两侧都是材料 → Internal，删除；
   - 两侧都是空气 → 伪面，删除；
   - 一内一外 → 边界候选，保留。
   - 该步骤利用权威材料状态剔除重叠/内部面，只读，不修改 Tri-Dexel。
3. **归属裁剪**：
   - 边界候选按 `reliability` 降序（`SubCellBoundary` 排在四棱柱面之后；同 reliability
     按固定 axis 顺序），保证高可靠方向拥有重叠区。
   - 对来自不同方向、法向夹角 ≤ `duplicateNormalAngle`（默认 20°）且平面距离
     ≤ `duplicatePlaneDistance`（默认 0.5 × cell）的面片，把后处理面投影到先处理面
     平面，做 2D 多边形差集（复用/扩展 `resolvePrismOverlaps` 的凸多边形裁剪），
     只保留未覆盖部分并三角化。这样 45° 壁面不会同时留下 X/Y 两层；partial 重叠
     按真实覆盖裁剪，不是整面丢弃。
   - 平面距离超容差或法向差异大的面视为不同表面，原样保留。
4. 顶点焊接（`vertexWeldEpsilon`）、完全重复面删除、退化面删除、法向重算。
5. `validateMesh` 输出诊断；近重复面数量写入警告。
6. 合并后不调用扇形补洞、中心插值或全局平滑。

### 6.8 水密闭合（跨方向求交拆分 + 焊接）

验收要求所有切削夹具 `openEdges = 0`。闭合只允许**拆分已有面、在已有边上插入顶点、
焊接重合顶点**，不允许新增猜测面。

1. **交叉面求交**：对来自不同方向、AABB 相交的三角形对，计算三角形-三角形交线段
   （Möller 算法，先做 AABB/平面快速拒绝）。交线段端点作为新顶点插入两侧三角形，
   沿交线拆分；子三角形保持原平面。
2. 同一三角形上的多条交线按参数排序后统一重三角化（耳切/扇形拆分）。
3. **T 型接点**：若一个顶点落在另一条开放边内部，拆分该边所属三角形（只拆分）。
4. **顶点焊接**：跨方向距离 ≤ `crossAxisWeldTolerance` 的同位顶点合并；默认
   `0.15 × cell`，可配置。焊接后删除退化/重复面。
5. **开放环审计**：重新收集开放边；若仍有开放环，记录顶点坐标、所属方向、长度并写入
   警告。闭合实体（全部验收夹具）必须为 0；**绝不调用扇形/中心点补面**。
6. Chunk 单独重建时，裁剪盒上的人工边界不参与闭合统计；但所有 Chunk 合并后的网格
   必须闭合（§9.2）。
7. 迭代上限（默认 3 轮）防止求交拆分震荡；达到上限仍有开放边则报告失败，不静默通过。

`crossAxisWeldTolerance` 是把两种栅格对同一条 Rim 的量化误差对齐的标定参数，不是
几何真相；它只合并已有顶点，不制造新表面。默认开启，可关闭用于诊断。

### 6.9 Chunk 局部重建

- `reconstruct(model, clipBounds)`：DirectionalSurfaceBuilder 只遍历与 `clipBounds`
  相交（外扩一个单元）的 cell；侧壁分类需要邻 cell，快照 halo ≥ 1 已满足。
- 输出三角形仍按质心落在 `clipBounds` 内过滤；`ChunkMeshBuilder` 继续按 Chunk 权威
  AABB 半开区间做最终归属，保证每个三角形只出现一次。
- 顶点坐标来自全局网格 `(uMin + i·du, vMin + j·dv)`，相邻 Chunk 一致；不引入
  Chunk 局部坐标。
- 异步构建、版本号、GPU 上传完全不变。

## 7. 文件与接口

新增（`src/Sim/Surface/`）：

| 文件 | 内容 |
|---|---|
| `prism_types.h` | `PrismCell`、`SubCellLayer`、`PrismFaceType`、`FaceKind`、`DepthRange` |
| `prism_builder.h/.cpp` | 深度事件、占用掩码、`buildPrisms/buildSubCellLayers(grid, axis, cfg, roi)` |
| `prism_boolean.h/.cpp` | 四棱柱/子单元候选面的 Internal/External/Partial 分类与裁剪 |
| `gray_region_extractor.h/.cpp` | 外露边界顶点、多边形、来源统计 |
| `prism_face_extractor.h/.cpp` | 外露四边形/多边形组装、顶点/来源记录 |
| `triangle_builder.h/.cpp` | 四边形固定对角线、多边形耳切、法向定向、T 型拆分 |
| `directional_surface_builder.h/.cpp` | 单方向编排 + 可靠性筛选 |
| `material_field_classifier.h/.cpp` | 只读 Tri-Dexel 材料场采样、边界/内部/伪面分类 |
| `tri_tri_intersector.h/.cpp` | 三角形-三角形交线段、按交线拆分子三角形 |
| `surface_closure.h/.cpp` | 跨方向求交拆分、T 型接点、顶点焊接、开放环审计 |
| `tri_dexel_surface_merger.h/.cpp` | 三向合并、材料场分类、归属裁剪、闭合、校验 |
| `surface_mesh_validator.h/.cpp` | 包装 `validateMesh` + 额外统计（近重复面等） |
| `polygon_triangulation.h/.cpp` | 2D 耳切（供裁剪多边形/T 型工具使用） |

修改：

- `dexel_surface_reconstructor.h/.cpp`：保留类与公共方法，内部改为调用
  `DirectionalSurfaceBuilder` / `TriDexelSurfaceMerger`；删除全部 stitch 辅助函数。
- `SurfaceReconstructionConfig`：
  - 保留 `intervalMatchEpsilon`；
  - 删除 `matchSlopeTolerance`、`stitchRimCracks`、`rimStitchMaxGapCells`、
    `lateralSlantDropCells`、`fillSmallHoles`；
  - 新增：
    - `SubCellSaddleMode subCellSaddleMode = Connected`
    - `bool materialFieldClassify = true`、`double materialSampleEpsilonCells = 0.02`
    - `bool crossAxisOwnershipClip = true`
    - `double duplicateNormalAngleDeg = 20.0`、`double duplicatePlaneDistanceCells = 0.5`
    - `bool closeCrossAxisSeams = true`、`double crossAxisWeldToleranceCells = 0.15`
    - `int closureIterations = 3`
- `ReconstructionResult`：保留 `mesh`、`warnings`，新增 `MeshValidationReport validation`
  与 `ReconstructionStats`（各方向三角形/剔除/子单元/鞍点/内部面/闭合拆分计数）。
- `prism_overlap_resolver.*`：保留；必要时增加「按可靠性排序输入」的注释/测试，不改
  公共签名。
- `src/Sim/CMakeLists.txt`：加入新源文件。

删除（同一提交内完成，工作区不保留编译引用）：

- `dexel_surface_reconstructor.cpp` 中的 `emitCellCap`、`buildAxisPatch`、
  `weldAndDedupe`（迁移后删除）、`collectOpenEdges`（迁移为 merger 内部）、
  `dropRimConflictRamps`、`mergeRimVertices`、`stitchOpenBoundaries`、
  `splitTJunctions`、`collapseCollinearTJunctions`、`removeDanglingSlivers`、
  `triangulateLoop`、`weldNearVertices` 等旧 stitch 路径。

保留不动：`Graphics/`、`Gui/`（含未提交的光滑法向改动）、GPU 扫掠、Chunk 缓存、
`boundary_sample.h`（仍用于测试/诊断）、`surface_mesh.*`。

## 8. 错误处理与诊断

- `ReconstructionResult::warnings`（字符串，保留兼容）至少包含：
  - 每方向歧义 cell 数（axis、cell 范围、射线区间数）；
  - 不可靠面剔除数；
  - 外露侧壁/内部侧壁数量（诊断用）；
  - 共面重叠裁剪（完全删除/碎片化）数量；
  - 跨方向焊接/T 型拆分数量；
  - 近重复面数量；
  - `validateMesh` 的开放边/非流形/退化/重复面统计。
- 歧义 cell **不生成棱柱**；不抛出异常，不中断其它 cell。
- 网格校验失败不阻止显示：Chunk 仍可上传网格，但警告必须可被上层记录；后续可接
  `ChunkMesh` 校验门控（不在本次范围）。
- 所有警告格式包含 axis 与 cell 坐标，便于复现（文档 §9.9）。

## 9. 测试与验收

### 9.1 新增/改写单元测试

| 测试 | 覆盖 |
|---|---|
| `test_prism_builder.cpp` | 单 cell 立方体；四角完整四棱柱；多区间两层；桥接区间按深度事件拆层；AABB/顶点深度；轴向投影 |
| `test_sub_cell_builder.cpp` | 16 种掩码占用多边形；单角/双角/三角/对角鞍点；边中点深度插值；掩码变化的多层；鞍点显式模式 |
| `test_prism_boolean.cpp` | 相邻 cell 内部侧壁删除；单侧材料外露侧壁；部分深度覆盖裁剪；子单元局部壁；网格外边界不生成侧壁 |
| `test_directional_surface.cpp` | 单方向 cap 生成；法向定向；整个 quad 可靠性筛选（`|n·d|` 阈值）；灰域顶点去重；子单元统计 |
| `test_material_field.cpp` | 材料场采样（三轴多数表决）；内部面/伪面/边界候选分类；只读性 |
| `test_tri_tri_intersection.cpp` | 共面/非共面/退化三角形对；交线段端点；按交线拆分后面积守恒；AABB 快速拒绝 |
| `test_surface_merger.cpp` | XYZ 立方体水密 + 体积 1；双板体积 0.5；45° 壁面归属裁剪只保留一层；重复面/退化面；闭合后开放边 0 |
| `test_surface_reconstruction.cpp`（改写） | 立方体/长方体/圆柱/球/圆锥/带孔圆柱/双分离实体/薄壁/斜面/近垂直壁/水平孔洞；顶点落曲面、外法向、包围盒、水密性 |
| `test_cutting_surface_quality.cpp`（由 `test_rim_closure.cpp` 改写） | 三轴平底/球头槽 1.0/0.5 mm、球头孔、五轴 S 件、Chunk 合并；**开放边 = 0、非流形边 = 0**、无猜测补面 |
| 现有 `test_prism_overlap_resolver.cpp` | 保留，确认共面裁剪行为不回归 |

### 9.2 验收标准

1. `cmake --build` 成功；`ctest` 全部通过（含现有 Sim 测试）。
2. 轴对齐立方体/长方体/双板：`validateMesh.watertight == true`，`signedVolume`
   与解析体积误差 ≤ 1e-9。
3. 圆柱/球/圆锥/带孔圆柱/薄壁：顶点落在解析曲面（容差 1e-9，沿用现有解析夹具）；
   外法向 `n·(p-center) > 0`；`watertight == true`；无退化面。
4. 切削案例（硬性）：
   - 三轴 1.0 mm、三轴 0.5 mm、球头孔、五轴 S 件：**开放边 = 0，非流形边 = 0**；
   - 旧基线仅用于回归对比，不作为验收上限（旧 stitch 开：3 轴 1.0 mm = 9，
     3 轴 0.5 mm = 0，球头孔 = 0，五轴 S = 504/非流形 6，Chunk = 4）；
   - 不允许新增任何「扇形/中心点补面」代码路径；闭合只允许 §6.8 的拆分/焊接。
5. Chunk 合并网格：**开放边 = 0，非流形边 = 0**；单独 Chunk 的裁剪边界不计入，
   但合并后必须闭合。
6. 代码中不存在 `stitchRimCracks`、`fillSmallHoles`、`CenterFan` 等旧路径引用。
7. GUI 0.5 mm 切削截图目视确认：无台阶中心补面、无翻边、Rim 无可见裂缝；
   `build/` 下保存截图（不提交）。
8. 若 Phase E 无法同时满足五轴 S 件 0 开放边与 0 非流形边，必须停下来向用户报告
   实测与原因，不得降低阈值或加入补面；由用户决定是否追加范围。

### 9.3 性能验收

- `bench_chunk_size` 与旧实现同参数对比，单 Chunk 重建时间不得劣于旧实现 1.5 倍；
  完整重建允许因棱柱邻接查询略慢，但必须保持 O(cells × 区间数) 量级。
- 空间哈希/规则网格邻域查询不得退化为每面与全网格配对。

## 10. 分阶段实施（文档 Phase B–E）

| 阶段 | 交付 | 测试门槛 |
|---|---|---|
| B | `prism_types`、深度事件/占用掩码、`prism_builder` 四棱柱路径 | `test_prism_builder` 通过 |
| C | 自适应子单元 `SubCellLayer`、16 种占用多边形、鞍点配置；`prism_boolean` 侧壁与局部壁分类 | `test_sub_cell_builder`、`test_prism_boolean` 通过 |
| D | `prism_face_extractor`、`triangle_builder`、`directional_surface_builder`、整 quad 可靠性筛选、`gray_region_extractor` | `test_directional_surface` 通过；单方向网格拓扑合法 |
| E1 | `material_field_classifier`、`tri_tri_intersector`、`surface_closure`、`tri_dexel_surface_merger` 归属裁剪 | `test_material_field`、`test_tri_tri_intersection`、`test_surface_merger` 通过；45° 壁面无双层面 |
| E2 | 删除旧 stitch 代码；改写集成测试；严格闭合调试 | 全部 `ctest` 通过；切削/Chunk **开放边 0、非流形 0** |
| F | 文档 Phase F 已存在，仅回归验证 GPU 扫掠/布尔差不受影响 | 现有 sweep/boolean 测试全通过 |
| G | 文档 Phase G 已存在，验证 Chunk 局部更新与版本号 | `test_chunk_manager`、`test_async_chunk_builder`、改写版切削测试通过 |

每个阶段先写测试再实现（TDD）；阶段之间保持可编译。删除旧代码只在 Phase E 完成，
之前旧代码继续编译但不作为新测试的参考。

## 11. 风险与应对

| 风险 | 影响 | 应对 |
|---|---|---|
| 四棱柱侧壁 `|n·d|=0` 被筛选 | 文档 §5 看起来「没输出侧壁」 | 四棱柱侧壁用于布尔分类/灰域；子单元局部壁作为闭合兜底保留。最终外表面以其它方向 cap 为主，测试验证 |
| 跨方向 Rim 亚单元裂缝 | 五轴 S 件开放边不为 0 | §6.7 归属裁剪 + §6.8 三角形求交拆分/焊接；不允许补面。达不到 0 就停下来报告 |
| 自适应子单元鞍点选择错误 | 局部几何形状错误 | 16 种掩码显式规则；鞍点由配置选择并记录警告；单元测试覆盖全部掩码 |
| 子单元局部壁与其它方向 cap 双覆盖 | 双层面/非流形 | 材料场分类 + reliability 归属裁剪；子单元壁优先级最低，被覆盖处裁剪 |
| 近共面非平行面片漏裁剪 | 视觉双覆盖/闪烁 | 法向 + 平面距离 + 投影重叠三重判据；`test_surface_merger` 覆盖 45° 壁面 |
| 三角形求交拆分产生退化/重复面 | 网格质量下降 | 拆分后删除退化/重复面；面积守恒测试；迭代上限 3 |
| Chunk 边界与全局重建不一致 | 接缝 | 顶点来自全局网格；halo ≥ 1；Chunk 合并后必须闭合 |
| 性能退化（求交/材料场） | 交互卡顿 | AABB 空间哈希、Chunk ROI、材料场最近射线索引；bench 验收 |
| 旧未提交 stitch 改动丢失 | 无法回溯 | 实施前把已跟踪 diff + 未跟踪 `test_rim_closure.cpp`/CMake 改动完整备份到 `build/legacy-rim-closure/`（build 已被忽略）；不自动提交 |

## 12. 已确定的设计决策（评审后）

1. **部分单元**：四角完整用四棱柱；占用不完整时用基于 4-bit 占用模式的自适应子单元
   （§6.2.2），不允许直接丢 cell。四棱柱不是 cell 的唯一重建单元。
2. **五轴 S 件验收**：开放边严格 0、非流形边严格 0。因此纳入 §6.8 跨方向求交
   拆分/焊接闭合阶段，实施范围相应扩大；若 Phase E 实测无法达到，停下来报告，
   不降低阈值、不补面。
3. **旧 stitch 改动**：动手前完整备份到 `build/legacy-rim-closure/`（已跟踪 diff +
   未跟踪的 `test_rim_closure.cpp`、tests CMake 改动），不提交、不新建分支；
   Graphics/GUI 光滑法向改动保留继续使用。
4. **方向归属**：§6.7 材料场分类 + 近共面归属裁剪，不允许把双层面留给渲染器。

## 13. 留给实施者的决定

- 空间哈希的桶尺寸、事件排序的稳定 tie-break、耳切实现细节；
- 侧壁 Partial 裁剪在深度方向的插值方式（侧壁最终被筛选，仅影响诊断/灰域；
  不影响最终渲染网格）；
- 警告字符串的具体格式与数量上限；
- 测试夹具的网格密度选择（沿用现有解析构造）；
- 是否把 `surface_mesh_validator` 做成独立类还是 `validateMesh` 的薄包装。

以上均为实现细节，不改变外部行为或验收标准。
