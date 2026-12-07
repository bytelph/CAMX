# 连续刀具扫掠体（高斯映射）实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans.

**Goal:** 按论文《基于刀具扫掠体与Tri-Dexel模型布尔运算的铣削几何仿真与应用》第 2 章的高斯映射方法，构建连续刀具扫掠体三角网格，按第 3 章转为 Dexel 区间并接入现有仿真内核。

**Architecture:** 结构化刀具表面网格（profile 环 × 方位角）→ 每个位姿按相切条件 `n·v_A=0` 提取包络线（高斯球交大圆在离散网格上的零等值线）→ 起/终点前后区裁剪 + 相邻位姿包络线放样 → 封闭/可用扫掠网格 → 射线求交转 `SweepDepthResult` → 现有 `TriDexelBoolean` 事务布尔。失败自动回退离散采样。

**Tech Stack:** C++17、MSVC、CMake、无 Qt/OCCT（Sim 内核）、自包含测试 `tests/sim/test_runner.h`。

**Spec:** `docs/superpowers/specs/2026-12-04-continuous-swept-volume-design.md`

## Global Constraints

- 仅修改 `src/Sim/` 与 `tests/sim/`；GUI 仅通过现有 `SimulationController` 接口使用新构建器。
- 内核 Qt-free / OCCT-free / 无第三方依赖。
- 扫掠体网格优先封闭二流形；无法保证时显式标记并回退离散，不得静默产生错误材料真值（方案 §19.20）。
- 自相交（圆弧半径 < 刀具半径）按论文 2.2.2 回退离散并集。
- 不删除/放宽既有测试。
- 构建：`cmake --build build --config Release --parallel 8`；测试：`ctest --test-dir build -C Release --output-on-failure`。
- 用户未要求提交 git；不提交。

## Review Focus

1. 包络线正确性：`|n·v_A|` 在包络点上接近 0；前后区符号与论文一致。
2. 网格封闭/流形：起终点 cap 与包络面共享边界，无裂缝/重复面/非流形边。
3. 连续性与覆盖：两相邻位姿之间不再出现离散并集的凸起（scallop）；与高密度离散参考对比。
4. 回退安全：构建/校验失败时模型不变，采样结果带 warning/fallback 标记。
5. 5 轴轴点速度：球面环共享球心，柱面环轴点随 z，速度由位姿中心差分得到。

---

### Task 1: 刀具表面结构化网格与法矢

**Files:** Create `src/Sim/Sweep/swept_volume_builder.h/.cpp`；`tests/sim/test_swept_volume_builder.cpp`；CMake。

**Interfaces:**
```cpp
struct SweptVolumeConfig {
    int ringsPerSegment = 8;
    int angularSubdiv = 48;
    double epsilon = 1e-9;
    bool requireClosed = false; // 开放顶部可接受(高于毛坯)
};

struct SweptVolumeMesh {
    TriMesh mesh;
    bool closed = false;
    bool fallbackRecommended = false;
    std::string fallbackReason;
    std::vector<std::string> warnings;
};

class SweptVolumeBuilder {
public:
    explicit SweptVolumeBuilder(const SweptVolumeConfig& cfg = {});
    SweptVolumeMesh build(const ToolProfile& profile,
                          const std::vector<ToolPose>& poses) const;
};
```
内部：
```cpp
struct Ring { double r,z,nr,nz,zA; };
struct GridVertex { Vec3 p, n; int ring, theta; };
struct ToolGrid { std::vector<Ring> rings; std::vector<GridVertex> verts;
                  std::vector<std::array<uint32_t,3>> tris; int K; };
```
- 每个 ProfileSegment 采样 `ringsPerSegment` 段；Line/Arc 计算 `(r,z)` 与子午外法矢 `(nr,nz)=(dz,-dr)/|.|`；`zA=z-r*nz/nr`（`|nr|<eps` 时 `zA=z`）。
- 方位角 `K=angularSubdiv`；vertex `(r cosθ, r sinθ, z)`、normal `(nr cosθ, nr sinθ, nz)`；三角形按环/角连接，r≈0 用扇形；θ 环绕闭合。
- 尖边处保留两套环法矢（重复位置），跳过零面积三角形；顶部面可选排除（开放顶部）。

- [ ] 测试：平底/球头/环形刀具网格顶点数、法矢单位、`zA`（球面=球心、柱面=z）、三角形索引合法。
- [ ] 构建通过。

### Task 2: 相切条件与包络线提取

**Files:** 同 Task 1。

**Interfaces:**
```cpp
// 每个位姿 i、环 j 的轴点速度(世界): 中心差分 T_i*(0,0,zA_j)
Vec3 axisPointVelocity(const std::vector<ToolPose>& poses, int i, double zA,
                       double dt);
// 顶点 f = n_local · (R_i^{-1} v_A)
```
- 每个位姿 i：`v_A(j)`；顶点 `f = n_vertex · (R_i^{-1} v_A(ring))`。
- 零等值线：遍历三角形，边两端 f 异号 → 线性插值交点，键为 `(edgeId, t)`；marching triangles 连接成闭合环/开环。
- 记录每个位姿的 contour 环；相邻位姿按相同 edge 键匹配。

- [ ] 测试：直线平动球头刀，球面 f 的零等值线为一个大圆；柱面为两条竖线；包络点 `|n·v|<=1e-9`。
- [ ] 构建通过。

### Task 3: 扫掠体网格装配（cap + 包络面 + 封闭性）

**Files:** 同 Task 1。

- 起点 cap：位姿 0 的刀具网格三角形按 f<0（后区）保留；混合符号三角形沿零等值线裁剪；用相同插值点。
- 终点 cap：位姿 N-1 按 f>0（前区）裁剪。
- 包络面：相邻位姿相同 edge 键的交点连成四边形并三角化；环按 contour 顺序；拓扑变化（edge 键缺失）→ fallback。
- 焊接顶点（位置/容差），`validateMesh` 检查；`closed` 标记。
- 自相交/未封闭/非流形 → `fallbackRecommended=true` + reason。

- [ ] 测试：5 轴球头单段网格水密/流形（或开放边界全在毛坯上方）；三角形数/AABB 合理；包络点满足相切条件。
- [ ] 测试：3 轴平底/球头/环形刀直线/圆弧运动（Phase 3 扩展）。

### Task 4: 扫掠网格 → Dexel 区间

**Files:** Create `src/Sim/Sweep/swept_mesh_depth_sampler.h/.cpp`；`tests/sim/test_swept_mesh_depth_sampler.cpp`。

**Interfaces:**
```cpp
class SweptMeshDepthSampler {
public:
    SweptMeshDepthSampler(const GeometryTolerance& tol = {});
    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid,
                            const Aabb& sweptAabb, const TriMesh& mesh) const;
};
```
- 每条射线 Möller–Trumbore 求交（复用/提取），排序、`epsilon` 去重；连续成对为区间。
- 奇数交点：按论文 3.2.2 在首部补射线起点（毛坯边界）；仍非法 → warning + fallback 标记。
- 结果填 ROI/采样参数/`fallbackUsed=true`/`singleIntervalVerified=false`。

- [ ] 测试：立方体网格 → 单区间；两个分离盒 → 两区间；与 `SweepDepthSampler` 在直线平底刀上一致（容差内）。
- [ ] 构建通过。

### Task 5: 内核接入 `MotionSegmentProcessor`

**Files:** Modify `src/Sim/Pipeline/motion_segment_types.h`、`motion_segment_processor.h/.cpp`；`tests/sim/test_motion_segment_processor.cpp`。

- `MotionSegmentOptions` 增加 `SweepGeometry sweepGeometry = Continuous; SweptVolumeConfig sweptVolume;`
- `processPoses`：
  - 仍先分类；`singleIntervalProven && useGpu` → 保持 GPU 4-1。
  - 否则：`SweptVolumeBuilder::build(profile, poses)`；成功且 `!fallbackRecommended` → 三向 `SweptMeshDepthSampler`；失败 → `SweepDepthSampler` + `fallbackUsed`/reason。
  - 结果统一填 metadata，走现有校验/事务布尔/Chunk。
- 测试：同一段连续 vs 离散，连续结果覆盖 scallop；构建失败注入 → fallback 且 Applied。

### Task 6: S 件接入、显示与基准

- `SimulationController`：S 件/3 轴使用 `Continuous`；「扫掠」显示连续网格（每段构建/合并）。
- 测试/基准：S 件 60 段最终 Tri-Dexel 与高密度离散参考对比；耗时、网格面片数。
- GUI 截图验证。

### Task 7: 3 轴平底/球头/环形刀

- 3 轴 `v_A` 为常量平移速度；复用 Task 1–3。
- 尖边（平底/环形刀底边）处理：边环/前后区裁剪；失败 fallback。
- 测试：论文图 2-15~2-17 的直线/圆弧/整圆运动；与解析/高密度离散对比。

### Task 8: 收尾

- 全量测试、性能报告、文档更新；回退路径覆盖；无警告构建。

---

## 执行状态（2026-12-04）

- Task 1–2（刀具网格/相切条件/包络）与 Task 3（球头刀 cap + 包络面 + 封闭性）已完成：球头刀 3/5 轴连续扫掠网格通过水密/流形/AABB 测试。
- Task 4（扫掠网格 → Dexel 区间）完成：`test_swept_mesh_depth_sampler` 通过（底部误差 0.004 mm），并新增平底刀胶囊轮廓逐格对照解析解。
- Task 5（`MotionSegmentProcessor` 连续模式 + 回退）完成：`test_motion_segment_processor` 新增 5 轴球头连续与 3 轴平底连续用例，`stats.continuous` 可追踪。
- Task 6（S 件/GUI/基准）完成：S 件连续路径 1.1 s，扫掠开关显示连续网格。
- Task 7（3 轴平底/球头/环形刀）完成：底面环 `BottomHalf` 退化处理（Z 向速度 0 的胶囊形轮廓 / 非 0 的下包络面），起终 cap 与环面/柱面衔接封闭；平底刀斜向、环形刀水平、圆弧轨迹均通过，急转自交与"斜向 + 圆角底边"显式回退离散。
- 已知限制：纯 Z 向运动 + 平底面（柱面整环切向）、斜向 + 圆角/锥度底边仍回退离散。
- 全量测试 33/33 通过。
