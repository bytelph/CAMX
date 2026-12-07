# 连续刀具扫掠体（高斯映射）设计与开发计划

- 日期：2026-12-04
- 依据：`reference/基于刀具扫掠体与Tri-Dexel模型布尔运算的铣削几何仿真与应用.pdf`（杨志强，2022）第 2、3 章
- 目标：把当前“离散位姿刀具并集”的扫掠近似替换为论文的**连续扫掠体三角网格**，并接入 `src/Sim/` 内核与 GUI 仿真。

## 1. 论文方法摘要

### 1.1 扫掠体构成

\[
ES(s)=CS_{back}(s,t_0)\cup CS_{ep}(s,t_0\le t\le t_1)\cup CS_{front}(s,t_1)
\]

- 起点处的后区（back）、中间包络面（envelope）、终点处的前区（front）。
- 包络线由相切条件定义：

\[
f=\mathbf n(P)\cdot\mathbf v(P)=0
\]

- `f>0` 为前区，`f<0` 为后区。

### 1.2 高斯映射

- 刀具表面法矢映射到单位球：`G: S -> S²`。
- 3 轴：包络线高斯像 = 刀具高斯像 ∩ 与速度 `v` 正交的大圆 `λ`。
- 5 轴：刀具离散为“环” `Φ_i`（同一轴点 `A_i` 上的区域），用轴点速度 `v_{A_i}` 代替点速度：

\[
\chi_i^G=\Phi_i^G\cap\lambda_i,\qquad CS_{ep}=\bigcup_i invG(\chi_i^G)
\]

- 逆映射回欧氏空间得到各插补点的包络线；相邻包络线连接成中间包络面，加上起/终点前后区，得到**封闭二流形**扫掠体网格。

### 1.3 特殊与异常

- 3 轴 Z 向速度为 0：包络线把刀具平分为前后两半；只有 Z 向速度：包络线为圆。
- 圆弧轨迹半径 < 刀具半径（自相交）：退化为各插补点刀具网格的并集（算法 2-2 的 fallback），保证鲁棒性。
- Tri-Dexel 与封闭三角网格布尔（算法 3-1）：射线与扫掠体三角网格求交 → 排序/去重 → 成对为区间 → Dexel 布尔减；奇数交点时用毛坯射线起点补首点。

## 2. 当前代码差距

- `SweepDepthSampler`：逐位姿刀具网格求交后做区间并集，仍是离散近似。
- `SweepGpuSampler` / `SweepGpuCorrectedSampler`：instanced 离散位姿 + min/max 深度，算法 4-1，单区间假设。
- 显示层 `makeSweptEnvelope`：61 个控制位姿的刀具网格拼接，非连续。
- 没有包络线/高斯映射/封闭扫掠体网格，也没有“网格 → Dexel 区间”的连续路径。

## 3. 方案选择

### 方案 A（推荐）：高斯映射连续扫掠网格 + 现有 Tri-Dexel 区间布尔

1. 按论文 2.2/2.3 构建连续扫掠体三角网格（封闭二流形）。
2. 用 Möller–Trumbore 把扫掠网格转成每个 Dexel 射线的区间（论文算法 3-1）。
3. 复用现有 `TriDexelBoolean` 做事务布尔。

优点：忠实论文；复用现有稳健的区间布尔；不改 GPU 单区间路径；S 件 5 轴可直接受益。
代价：需要实现包络线求解、三角化、封闭性验证与 fallback。

### 方案 B：OCCT B-rep / pipe shell 构造连续扫掠实体

优点：CAD 内核成熟。缺点：不是论文方法；5 轴变轴+球头刀只是近似；布尔与 Dexel 转换链路长。

### 方案 C：加密离散位姿

优点：改动最小。缺点：仍是离散并集，不能消除 scallop，不符合“连续扫掠体”的要求。

**选择 A。**

## 4. 连续扫掠体构建（工程化）

### 4.1 环离散与法矢

- 把 `ToolProfile` 的每个 Line/Arc 段按 `ringsPerSegment` 采样成环：母线点 `(r,z)`、子午法矢 `(n_r,n_z)`。
- 环上点：`P(θ)=(r cosθ, r sinθ, z)`；法矢：`n(θ)=(n_r cosθ, n_r sinθ, n_z)`。
- 轴点（法矢反向与刀轴交点）：`z_A = z - r·n_z/n_r`（`n_r≈0` 时取 `z_A=z`）；局部轴点 `A=(0,0,z_A)`。

### 4.2 轴点速度

- 对每个插补位姿 `T_i`，计算 `A_i = T_i·A`（世界）。
- 速度用中心差分：`v_A(i) ≈ (A_{i+1}-A_{i-1})/(2Δt)`，端点单侧差分。
- 3 轴时所有环的 `v_A` 相同（纯平移），自然退化到论文 2.2。
- 5 轴球头刀时，球面所有环 `z_A=球心`，`v_A` 即球心速度，与论文 2.3 的轴点速度一致。

### 4.3 包络线求解（高斯球交大圆）

把速度变回刀具局部：`v_L = R_i^{-1} v_A`。相切条件：

\[
n_r(v_{Lx}\cos\theta+v_{Ly}\sin\theta)+n_z v_{Lz}=0
\]

即 `A cosθ + B sinθ + C = 0`：

- `R=sqrt(A²+B²)`；`|C|>R` → 该环无包络点；
- `|C|≈R` → 单切点；否则 `θ=atan2(B,A)±acos(-C/R)`；
- 由 `θ` 得到局部包络点 `(r cosθ, r sinθ, z)`，再变换到世界。

### 4.4 起点后区 / 终点前区

- 在首/末位姿，用同一方程判断每个环的 `θ` 区间：`f=n·v_A >0` 为前区，`<0` 为后区。
- 按环和 `θ` 区间三角化刀具表面，得到起点后区与终点前区。
- 对球头刀，球面+柱面+顶面分块处理；尖锐边（平底/环形刀底边）单独按论文的高斯逆映射处理或 fallback。

### 4.5 三角化与封闭性

- 包络面：以 `(位姿 i, 环 j, 分支 b)` 为网格，按 `θ` 连续性匹配相邻位姿的分支，连接四边形并拆三角。
- 起/终点 cap 与包络面共享边界环，焊接后形成封闭二流形。
- 用 `validateMesh` 检查：有限坐标、索引合法、无退化/重复面、无非流形边、水密；失败 → fallback。
- 自相交检测：轨迹曲率半径 < 刀具半径、或包络面自交、或 validateMesh 失败 → 按论文 2.2.2 退化为离散刀具网格并集（或当前 `SweepDepthSampler`）。

### 4.6 扫掠网格 → Dexel 区间

- 新增 `SweptMeshDepthSampler`：对每条 Dexel 射线遍历扫掠网格三角形（Möller–Trumbore），收集深度。
- 排序 + `ε` 去重；按连续成对 `[d0,d1],[d2,d3]...` 配对（封闭网格）。
- 奇数交点：按论文 3.2.2 在首部补射线起点（毛坯边界），并记 warning；仍非法则 fallback。
- 输出 `SweepDepthResult`（多区间、`fallbackUsed=true`、`singleIntervalVerified=false`），交给现有校验与 `TriDexelBoolean`。

## 5. 接入内核

### 5.1 新文件

- `src/Sim/Sweep/swept_volume_builder.h/.cpp`
  - `SweptVolumeConfig { int ringsPerSegment=8; int angularSamples=64; int maxPoses=256; double epsilon=1e-9; bool allowDiscreteFallback=true; }`
  - `SweptVolumeMesh { TriMesh mesh; bool closed=false; bool fallbackRecommended=false; std::vector<std::string> warnings; }`
  - `SweptVolumeBuilder::build(profile, poses, cfg)`。
- `src/Sim/Sweep/swept_mesh_depth_sampler.h/.cpp`
  - `SweepDepthResult sample(axis, modelGrid, sweptAabb, const TriMesh& mesh)`。
- `tests/sim/test_swept_volume_builder.cpp`
- `tests/sim/test_swept_mesh_depth_sampler.cpp`

### 5.2 `MotionSegmentProcessor`

- `MotionSegmentOptions` 增加：
  ```cpp
  enum class SweepGeometry { Continuous, Discrete };
  SweepGeometry sweepGeometry = SweepGeometry::Continuous;
  SweptVolumeConfig sweptVolume;
  ```
- `processPoses`：
  - 仍先分类；`singleIntervalProven && useGpu` → 保持现有 GPU 4-1 路径（快）。
  - 否则（含 5 轴 S 件）：
    1. `SweptVolumeBuilder::build(profile, poses)`；
    2. 成功且 `closed` → 三方向 `SweptMeshDepthSampler::sample`；
    3. 失败/未闭合/自交 → 退回 `SweepDepthSampler`（离散），`fallbackUsed=true`、`fallbackReason="swept mesh fallback"`。
  - 三方向结果统一填 `motionSegmentId/baseVersion`，再走现有校验/事务布尔/Chunk。
- 保持 `SweepDepthResult`、`TriDexelBoolean` 不变。

### 5.3 GUI

- `SimulationController` 的「扫掠」开关改为显示连续扫掠网格（每段构建后合并；或整条刀路逐段构建并合并）。
- 保留离散包络作为 fallback 显示；状态栏显示 `扫掠体: 连续 / 离散 fallback`。

## 6. 分阶段计划

### Phase 1：5 轴球头刀连续扫掠体（S 件优先）

- 环离散、轴点速度（中心差分）、`A cosθ+B sinθ+C=0` 包络求解。
- 球头刀（球面 + 柱面 + 顶面）的起/终点前后区与包络面三角化。
- `validateMesh` 封闭性/流形检查；失败 fallback。
- 测试：单段 5 轴球头扫掠网格水密、包络点满足 `n·v≈0`、AABB 覆盖密集离散并集。

### Phase 2：接入 S 件内核

- `SweptMeshDepthSampler` + `MotionSegmentProcessor` 连续模式 + fallback。
- 与当前离散结果对比：连续扫掠应消除两刀位之间的 scallop；最终 Tri-Dexel 与高密度离散参考对比。
- 性能：单段构建 + 三向射线求交耗时；S 件 60 段总耗时。
- GUI「扫掠」显示连续网格。

### Phase 3：3 轴平底/球头/环形刀（论文 2.2）

- 3 轴纯平移的环/包络求解（`v_A` 相同）。
- 平底刀/环形刀的尖锐边高斯逆映射或边环特殊处理；测试对照论文图 2-15~2-17 的运动类型（斜线、平直、圆弧、整圆）。

### Phase 4：通用回转母线 + 鲁棒性/性能

- 锥度刀、锥度圆角刀等通用 profile。
- 自相交检测与离散 fallback；包络面自交处理。
- 可选：连续扫掠网格的 GPU 光栅化（替代 CPU 射线求交）；LOD/显示优化。
- 文档与基准：与离散路径的误差、耗时、面片数对比。

## 7. 验收标准

1. 5 轴球头刀单段扫掠体为封闭二流形，包络点满足 `|n·v| <= ε`。
2. 连续扫掠体与高密度离散刀具并集相比，覆盖两刀位之间的凸起（不再有 scallop）。
3. S 件 60 段使用连续模式运行成功，最终 Tri-Dexel 与高密度离散参考在容差内一致，且无漏切/过切。
4. 构建或验证失败时自动 fallback，不影响材料真值；结果带明确 warning/统计。
5. 全量测试通过；GUI「扫掠」显示连续网格，运行时间可接受。

## 8. 风险

| 风险 | 缓解 |
|---|---|
| 包络面三角化/分支匹配复杂 | 先做 5 轴球头（光滑、无切削尖边），验证通过再推广 |
| 尖锐边（平底/环形刀底边） | Phase 3 单独处理；失败则 fallback |
| 包络面自交/数值退化 | 自相交检测 + `validateMesh` + 离散 fallback |
| 射线求交奇数交点 | 论文 3.2.2 补起点 + 去重；仍非法则 fallback |
| 性能（网格面片 × 射线） | 先 CPU 正确性；Phase 4 评估 GPU 光栅化/局部 ROI |

## 9. 当前实现状态（2026-12-04）

已实现并验证：

- `SweptVolumeBuilder`：球头刀专用高斯映射路径（论文 2.2/2.3）——球面大圆包络、柱面两条母线、起/终点球面斑 + 半柱面 cap、相邻位姿放样；3 轴与 5 轴球头刀均生成连续扫掠网格。
  - 起/终点**球冠**用球面线性插值（slerp）细分到球面上；此前直接用直纹（直线）连接包络大圆与赤道圆，会把球冠退化成**锥面**（约 0.9 mm 误差，既影响显示又少切起/终点材料）。
  - **精度由弦高容差驱动**：`SweptVolumeConfig::chordTolerance`（默认 0.008 mm）决定球头方位采样、球冠纬向行数与通用 cap 弧采样；工具网格用 `revolveProfileWithTolerance()`（GUI 取 5 µm）。GUI 里该容差随 Dexel 步长变化（`clamp(step/50, 2 µm, 8 µm)`），因此 0.5/0.2/0.1 mm 分辨率下球面也同步更精细。
  - 实测球冠径向误差：默认容差 ≤ 0.02 mm；容差 0.002 mm 时 ≤ 0.006 mm。
- `SweptVolumeBuilder` 通用路径支持**平底刀 / 环形刀 3 轴**（论文 2.2.2 ①）：
  - 底面环（|n_r|≈0、法矢朝下）识别为 `BottomHalf`：包络角取速度方向 ±90°，底面按两个半圆划分前后区；
  - Z 向速度为 0（底面整体切向）：底面扫掠面 = 两条切点链之间的条带 + 起/终点半圆盘，即胶囊形轮廓，与墙面共边封闭；
  - Z 向速度非 0：底面落入前/后区，底面扫掠面 = 未被 cap 覆盖的半圆带（下包络面），cap 侧补整盘；
  - 底面边界环与环面/柱面 cap 按同一角度范围衔接，形成封闭网格；轨迹急转/自交（底面条带折叠）显式回退离散。
- `SweptMeshDepthSampler`：封闭/顶部开放扫掠网格 → Dexel 区间（Möller–Trumbore、排序去重、成对；顶部开放时远端补 ROI 上界）。
- `MotionSegmentProcessor`：`SweepGeometry::Continuous`，CPU 多区间路径优先连续扫掠网格，构建/校验失败自动回退离散；统计 `stats.continuous[]`。
- GUI：S 件默认连续路径；「扫掠」开关显示连续扫掠网格（失败回退离散包络）；3 轴演示的平底/球头刀扫掠体均为连续网格（平底刀为带尖边的连续棱柱，球头刀为光滑胶囊，不再出现逐位姿圆柱）。
- 测试：`test_swept_volume_builder`（球头 3/5 轴、平底水平/斜面、环形刀、圆弧轨迹、急转回退）、`test_swept_mesh_depth_sampler`（平底直线胶囊轮廓 + 圆弧轨迹轮廓逐格对照解析解）、`test_motion_segment_processor`（连续 5 轴球头 + 3 轴平底，刀底 z 精确）、`test_three_axis_demo`（演示场景两种刀的连续扫掠网格 AABB）；全量 33/33 通过。
- 实测（Release GUI，1.0 mm）：S 件 5 轴仅最终结果 0.8 s；3 轴双刀演示仅最终结果 0.2 s；3 轴双刀逐段动画 0.5 mm 约 21 s（耗时主要在 Chunk 重建/上传）。

仍待完成 / 已知限制：

- 纯 Z 向运动（|v_xy|≈0）且带平底面的刀具：柱面整环切向（`RingKind::All`）尚无整圆包络带实现，当前自动回退离散（材料真值仍正确）。
- **斜向运动（Z 向速度非 0）+ 圆角/锥度底边**（环形刀、锥度刀）：底面包络半圆（相对水平速度 ±90°）与近底面环面环的角域不一致，无法共边闭合；当前显式回退离散（`slanted bottom sweep with a round bottom edge`）。平底刀接竖直侧壁时角域一致，斜向仍走连续路径。
- 连续扫掠网格的 GPU 光栅化（当前 CPU 射线求交）。
- 更长刀路的连续扫掠体性能/内存基准。
- 轨迹急转（相邻速度方向 >90°，如往复/尖角）时底面条带会自交，当前回退离散；如需覆盖可对转角做圆弧细分。

## 10. 球头刀竖直下刀(钻)演示与测试(2026-12-07)

- 场景:`buildBallHoleDemo()` —— 毛坯 40×40×20,Φ6 球头刀在 (20,20) **竖直向下,只有 Z 改变**(刀尖 z 18→14,12 段),刀轴 +Z。
- 内核:新增**纯轴向分支** `buildBallEndAxial`(论文 2.2.2 ②):包络 = 球面赤道圆,扫掠体 = 半径 R 的柱面 + 运动前端球冠(球面 meridian 按弦高容差分纬向行),顶端开放;纯 Z 向不再回退离散。
- GUI:「仿真 → 下刀 → 球头竖直下刀」按钮;1.0 mm 0.2 s、0.5 mm 1.2 s(12 段)。
- 测试 `test_ball_hole_demo`(36 项):12/12 段走连续扫掠网格;孔中心 14.000 vs 解析 14.000;半径 2 环 16 个角度最大偏差 **0.015 mm**;孔壁(半径 3)为球面赤道 z=17;孔外保持毛坯顶面。
