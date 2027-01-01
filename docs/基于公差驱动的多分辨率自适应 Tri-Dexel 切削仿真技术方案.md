# 基于公差驱动的多分辨率自适应 Tri-Dexel 切削仿真技术方案

**项目名称：** Adaptive Tri-Dexel Material Removal Simulation

**技术栈：** C++17 + CUDA + Qt + OCCT

**开发目标：** 在现有 Tri-Dexel + GPU Depth Testing 材料去除算法基础上，实现公差驱动的多分辨率自适应材料表示，提高复杂五轴加工场景下的切削精度、GPU 计算效率和内存利用率。

---

# 1. 项目背景与开发目标

## 1.1 现有技术基础

当前系统已经具备基于 Tri-Dexel 的材料去除仿真能力。

现有技术路线：

1. 将初始毛坯转换为 Tri-Dexel 体积表示。
2. 建立 X、Y、Z 三个方向的 Dexel 数据。
3. 根据刀具运动计算刀具与毛坯的空间相交关系。
4. 使用 GPU Depth Testing 执行材料去除。
5. 更新 Dexel 材料区间。
6. 根据 Tri-Dexel 数据重建 IPW 三角网格。
7. 使用 OCCT 或现有图形模块显示切削后的毛坯。

目前存在的主要问题：

- 全局采用固定 Dexel 分辨率，无法根据局部几何复杂度调整精度。
- 为保证局部复杂曲面的加工精度，需要提高整个毛坯的分辨率。
- 高分辨率导致 Dexel 数量、GPU 显存和计算开销明显增加。
- 刀具只在局部区域切削，但当前数据管理方式可能需要处理大量无关区域。
- 薄壁、窄槽、尖角和复杂曲面需要更精细的空间采样。
- 局部网格重建需要处理不同几何区域的连接和边界问题。

## 1.2 开发目标

引入公差驱动的自适应 Tri-Dexel 数据管理机制。

核心原则：

**全局统一管理几何误差，局部动态调整 Dexel 分辨率。**

实现以下能力：

1. 支持毛坯空间分区。
2. 支持不同空间区域使用不同 Dexel 分辨率。
3. 支持刀具接近区域提前细分。
4. 支持切削接触区域动态细分。
5. 支持根据几何复杂度触发细分。
6. 支持 GPU 局部切削更新。
7. 支持局部网格重建。
8. 支持不同分辨率 Block 之间的无缝连接。
9. 支持后续增加自动降级和内存预算管理。

本方案第一版不要求实现自动降级，优先保证细分、切削和重建的正确性。

---

# 2. 总体技术架构

系统采用：

**Sparse Octree + Block + Tri-Dexel + CUDA GPU Depth Testing**

整体架构：

```
AdaptiveTriDexelSystem
│
├── ToleranceManager
│   ├── 全局切削公差
│   ├── 空间分辨率配置
│   ├── 几何误差预算
│   └── 最大细分层级
│
├── AdaptiveBlockTree
│   ├── Sparse Octree
│   ├── Block 创建
│   ├── Block 查询
│   ├── Block 细分
│   └── 邻接关系管理
│
├── DexelBlock
│   ├── X-Dexel
│   ├── Y-Dexel
│   ├── Z-Dexel
│   ├── 材料区间
│   └── 几何误差状态
│
├── RefinementController
│   ├── 刀具距离判定
│   ├── 曲率判定
│   ├── 几何变化判定
│   ├── 拓扑变化判定
│   └── 细分决策
│
├── SweepQuery
│   ├── 刀具扫掠包围体
│   ├── 五轴运动包围体
│   └── 候选 Block 查询
│
├── GPUBlockManager
│   ├── GPU Buffer Pool
│   ├── Block 数据映射
│   ├── GPU 任务队列
│   └── 显存管理
│
├── GPUAdaptiveCutKernel
│   ├── 多分辨率深度测试
│   ├── 材料区间更新
│   └── 切削结果回写
│
├── GeometryErrorEstimator
│   ├── 曲率估计
│   ├── Dexel 深度变化
│   ├── 材料区间拓扑检测
│   └── 几何误差估计
│
├── BlockTransitionBuilder
│   ├── 邻接边界检测
│   ├── 采样协调
│   └── 过渡面生成
│
└── AdaptiveMeshBuilder
    ├── 局部网格提取
    ├── 网格连接
    ├── 法线计算
    └── IPW 更新
```

---

# 3. 全局公差管理系统

## 3.1 公差定义

建立全局公差管理器 ToleranceManager。

需要区分：

- 切削几何公差。
- Dexel 空间采样间距。
- 刀具轨迹离散误差。
- GPU 深度量化误差。
- 表面重建误差。

这些参数不能混为一谈。

定义总误差预算：

```
epsilon_total =
    epsilon_sampling
  + epsilon_trajectory
  + epsilon_depth
  + epsilon_reconstruction
```

其中：


| 参数                      | 含义           |
| ----------------------- | ------------ |
| epsilon\_total          | 总几何误差预算      |
| epsilon\_sampling       | Dexel 空间采样误差 |
| epsilon\_trajectory     | 刀具运动离散误差     |
| epsilon\_depth          | GPU 深度量化误差   |
| epsilon\_reconstruction | 表面重建误差       |


各部分误差预算之和不得超过用户设置的总公差。

对于能够独立证明误差上界的环节，采用保守误差上界相加。不能证明独立性的误差项不得通过简单统计平均抵消。

## 3.2 分辨率定义

采用二分细分策略：

```
h = h0 / pow(2, level);
```

其中：

- h0：基础 Dexel 间距。
- level：当前 Block 细分层级。
- h：当前实际 Dexel 间距。

例如：


| Level | Dexel 间距 |
| ----- | -------- |
| 0     | 0.20 mm  |
| 1     | 0.10 mm  |
| 2     | 0.05 mm  |
| 3     | 0.025 mm |


上述数值仅用于开发测试。

不能直接认为 h 等于几何误差，也不能直接将切削公差转换为 Dexel 间距。

实际分辨率应通过误差验证、基准模型对比和收敛性测试确定。

## 3.3 ToleranceManager 接口

```
struct ToleranceConfig
{
    double cuttingTolerance;

    double samplingErrorBudget;
    double trajectoryErrorBudget;
    double depthErrorBudget;
    double reconstructionErrorBudget;

    double baseDexelSpacing;

    uint32_t maxRefinementLevel;

    uint64_t maxGpuMemoryBytes;
};

class ToleranceManager
{
public:
    void setConfig(const ToleranceConfig& config);

    const ToleranceConfig& config() const;

    double getSpacing(uint32_t level) const;

    bool validateErrorBudget() const;

    uint32_t getMaxRefinementLevel() const;
};
```

要求：

1. 使用 mm 作为统一几何长度单位。
2. 内部计算使用 double 或经过验证的浮点策略。
3. CUDA 计算使用 float 时，需要评估大尺寸毛坯坐标精度。
4. 禁止将不同误差来源混为一个 DexelSpacing 参数。
5. 所有配置支持序列化。

---

# 4. Sparse Octree + Block 空间管理

## 4.1 空间管理结构

采用稀疏八叉树管理毛坯空间。

不要求所有空间都创建 Block。

只有包含初始毛坯材料、需要参与计算或者需要保留边界信息的空间才创建有效节点。

每个叶子节点对应一个 DexelBlock。

建议初始 Block 尺寸采用 16×16×16 mm，具体大小由性能测试决定。

注意：

Block 空间尺寸与 Dexel 采样间距是两个独立参数。

## 4.2 Octree 节点结构

```
struct OctreeNode
{
    AABB bounds;

    uint8_t level;

    bool isLeaf;

    uint32_t childIds[8];

    uint32_t blockId;

    uint32_t parentId;
};
```

需要支持：

```
class AdaptiveBlockTree
{
public:

    void initialize(const AABB& stockBounds);

    DexelBlock* findBlock(
        const Vector3d& position);

    std::vector<DexelBlock*> query(
        const AABB& bounds);

    void subdivide(uint32_t blockId);

    void balanceTree();

    void updateNeighbors();

    std::vector<DexelBlock*> getLeafBlocks();
};
```

## 4.3 2:1 平衡细分

相邻 Block 的细分层级差不能超过 1：

```
abs(levelA - levelB) <= 1
```

当某个 Block 细分时，需要检查相邻 Block。

如果相邻 Block 的层级差超过 1，则递归细分相邻 Block。

必须防止：

- T 型节点。
- 边界裂缝。
- 非流形网格。
- 相邻 Dexel 数据不一致。

第一版要求支持面邻接关系，后续扩展边和角邻接管理。

---

# 5. Tri-Dexel Block 数据结构

## 5.1 基本结构

每个 Block 包含三方向 Dexel：

```
struct DexelInterval
{
    float entry;
    float exit;
};

struct DexelRay
{
    uint32_t intervalOffset;

    uint16_t intervalCount;
};

struct DexelBlock
{
    uint32_t blockId;

    AABB bounds;

    uint8_t level;

    float spacing;

    DexelRayArray dexelX;
    DexelRayArray dexelY;
    DexelRayArray dexelZ;

    BlockState state;

    float geometricError;

    uint64_t lastUpdate;
};
```

建议将材料区间和射线索引分离存储。

CPU 端可以采用连续内存数组。

GPU 端采用 CSR 风格的紧凑布局：

```
RayOffsets[]
IntervalCounts[]
IntervalData[]
```

每条 Dexel 允许存在多个材料区间。

严禁默认每条 Dexel 只有一个材料区间。

## 5.2 Block 状态

```
enum class BlockState
{
    Coarse,
    Refining,
    Fine,
    Cutting,
    Dirty,
    Transition
};
```

状态定义：


| 状态         | 说明        |
| ---------- | --------- |
| Coarse     | 普通低分辨率区域  |
| Refining   | 正在执行细分    |
| Fine       | 高分辨率区域    |
| Cutting    | 正在参与材料去除  |
| Dirty      | 材料状态发生变化  |
| Transition | 正在处理分辨率过渡 |


状态变化必须通过统一接口管理，避免 CPU、GPU 两端状态不一致。

---

# 6. 自适应细分控制器

核心模块：RefinementController。

负责根据刀具位置、局部几何和加工状态判断是否细分。

## 6.1 刀具距离判据

计算 Block 与刀具当前及预测扫掠范围的距离。

不能只使用刀尖位置。

需要考虑：

- 刀具切削部分。
- 刀具整体回转体。
- 刀具姿态变化。
- 刀具运动路径。
- 刀具扫掠体。

建议建立：

```
struct ToolSweep
{
    AABB bounds;

    std::vector<Transform> poses;

    double maxDeviation;
};
```

五轴情况下，扫掠包围体必须覆盖刀具在整个运动段中的可能空间位置。

不能只对起始和结束姿态的 AABB 取并集。

对于旋转较大的运动段，采用姿态自适应细分或保守包围体。

距离判定：

```
bool isNearTool(
    const DexelBlock& block,
    const ToolSweep& sweep);
```

初始策略：

```
远离刀具：保持当前分辨率
接近刀具：预细分
进入扫掠区域：检查几何误差并细分
```

细分优先级由距离和几何误差共同决定。

## 6.2 曲率判据

使用相邻 Dexel 端点估计局部表面变化。

对于局部光滑区域：

```
curvatureError ≈ curvature * h * h / 8
```

如果：

```
curvatureError > samplingErrorBudget
```

则触发细分。

曲率估计可以采用二阶差分：

```
double estimateCurvature(
    double z0,
    double z1,
    double z2,
    double spacing);
```

注意：

曲率估计只适用于局部连续光滑区域。

遇到尖角、边界和材料区间拓扑变化时，不能仅依赖曲率判据。

## 6.3 几何变化判据

对比相邻 Dexel：

- 深度变化。
- 材料区间数量变化。
- 区间长度变化。
- 材料边界变化。
- 局部薄壁。
- 窄槽和孔洞。

如果出现明显的几何变化，应触发细分。

## 6.4 拓扑变化判据

例如：

```
Ray A: 1 个材料区间
Ray B: 2 个材料区间
Ray C: 2 个材料区间
Ray D: 1 个材料区间
```

这可能代表孔洞、槽口或局部材料断开。

应将其视为高优先级细分信号。

## 6.5 统一判定接口

```
struct RefinementResult
{
    bool needRefine;

    uint8_t targetLevel;

    float estimatedError;

    uint32_t reasonFlags;
};

class RefinementController
{
public:

    RefinementResult evaluate(
        const DexelBlock& block,
        const ToolSweep& sweep);

    void executeRefinement(
        DexelBlock& block);

};
```

reasonFlags：

```
enum RefinementReason
{
    ToolProximity = 1 << 0,
    Curvature     = 1 << 1,
    Geometry      = 1 << 2,
    Topology      = 1 << 3,
    ThinWall      = 1 << 4
};
```

必须记录细分原因，方便调试和性能分析。

---

# 7. Block 细分和材料状态继承

这是整个系统最关键的正确性问题之一。

当父 Block 被细分为 8 个子 Block 时，不能简单复制父 Block 的 Dexel 数据。

## 7.1 细分流程

```
Parent Block
    |
    v
生成 8 个子 Block
    |
    v
计算子 Block 空间范围
    |
    v
初始化子 Block Dexel
    |
    v
继承父 Block 材料状态
    |
    v
恢复已有切削边界
    |
    v
检查材料状态一致性
    |
    v
替换父 Block
```

## 7.2 材料状态继承

必须保证：

```
Material(child) ⊆ Material(parent)
```

更准确地说，所有子 Block 的材料状态组合必须与父 Block 当前保存的材料状态一致，不允许恢复已经切除的材料。

禁止：

```
从原始毛坯重新生成子 Block
```

因为这样会使此前已经切除的材料重新出现。

推荐实现：

1. 根据父 Block 当前 Dexel 材料区间恢复子 Block。
2. 对子 Block 的射线重新求交。
3. 对跨越子 Block 边界的射线进行正确裁剪。
4. 保留所有材料区间。
5. 对无法精确恢复的几何区域执行局部重建或细分。
6. 完成体积和区间一致性验证。

如果父 Block 只保存了离散采样数据，细分无法凭空恢复比原采样更精确的历史几何。

因此需要保留必要的历史几何信息，或者在细分前利用原始毛坯和历史刀具扫掠记录重建当前材料状态。

**不得通过插值伪造不存在的高分辨率几何细节。**

---

# 8. GPU 自适应切削计算

## 8.1 总体流程

```
NC 刀位数据
    |
    v
构建 Tool Sweep
    |
    v
Octree 空间查询
    |
    v
获取候选 Block
    |
    v
RefinementController
    |
    v
执行必要的局部细分
    |
    v
生成 GPU Block Task
    |
    v
GPU Depth Testing
    |
    v
更新 Dexel 材料区间
    |
    v
回写 Block 状态
    |
    v
标记 Dirty Block
```

## 8.2 GPU Block 描述符

```
struct GPUBlockDescriptor
{
    uint32_t blockId;

    uint32_t level;

    uint32_t dexelOffsetX;
    uint32_t dexelOffsetY;
    uint32_t dexelOffsetZ;

    uint32_t rayCountX;
    uint32_t rayCountY;
    uint32_t rayCountZ;

    float spacing;

    float3 blockOrigin;
};
```

所有 Block 的 GPU 数据使用统一内存池管理。

不建议每个 Block 单独创建 CUDA Buffer。

## 8.3 GPU 内存管理

采用：

- CUDA Device Memory Pool。
- 连续 Buffer。
- Block Descriptor。
- GPU Task Queue。
- 延迟释放机制。

建议第一版使用 Buffer Pool。

Texture Atlas 可以作为后续优化方案，不要一开始就强制所有 Dexel 数据使用 Texture。

原因是 Tri-Dexel 材料区间属于可变长度数据，Buffer 更容易管理。

## 8.4 GPU Kernel

建议保留现有 GPU 深度测试 Kernel。

通过 Block Descriptor 获取当前 Block 的：

- 空间范围。
- 分辨率。
- Dexel 数据偏移。
- 射线数量。

根据当前 Block 分辨率执行原有材料去除算法。

需要注意：

如果现有深度测试算法采用固定大小的全局投影缓冲区，需要将其改造成支持局部 Block 的独立视口或局部投影区域。

不同分辨率 Block 之间不能直接共享错误的深度坐标映射。

## 8.5 CPU/GPU 任务分工

CPU 负责：

- 空间树管理。
- Block 查询。
- 细分决策。
- GPU 任务组织。
- 材料区间拓扑管理。
- 网格重建调度。

GPU 负责：

- 刀具与局部 Dexel 的深度测试。
- 材料去除计算。
- 局部区间更新。
- 批量几何误差预估。

不要让 GPU 频繁回传大量数据给 CPU。

优先使用 GPU 端批量处理，CPU 只获取必要的 Block 状态和统计信息。

---

# 9. 多分辨率 Block 的边界处理

不同分辨率 Block 之间的连接是必须解决的问题。

例如：

```
Block A: 0.20 mm
Block B: 0.10 mm
Block C: 0.05 mm
```

如果直接将三个区域分别重建网格，容易出现：

- T 型顶点。
- 三角面片裂缝。
- 法线不连续。
- 重叠三角形。
- 非流形边界。

## 9.1 2:1 平衡

相邻 Block 的细分层级差不能超过 1。

## 9.2 共享边界采样

相邻 Block 必须共享一致的边界几何交点。

建议建立统一的 Block Boundary Sampling 数据结构。

## 9.3 Transition Cell

开发专门的过渡面生成模块：

```
class BlockTransitionBuilder
{
public:

    void detectTransitions();

    void collectBoundarySamples();

    void buildTransitionFaces();

    void validateTransitionMesh();
};
```

对于不同分辨率的边界，采用预定义连接模板或者基于统一边界采样的多边形剖分。

不要简单将不同分辨率的三角网格拼接起来。

## 9.4 网格重建范围

每次切削后只重建：

1. 当前 Dirty Block。
2. 与其相邻的必要 Block。
3. 分辨率发生变化的过渡区域。

不允许每次切削都重新重建整个毛坯。

---

# 10. IPW 局部网格重建

继续使用现有 Tri-Dexel 表面重建算法。

不在第一阶段重新开发整个表面重建算法。

需要将现有算法封装为：

```
class AdaptiveMeshBuilder
{
public:

    void markDirtyBlocks(
        const std::vector<uint32_t>& blockIds);

    void rebuildLocalMesh();

    void rebuildTransitionMesh();

    void updateNormals();

    void updateRenderBuffers();
};
```

必须保证：

- Block 局部网格可以独立更新。
- 网格边界不会出现裂缝。
- 不会重复生成内部面。
- 不会出现多余三角形。
- 不会因为局部更新影响其他 Block。
- 不会因为重新细分而丢失已有切削结果。

需要结合已有的四棱柱表面重建问题进行测试，重点检查圆柱壁、平面交线、窄槽边界和多方向面片交叉。

---

# 11. 自动降级机制（第二阶段之后实现）

第一版不实现自动降级。

后续增加 CoarseningController。

## 11.1 降级条件

必须同时满足：

1. 当前区域不在刀具预测扫掠范围内。
2. 局部几何误差满足公差要求。
3. 子 Block 材料区间拓扑一致。
4. 合并不会破坏薄壁、窄槽和小特征。
5. 合并不会恢复已切除材料。
6. 合并不会破坏相邻 Block 的边界连接。

## 11.2 降级流程

```
Fine Block
    |
    v
检查刀具距离
    |
    v
检查几何误差
    |
    v
检查材料拓扑
    |
    v
检查边界一致性
    |
    v
合并 8 个子 Block
    |
    v
生成父 Block 材料状态
    |
    v
误差验证
    |
    v
释放子 Block GPU 内存
```

合并操作必须保守。

不能直接对多个 Dexel 区间取最小起点和最大终点，否则会错误填充已经切出的孔洞和空腔。

---

# 12. 内存和性能优化

## 12.1 内存管理

每个 Block 记录：

- CPU 数据大小。
- GPU 数据大小。
- 当前细分层级。
- 最近使用时间。
- 最近切削时间。
- 是否处于 Dirty 状态。

## 12.2 显存预算

由 ToleranceManager 统一管理显存预算。

当 GPU 显存接近预算：

1. 优先释放已经完成的临时 GPU 任务数据。
2. 释放可重建的缓存。
3. 将不活跃 Block 数据保留在 CPU。
4. 限制新 Block 的细分。
5. 必要时延迟非关键区域的细分。

禁止在显存不足时直接降低已经加工完成区域的材料精度。

## 12.3 性能统计

每帧记录：

```
struct AdaptiveSimulationStats
{
    uint32_t totalBlockCount;

    uint32_t coarseBlockCount;

    uint32_t fineBlockCount;

    uint32_t cuttingBlockCount;

    uint32_t dirtyBlockCount;

    uint64_t cpuMemoryBytes;

    uint64_t gpuMemoryBytes;

    double blockQueryTimeMs;

    double refinementTimeMs;

    double gpuCuttingTimeMs;

    double meshRebuildTimeMs;

    double totalFrameTimeMs;
};
```

通过 Qt 界面增加调试面板，能够实时查看：

- Block 数量。
- 各分辨率 Block 数量。
- GPU 显存占用。
- 当前细分层级。
- 细分耗时。
- 切削耗时。
- 网格重建耗时。

---

# 13. 开发阶段与 Agent 实施任务

必须按阶段开发。

禁止 Agent 一次性重写现有 Tri-Dexel 核心代码。

## Phase 0：现有代码分析

任务：

1. 阅读当前 Tri-Dexel 数据结构。
2. 定位 X/Y/Z Dexel 初始化代码。
3. 定位 GPU 深度测试 Kernel。
4. 定位材料区间更新代码。
5. 定位 IPW 网格重建代码。
6. 定位 NC 刀位数据和五轴刀具变换接口。
7. 确定现有坐标系、单位和内存布局。
8. 输出现有算法调用关系。

交付：

- 当前系统架构文档。
- 关键类和函数清单。
- 可改造模块清单。
- 现有切削算法的回归测试基准。

完成条件：

不修改现有算法，先明确现有代码如何工作。

## Phase 1：Block 空间管理

任务：

1. 实现 AABB 和 Block。
2. 实现基础空间划分。
3. 实现 Sparse Octree。
4. 实现 Block 查询。
5. 实现 Block 邻接关系。
6. 实现 2:1 平衡。
7. 将现有 Tri-Dexel 数据迁移到 Block 容器。

本阶段暂时所有 Block 使用相同 Dexel 分辨率。

完成条件：

- 初始毛坯能够正确划分。
- X/Y/Z 三方向数据正确。
- 切削结果与原有算法一致。
- Block 查询结果正确。
- 不出现材料丢失。

## Phase 2：局部 GPU 切削

任务：

1. 建立 GPUBlockManager。
2. 实现 GPUBlockDescriptor。
3. 实现 GPU Buffer Pool。
4. 将现有 GPU Kernel 改造成局部 Block 调度。
5. 支持只处理刀具扫掠范围内的 Block。
6. 实现 Dirty Block 标记。
7. 实现局部数据回写。

完成条件：

- 未涉及 Block 不参与 GPU 切削计算。
- 切削结果与原有全局算法一致。
- GPU 数据不会越界。
- 多个 Block 并行更新不会产生数据竞争。

## Phase 3：自适应细分

任务：

1. 实现 RefinementController。
2. 实现刀具距离判据。
3. 实现曲率判据。
4. 实现几何变化判据。
5. 实现拓扑变化判据。
6. 实现 Block 八分细分。
7. 实现材料状态继承。
8. 实现细分后的 Dexel 数据重建。
9. 实现细分后的 GPU 数据更新。

完成条件：

- 可以根据不同判据触发细分。
- 细分后不恢复已切除材料。
- 不产生材料区间错误。
- 子 Block 与父 Block 的材料状态满足误差要求。

## Phase 4：多分辨率 GPU 切削

任务：

1. 支持不同 Block 使用不同 Dexel 间距。
2. GPU Kernel 支持多分辨率。
3. 支持不同 Block 的局部投影和深度映射。
4. 支持多分辨率任务批处理。
5. 优化显存分配。
6. 增加 GPU 数据一致性验证。

完成条件：

- 0.20、0.10、0.05、0.025 mm 等测试分辨率能够共存。
- 不同分辨率 Block 能够正确切削。
- 不产生跨 Block 的错误材料去除。
- 与高精度参考模型的几何误差符合配置要求。

## Phase 5：自适应表面重建

任务：

1. 改造现有网格重建接口。
2. 支持局部 Dirty Block 重建。
3. 实现边界采样协调。
4. 实现 Transition Cell。
5. 实现相邻 Block 网格连接。
6. 实现局部网格更新。
7. 验证网格拓扑和法线。

完成条件：

- 不出现明显接缝。
- 不出现重复面片。
- 不出现非流形边界。
- 不出现已有短三角链问题。
- 局部更新不影响其他区域。

## Phase 6：自动降级与内存优化

任务：

1. 实现 CoarseningController。
2. 实现降级误差检查。
3. 实现材料区间拓扑检查。
4. 实现子 Block 合并。
5. 实现 GPU 内存回收。
6. 实现显存预算管理。
7. 实现自适应性能调度。

完成条件：

降级前后材料几何差异满足公差要求，不恢复已切除材料，不丢失加工特征。

---

# 14. 测试方案

必须建立固定测试集。

## 14.1 基础几何测试


| 测试模型    | 测试目标         |
| ------- | ------------ |
| 长方体     | 基础材料区间       |
| 圆柱体     | 曲面采样         |
| 球体      | 多方向 Dexel 交叉 |
| 圆环槽     | 多区间材料        |
| 薄壁      | 特征保留         |
| 窄槽      | 局部高分辨率       |
| 圆柱与平面交线 | 表面重建         |


## 14.2 切削测试


| 测试场景   | 测试目标        |
| ------ | ----------- |
| 三轴平面铣削 | 基础切削正确性     |
| 三轴圆弧铣削 | 曲面重建        |
| 圆柱侧壁铣削 | X/Y/Z 数据一致性 |
| 窄槽加工   | 局部细分        |
| 薄壁加工   | 高精度保留       |
| 五轴曲面加工 | 刀具姿态变化      |
| 五轴连续旋转 | 扫掠包围体正确性    |


## 14.3 对比实验

采用相同毛坯、刀具、刀路和公差要求，对比：


| 方案  | 设置                          |
| --- | --------------------------- |
| A   | 全局 0.20 mm                  |
| B   | 全局 0.10 mm                  |
| C   | 全局 0.05 mm                  |
| D   | 全局 0.025 mm                 |
| E   | 自适应 0.20/0.10/0.05/0.025 mm |


比较：

1. IPW 几何误差。
2. 切削耗时。
3. GPU 显存占用。
4. CPU 内存占用。
5. Block 数量。
6. Dexel 数量。
7. 网格三角形数量。
8. 网格重建耗时。
9. 薄壁和窄槽特征保留情况。

参考模型建议采用高精度离线计算结果，并通过多级分辨率收敛实验验证。

不能仅以三角网格视觉效果作为正确性依据。

## 14.4 误差验证

建议采用：

- 双向点到三角网格距离。
- Hausdorff 距离。
- 局部最大误差。
- 材料体积差。
- 材料区间一致性。
- 特征尺寸偏差。

需要区分：

- 采样误差。
- 切削误差。
- 网格重建误差。
- 总体 IPW 几何误差。

---

# 15. Agent 开发约束

以下要求必须遵守：

1. 使用 C++17。
2. 保留现有 CUDA 材料去除算法。
3. 不允许未经分析就重构原有 Tri-Dexel 核心。
4. 新模块采用独立类和清晰接口。
5. 优先使用现有项目的 AABB、Vector、Transform 等数据结构。
6. 不重复实现已有的数学和几何功能。
7. GPU 数据采用连续内存管理。
8. 所有 Block 使用统一空间坐标系。
9. X/Y/Z 三方向初版保持同步分辨率。
10. 材料区间必须支持多个区间。
11. 所有细分和合并必须保证材料状态正确。
12. 所有五轴刀具扫掠查询必须考虑姿态变化。
13. 网格重建必须支持局部更新。
14. 不允许通过降低几何精度掩盖材料状态错误。
15. 每个 Phase 完成后必须编译、运行并执行测试。
16. 不允许在没有测试依据的情况下声称满足指定公差。
17. 不允许一次性删除或替换现有可工作的算法。

每个阶段交付：

- 源代码。
- CMake 构建配置。
- 单元测试。
- 集成测试。
- 性能统计。
- 技术实现说明。
- 已知问题列表。

---

# 16. 最终验收目标

最终系统需要实现：

1. 毛坯空间稀疏分区。
2. Block 多分辨率管理。
3. 公差驱动的动态细分。
4. 五轴刀具扫掠区域查询。
5. GPU 局部材料去除。
6. 多区间 Dexel 正确更新。
7. 多分辨率表面重建。
8. IPW 局部网格更新。
9. 自动降级。
10. GPU 显存预算管理。
11. 几何误差监测。
12. 仿真过程性能统计。

最终目标：

**建立一种几何精度可控、空间分辨率可变、GPU 局部更新、支持五轴复杂加工的自适应 Tri-Dexel 材料去除仿真系统。**

重点不是让所有区域都达到最高精度，而是让有限的计算资源集中在真正影响加工几何精度的区域。