# Tri-Dexel 统一边界拓扑驱动的混合表面重建算法
## 面向动态铣削仿真的 C++ 实现技术方案

**版本：** V1.0  
**技术基础：** Tri-Dexel + 四棱柱重建 + Data Regularization + Boundary Loop Extraction + Normal Refinement  
**核心目标：** 解决动态切削后圆弧边界面片短链、圆柱壁 X/Y 方向面片交叉、局部网格裂缝、重复面片及 T-Junction 等问题。

---

# 1. 项目背景与问题定义

## 1.1 当前系统

系统使用 Tri-Dexel 表示加工毛坯，分别维护 X、Y、Z 三个正交方向的 Dexel 数据。

每条 Dexel 包含一个或多个材料区间，每个材料区间由两个端点描述。端点保存空间位置及其他属性，例如法向量。

当前采用四棱柱法将 Tri-Dexel 转换为三角面片：

1. 获取相邻 Dexel 的材料区间端点。
2. 组合端点形成四棱柱。
3. 将四棱柱表面转换为三角面片。
4. 合并各区域生成的 Mesh。
5. 更新 OpenGL 显示模型。

## 1.2 当前存在的问题

### 问题 A：圆弧边界短链

在三轴铣削三角形、圆弧和口袋等区域：

- 相邻 Dexel 的材料区间发生缩短。
- 部分 Dexel 端点被切除。
- 四棱柱的四个端点不再完整。
- 原有四棱柱算法无法生成完整的三角面片。

典型表现：

- 切削壁面上边与毛坯上平面的交界出现短链。
- 切削壁面下边与切削底面的交界出现短链。
- 圆弧侧壁出现不连续三角面片。

### 问题 B：X/Y 方向面片交叉

三轴铣削圆形区域时：

- X、Y 两组 Dexel 都能检测到同一圆柱壁的边界。
- 如果两组数据分别构建四棱柱面片，就可能重复描述同一实际表面。
- 两组离散重建的几何位置不同，产生重叠、穿透和交叉。

典型位置包括圆周 45°、70°、135°附近，但实际位置与网格间距、圆柱半径、采样相位和端点计算方式有关。

### 问题 C：网格拓扑不一致

- 相邻四棱柱生成的共享顶点坐标不完全相同。
- 一个区域生成完整边，另一区域将其分成多段。
- 出现 T-Junction。
- 同一条几何边出现多个顶点 ID。
- 最终 Mesh 可能存在非流形边和裂缝。

## 1.3 设计目标

新算法必须满足：

1. 正常区域继续支持四棱柱快速重建。
2. 部分端点缺失时，能够从 Tri-Dexel 数据重新提取局部边界。
3. X/Y/Z 三组 Dexel 必须共同参与边界判定，不允许独立生成重叠表面。
4. 圆弧边界和曲面交界处保持连续。
5. 同一个几何边界交点在整个网格中只能有一个顶点 ID。
6. 相邻单元共享边界必须一致。
7. 最终闭合实体的 Mesh 满足 Watertight 和 Manifold 要求。
8. 支持动态切削后的局部重建，不能每次重新计算整个毛坯。

---

# 2. 总体算法架构

采用四棱柱快速重建与统一边界环重建相结合的混合算法。

```text
Tri-Dexel Dynamic Model
          |
          v
  Material State Snapshot
          |
          v
  Local Dirty Region Detection
          |
          v
  Tri-Dexel Data Regularization
          |
          v
  Boundary Grid Cell Detection
          |
          v
  +-----------------------------+
  |  Cell Reconstruction Mode   |
  +-----------------------------+
          |
          +---------------------------+
          |                           |
          v                           v
  Regular Pillar Cell          Irregular Boundary Cell
          |                           |
          v                           v
  Four-Pillar Fast Path        Boundary Loop Extraction
          |                           |
          |                           v
          |                    Normal Refinement
          |                           |
          |                           v
          |                    Local Triangulation
          |                           |
          +-------------+-------------+
                        |
                        v
               Boundary Stitching
                        |
                        v
               Topology Validation
                        |
                        v
                Local Mesh Update
                        |
                        v
                  OpenGL Display
```

## 2.1 最重要的架构原则

四棱柱法和边界环算法不能对同一个空间单元重复生成表面。

必须在单元级别建立唯一重建模式：

```cpp
enum class ReconstructionMode
{
    None,
    PillarFastPath,
    BoundaryLoop
};
```

每个边界单元在一个 Mesh 更新周期内只能选择一种模式。

建议：

- 正常、拓扑明确的单元：PillarFastPath。
- 端点缺失、区间变化、拓扑不明确的单元：BoundaryLoop。
- 共享边拓扑不一致的单元：强制 BoundaryLoop。

需要注意：四棱柱快速路径必须使用统一的边界交点和共享顶点缓存。不能保留原来各方向独立生成顶点、独立拼接的方式。

V1.0 初期应先以 BoundaryLoop 作为正确性基准，验证通过后再逐步启用 PillarFastPath。

---

# 3. 核心数据结构

以下结构为建议实现，允许根据现有项目调整，但不能丢失关键语义。

## 3.1 Tri-Dexel 节点

```cpp
struct DexelNode
{
    double t;                  // 沿 Dexel 方向的位置
    Eigen::Vector3d normal;    // 节点表面法向量

    uint32_t flags;
};
```

## 3.2 Dexel 材料区间

```cpp
struct DexelInterval
{
    DexelNode lower;
    DexelNode upper;

    uint32_t intervalId;
};
```

同一条 Dexel 可能有多个材料区间，必须使用有序容器保存。

不能假设每条 Dexel 永远只有一个材料区间。

## 3.3 统一网格顶点

```cpp
enum class Occupancy
{
    Unknown,
    Occupied,
    NonOccupied
};

struct GridVertex
{
    Eigen::Vector3i gridIndex;
    Eigen::Vector3d position;

    Occupancy occupancy;

    bool visited;
};
```

网格顶点的 OCCUPIED 状态按照论文中的定义确定：

如果某个 Dexel 材料区间穿过这个网格点，则标记为 OCCUPIED。

如果没有任何材料区间穿过，则标记为 NON-OCCUPIED。

不要把 OCCUPIED 简单理解为网格点周围有材料，而要按照 Dexel 是否穿过该点的规则执行。

## 3.4 统一网格边

每个立方体网格单元有 12 条边。

```cpp
enum class EdgeAxis
{
    X,
    Y,
    Z
};

struct GridEdgeKey
{
    int x;
    int y;
    int z;

    EdgeAxis axis;

    bool operator==(const GridEdgeKey& rhs) const;
};
```

边的方向由网格坐标确定，而不是由三角形法向量确定。

建立全局 GridEdgeKey 哈希表。

同一条空间网格边在相邻单元中必须映射到同一个 Key。

## 3.5 边界交点

```cpp
struct BoundaryNode
{
    uint64_t vertexId;

    Eigen::Vector3d position;
    Eigen::Vector3d normal;

    GridEdgeKey edgeKey;

    double edgeParameter;

    uint32_t sourceIntervalId;
};
```

注意：

- 一个交点只能有一个全局 vertexId。
- 同一个交点被多个相邻单元使用时必须共享。
- 不允许各单元独立计算并创建重复顶点。
- 法向量应保留原始 Dexel 节点信息。

## 3.6 网格单元

```cpp
struct GridCell
{
    Eigen::Vector3i index;

    uint8_t occupiedMask;

    ReconstructionMode mode;

    bool isBoundary;
    bool isDirty;
    bool topologyValid;

    std::vector<uint64_t> boundaryVertexIds;

    std::vector<std::vector<uint64_t>> boundaryLoops;
};
```

occupiedMask 使用 8 bit 表示立方体八个顶点的占用状态。

## 3.7 三角网格

```cpp
struct MeshVertex
{
    uint64_t id;
    Eigen::Vector3d position;
    Eigen::Vector3d normal;
};

struct Triangle
{
    uint64_t v0;
    uint64_t v1;
    uint64_t v2;

    uint32_t sourceCellId;
};

struct LocalMesh
{
    std::vector<MeshVertex> vertices;
    std::vector<Triangle> triangles;
};
```

实际项目可以使用现有 Mesh 数据结构，不要求完全替换。

---

# 4. 第一阶段：Tri-Dexel 数据规则化

这是整个算法的基础。

参考 Ren、Zhu、Lee（2008）论文 Section 3，采用 Data Regularization 解决 X/Y/Z 三组 Dexel 的数据不一致。

论文的 Rule I 包括四条规则。

## 4.1 生成 OCCUPIED 网格点

遍历 X、Y、Z 三个方向的全部 Dexel 材料区间。

对每个材料区间，找到其穿过的全部网格点。

将对应网格点标记为 OCCUPIED。

伪代码：

```cpp
for (const auto& family : {X, Y, Z})
{
    for (const Dexel& dexel : family)
    {
        for (const DexelInterval& interval : dexel.intervals)
        {
            for (const GridPoint& point :
                 GetGridPointsOnInterval(interval))
            {
                MarkOccupied(point);
            }
        }
    }
}
```

注意：

- 网格点必须使用统一整数网格索引。
- 不同方向 Dexel 对同一个网格点的访问必须映射到同一状态。
- 不能使用浮点坐标直接作为哈希键。

## 4.2 Rule 1：两个端点均为 OCCUPIED

如果一条网格边的两个端点均为 OCCUPIED：

- 确保这两个端点之间存在完整网格边。
- 对应的部分 Dexel 边按论文规则进行一致性处理。
- 在端点附近增加长度为 rho 的短延伸。

论文中的目的，是消除 OCCUPIED 状态与部分网格边之间的不一致。

## 4.3 Rule 2：两个端点均为 NON-OCCUPIED

如果两个端点均为 NON-OCCUPIED：

- 删除该网格边上不应存在的部分 Dexel 线段。

## 4.4 Rule 3：单个 OCCUPIED 网格点

当网格点为 OCCUPIED 时：

- 在 X、Y、Z 三个方向分别增加长度为 rho 的短线段。
- 避免 Dexel 恰好终止于网格点，导致退化三角形。

rho 不应采用任意大值。

建议：

```cpp
rho = min(rhoMax, relativeFactor * gridSpacing);
```

rhoMax 和 relativeFactor 必须通过网格分辨率测试确定。

rho 只作用于表面重建的临时规则化数据，不允许修改真实材料去除状态。

## 4.5 Rule 4：不经过任何网格点的孤立部分线段

如果某条网格边上存在不经过任何网格点的孤立部分线段：

- 将其从规则化的临时模型中删除。
- 同时记录删除原因和所在单元，便于调试。

## 4.6 规则化数据与真实毛坯分离

必须实现两个数据层：

```cpp
struct TriDexelModel
{
    // 真实材料状态，切削算法使用
};

struct RegularizedTriDexelView
{
    // 临时表面重建数据
};
```

严禁将 rho 延伸、边界连接补全等操作写回真实 Tri-Dexel 材料数据。

否则会影响后续刀具布尔运算和材料去除结果。

## 4.7 规则化结果检查

规则化完成后检查：

1. 同一网格边是否存在多个不一致的材料描述。
2. 两端 OCCUPIED 的网格边是否为完整边。
3. 两端 NON-OCCUPIED 的网格边是否不存在不合理线段。
4. 是否仍然存在不经过任何网格点的孤立线段。

论文提出的三个最终性质必须满足：

- OCCUPIED-OCCUPIED：完整网格边。
- NON-OCCUPIED-NON-OCCUPIED：不存在该网格边。
- 每条网格边最多存在一个规则化 Dexel 线段。

如果规则化后仍有冲突，记录异常，不要直接继续三角剖分。

---

# 5. 第二阶段：边界网格单元检测

论文将网格单元分为：

- Inner Grid Cell：内部单元。
- Boundary Grid Cell：边界单元。

内部单元的 12 条边均为 Full Grid Edge。

边界单元需要进一步分析 OCCUPIED 和 NON-OCCUPIED 网格点的关系。

## 5.1 立方体 8 个顶点编号

使用固定编号：

```text
          7---------6
         /|        /|
        4---------5 |
        | |       | |
        | 3-------|-2
        |/        |/
        0---------1
```

邻接关系必须固定：

```cpp
const int neighbors[8][3] =
{
    {1, 4, 2},
    {0, 3, 5},
    {0, 6, 3},
    {1, 2, 7},
    {0, 5, 6},
    {1, 7, 4},
    {2, 4, 7},
    {3, 6, 5}
};
```

该邻接关系对应论文 Fig.3 和 Algorithm II。

## 5.2 单元分类

```cpp
void ClassifyCell(GridCell& cell)
{
    int occupiedCount = CountOccupied(cell.occupiedMask);

    if (occupiedCount == 0 || occupiedCount == 8)
    {
        cell.isBoundary = false;
        return;
    }

    cell.isBoundary = true;
}
```

实际实现还必须检查 12 条边的规则化状态。

不能只依赖 occupiedMask。

特别是以下情况：

- 八个角点状态相同，但网格边存在不一致线段。
- 某条边存在多个候选交点。
- 相邻单元的边界数据不一致。

都应进入异常处理路径。

---

# 6. 第三阶段：统一边界交点提取

这是解决 X/Y 面片交叉的核心。

## 6.1 取消 X/Y/Z 独立表面生成

旧方式：

```text
X-Dexel -> X Mesh
Y-Dexel -> Y Mesh
Z-Dexel -> Z Mesh

X Mesh + Y Mesh + Z Mesh
             |
             v
         Merge Mesh
```

新方式：

```text
X-Dexel ----+
Y-Dexel ----+--> Unified Grid Edge Data
Z-Dexel ----+             |
                           v
                  Unified Boundary Nodes
                           |
                           v
                   Unified Surface Mesh
```

每个方向只提供其对应方向网格边上的 Dexel 数据。

X/Y/Z 三组数据不再分别输出完整的表面三角形。

## 6.2 12 条网格边的唯一归属

每个立方体单元的 12 条边分为：

- 4 条 X 方向边。
- 4 条 Y 方向边。
- 4 条 Z 方向边。

每条边具有唯一的 GridEdgeKey。

例如：

```cpp
GridEdgeKey MakeEdgeKey(
    int x, int y, int z,
    EdgeAxis axis);
```

所有相邻单元都必须通过相同 Key 查询边界交点。

不能因为一个交点同时被 X、Y 两组数据观察到，就分别创建两个交点。

## 6.3 交点生成

对于一条网格边：

```cpp
std::vector<BoundaryNode> GetBoundaryNodes(
    const GridEdgeKey& edge);
```

从对应方向的规则化 Dexel 数据中提取交点。

对于普通的单个交点：

\[
P=P_0+t(P_1-P_0)
\]

其中：

\[
0\leq t\leq 1
\]

t 是交点在网格边上的归一化参数。

如果当前规则化模型保证该网格边最多有一个有效 Dexel 线段，则按照该规则提取唯一交点。

如果一个边上存在多个候选交点，不能随意选择第一个，必须回到规则化和材料区间一致性检查。

## 6.4 交点全局缓存

```cpp
class BoundaryVertexCache
{
public:
    uint64_t GetOrCreate(
        const GridEdgeKey& key,
        double parameter,
        const Eigen::Vector3d& position,
        const Eigen::Vector3d& normal);

private:
    std::unordered_map<GridEdgeKey,
                       std::vector<BoundaryNode>> cache;
};
```

缓存键必须基于统一网格边和规范化交点参数。

建议在同一网格边上按 parameter 排序，并对数值误差范围内的重复交点进行归并。

不能仅使用 XYZ 浮点坐标作为唯一键。

## 6.5 X/Y 圆柱壁交叉问题的处理原理

圆柱壁在 X、Y 方向都有 Dexel 数据。

但最终表面不再由 X Mesh 和 Y Mesh 两套三角形分别生成。

而是：

1. X 方向数据提供 X 向网格边上的交点。
2. Y 方向数据提供 Y 向网格边上的交点。
3. Z 方向数据提供 Z 向网格边上的交点。
4. 三组交点进入同一个 GridCell。
5. 通过统一边界拓扑确定面片连接关系。
6. 最终每个边界区域只生成一套三角面片。

因此不需要在 45°、70°、135°位置设计角度阈值或方向切换规则。

不能通过简单的：

```cpp
abs(nx) > abs(ny)
```

来解决表面重复问题。

法向量不负责决定 X/Y 表面所有权。

---

# 7. 第四阶段：Boundary Loop Extraction

参考论文 Section 4.1 的 Flood Search。

## 7.1 核心思想

对于一个边界网格单元：

- 从一个 NON-OCCUPIED 网格顶点开始。
- 按照立方体顶点邻接关系执行 DFS。
- 遇到 OCCUPIED 邻接顶点时，提取这条网格边上的 BoundaryNode。
- 遇到未访问的 NON-OCCUPIED 顶点时，继续搜索。
- 直到所有 NON-OCCUPIED 顶点都被访问。

得到边界节点集合。

一个单元可能产生多个边界环。

不能假设每个单元只有一个边界环。

## 7.2 基础 DFS

```cpp
void FloodSearch(
    int vertexId,
    const GridCell& cell,
    std::array<bool, 8>& visited,
    std::vector<BoundaryNode>& boundaryNodes)
{
    visited[vertexId] = true;

    for (int neighbor : neighbors[vertexId])
    {
        if (IsOccupied(cell, neighbor))
        {
            auto node = FindBoundaryNode(
                cell,
                vertexId,
                neighbor);

            if (node.has_value())
            {
                boundaryNodes.push_back(*node);
            }
        }
        else if (!visited[neighbor])
        {
            FloodSearch(
                neighbor,
                cell,
                visited,
                boundaryNodes);
        }
    }
}
```

外层遍历：

```cpp
for (int i = 0; i < 8; ++i)
{
    if (!IsOccupied(cell, i) && !visited[i])
    {
        std::vector<BoundaryNode> loopNodes;

        FloodSearch(
            i,
            cell,
            visited,
            loopNodes);

        if (!loopNodes.empty())
        {
            ProcessBoundaryComponent(loopNodes);
        }
    }
}
```

以上是论文 DFS 的基本思想。

## 7.3 重要的工程增强：不能直接把 DFS 输出当作最终多边形顺序

论文中的 DFS 过程用于构建初始边界节点环。

工程实现还需要保证节点顺序真正构成闭合多边形。

建议增加一个边界邻接图：

```cpp
struct BoundaryGraph
{
    std::vector<BoundaryNode> nodes;

    std::vector<std::vector<int>> adjacency;
};
```

构图方式：

1. 将网格边上的 BoundaryNode 作为图节点。
2. 根据单元的网格面及材料内外状态，确定相邻交点的连接关系。
3. 对每个连通分量进行闭环追踪。
4. 检查闭环是否闭合。
5. 检查每个边界节点在环中的度数。

正常简单闭环要求：

```text
每个环节点的度数 = 2
```

如果出现：

- 度数为 1：存在短链或未闭合边界。
- 度数大于 2：存在拓扑歧义或错误连接。
- 两个不相连区域被连在一起：连接关系错误。

必须将该单元标记为 TopologyInvalid，进入异常处理。

### 7.4 面歧义处理

单纯使用八个角点的二值占用状态，可能出现多个不同拓扑构型对应相同 corner mask 的情况。

因此，遇到单元某个面上四角呈对角交替状态时，不能任意连接两个交点。

建议：

1. 优先读取该面的对应 Dexel 区间信息。
2. 判断面内材料连通关系。
3. 如果现有 Dexel 信息仍不足以唯一确定连接关系，使用一致的 Asymptotic Decider 或细分采样辅助判定。
4. 将判定结果缓存到共享网格面，保证相邻单元采用同一个决定。

这是对论文基础 DFS 的工程增强，不能把它误认为论文原文已经完整解决了所有 Marching Cubes 歧义构型。

---

# 8. 第五阶段：Boundary Loop Refinement

参考论文 Section 4.2。

目标是利用 Dexel 节点保存的法向量，恢复圆弧、锐边和尖点等几何特征。

## 8.1 相邻节点中间点

假设边界环中有相邻节点 A、B：

- A 的坐标为 pA，法向量为 nA。
- B 的坐标为 pB，法向量为 nB。

构造三个平面：

1. 当前网格单元的参考底面。
2. 经过 A、法向量为 nA 的平面。
3. 经过 B、法向量为 nB 的平面。

方程：

\[
\begin{cases}
n_0\cdot(x-p_0)=0\\
n_A\cdot(x-p_A)=0\\
n_B\cdot(x-p_B)=0
\end{cases}
\]

求解得到候选点 E。

## 8.2 中间点有效性判断

候选点 E 必须同时满足：

1. E 位于当前网格单元内部或允许的边界容差范围内。
2. E 到 AB 的距离大于 epsilon。
3. 三平面求交矩阵具有足够好的数值条件。
4. E 不与已有顶点重复。
5. 不会造成局部三角形翻转。

如果矩阵接近奇异：

- 不要强行求逆。
- 使用带条件数判断的线性求解。
- 舍弃不可靠的中间点。

论文使用单元内判断和到 AB 距离阈值 epsilon 判断有效性。

## 8.3 Apex Vertex

如果细化过程中产生至少三个有效中间点：

- 取参与这些中间点计算的三个不重复原始边界节点。
- 构造三个法向平面。
- 求三个平面的交点。
- 如果交点位于当前网格单元内部，则作为候选 Apex Vertex。

凸形和凹形特征都需要支持。

注意：

论文提出的是几何特征恢复方法，不意味着所有圆弧表面都必须插入 Apex Vertex。

只有满足几何和数值条件时才添加。

## 8.4 圆弧表面精度

对于你的圆柱壁和圆弧切削区域：

- 保留原始 Dexel 交点。
- 根据法向量计算有效中间点。
- 对高曲率区域适当增加采样。
- 控制局部三角形最大边长和法向变化角。

建议设置：

```cpp
struct RefinementConfig
{
    double epsilon;
    double maxConditionNumber;
    double maxNormalAngle;
    double maxEdgeLength;
};
```

这些参数应通过网格分辨率和加工模型进行标定，不能直接写死。

---

# 9. 第六阶段：局部三角剖分

边界环提取后，不能简单地把环中所有点按距离排序后扇形剖分。

必须保持原始环的拓扑顺序。

## 9.1 基本流程

```text
Boundary Loop
      |
      v
Remove Duplicate Nodes
      |
      v
Check Loop Closure
      |
      v
Determine Orientation
      |
      v
Add Valid Refinement Points
      |
      v
Constrained Polygon Triangulation
      |
      v
Validate Triangle Orientation
      |
      v
Output Local Triangles
```

## 9.2 三角剖分规则

建议使用受约束多边形三角剖分：

- 保持原始边界环。
- 不允许三角形跨越边界。
- 不允许引入环外顶点。
- 不允许三角形自相交。
- 支持凹多边形。
- 支持一个单元中多个独立环。

如果一个单元有多个环：

必须先判断环之间的空间关系。

不能把两个不连通的环强行合并成一个多边形。

## 9.3 法向量方向

每个三角形生成后计算：

\[
n_t=(P_1-P_0)\times(P_2-P_0)
\]

利用对应 Dexel 节点法向量确定三角形绕序。

如果：

\[
n_t\cdot n_{\text{expected}}<0
\]

则交换两个顶点。

其中 expected normal 应按照实体外法向量约定统一确定。

不能直接把所有 Dexel 法向量不加判断地平均，因为圆柱壁两侧、锐边交界处可能属于不同表面。

---

# 10. 第七阶段：四棱柱快速重建与边界环算法融合

这是保证重建效率的关键。

## 10.1 正常单元快速路径

对于以下条件全部满足的单元：

- 四棱柱端点完整。
- 对应 Dexel 区间拓扑一致。
- 共享网格边交点已通过统一缓存。
- 面片边界与统一边界拓扑一致。
- 没有重复表面。
- 没有 T-Junction 风险。

允许使用四棱柱法快速生成三角形。

## 10.2 异常单元进入边界环路径

以下情况强制进入 BoundaryLoop：

- 有效端点数量不足。
- 相邻 Dexel 区间数量发生变化。
- 区间发生分裂、合并或完全消失。
- X/Y/Z 数据存在不一致。
- 同一表面存在重复生成风险。
- 四棱柱面片生成后出现非流形边。
- 邻接单元的共享边界无法匹配。

## 10.3 模式切换必须考虑邻接单元

假设单元 A 使用 PillarFastPath，单元 B 使用 BoundaryLoop。

两者共享一条边。

必须保证两者使用相同的边界顶点序列。

如果 BoundaryLoop 在共享边上插入了中间点 M，而 PillarFastPath 仍然使用完整 AB：

```text
A: A -------- B

B: A ---- M -- B
```

会出现 T-Junction。

解决方案：

1. 统一边界交点缓存。
2. 将共享边上的所有分割点同步给相邻单元。
3. 对 PillarFastPath 进行局部边细分。
4. 如果无法同步，邻接单元一起切换到 BoundaryLoop。

因此，重建模式切换不能只在单个单元独立执行。

建议以连通异常区域为单位进行模式分组。

## 10.4 V1.0 的实施顺序

第一版不要同时实现全部优化。

推荐：

阶段 A：所有 BoundaryGridCell 使用 BoundaryLoop，验证拓扑正确性。

阶段 B：正常内部区域不生成 Mesh，只生成必要的边界单元。

阶段 C：引入 PillarFastPath，并与 BoundaryLoop 结果逐项比较。

阶段 D：根据邻接边界兼容性决定是否允许快速路径。

这样更容易定位问题。

---

# 11. 第八阶段：全局拼接与拓扑修复

局部三角剖分完成后，需要进行统一 Mesh 拼接。

## 11.1 顶点共享

所有局部单元都必须通过全局 VertexCache 获取顶点 ID。

不能采用：

```cpp
vertices.push_back(position);
```

作为每个单元独立创建顶点的唯一方式。

必须先查缓存，再决定是否创建。

## 11.2 边邻接统计

构造无向边 Key：

```cpp
struct MeshEdgeKey
{
    uint64_t minVertexId;
    uint64_t maxVertexId;
};
```

遍历全部三角形，统计每条边的相邻三角形数量。

对于闭合、无缺陷的二维流形表面：

```text
边邻接三角形数量 = 2
```

对于开放表面：

```text
边邻接三角形数量 = 1
```

如果是闭合毛坯，最终不允许出现数量为 1 的边。

如果：

```text
边邻接三角形数量 > 2
```

说明出现非流形边。

## 11.3 T-Junction 检查

对每条 Mesh 边 AB：

- 检查是否存在其他 Mesh 顶点 M 位于 AB 内部。
- 如果存在，检查另一侧是否也使用相同的边分割。
- 如果不一致，执行共享边细分。

不能简单地通过顶点焊接消除 T-Junction。

## 11.4 自相交检测

对局部三角形构建 AABB。

使用 BVH 查询可能相交的三角形对。

对候选三角形进行精确三角形相交测试。

需要排除：

- 共享顶点的正常相邻三角形。
- 共享边的正常相邻三角形。

重点检查：

- 非邻接三角形相交。
- X/Y 两组旧算法产生的重复或穿透面片。
- 局部拼接产生的翻转三角形。

---

# 12. 第九阶段：动态切削与局部更新

新算法不能因为局部切削就重新生成整个毛坯 Mesh。

## 12.1 Dirty Region

刀具每次切削后，首先得到材料去除影响范围。

对受影响的 Dexel 网格索引建立 Dirty Region。

由于边界提取依赖相邻单元，应在实际改变区域外扩一层网格单元。

如果需要跨单元共享边修复，则继续扩展至相邻边界拓扑稳定为止。

## 12.2 局部重建

```cpp
void UpdateSurfaceMesh(const DirtyRegion& region)
{
    auto cells = ExpandDirtyCells(region);

    auto snapshot = BuildLocalTriDexelSnapshot(cells);

    auto regularized = RegularizeLocal(snapshot);

    auto boundaryCells = FindBoundaryCells(regularized);

    for (auto& cell : boundaryCells)
    {
        if (CanUsePillarFastPath(cell))
        {
            RebuildWithPillar(cell);
        }
        else
        {
            RebuildWithBoundaryLoop(cell);
        }
    }

    StitchNeighborCells(cells);

    ValidateLocalTopology(cells);

    CommitMeshUpdate(cells);
}
```

## 12.3 旧 Mesh 删除

局部重建前：

1. 找到 Dirty Region 关联的旧三角形。
2. 删除旧三角形。
3. 保留未受影响区域。
4. 生成新局部 Mesh。
5. 重新建立受影响边界的顶点和边邻接关系。

不要直接清空整个 Mesh。

## 12.4 拓扑变化扩大区域

如果局部重建后发现：

- 相邻单元共享边不一致。
- 存在 T-Junction。
- 边界环没有闭合。
- 存在非流形边。

则扩大 Dirty Region，重新重建相关单元。

扩大范围必须有上限，超过上限时可以退化为重建整个连通边界区域，并记录原因。

---

# 13. 第十阶段：建议的 C++ 模块划分

```text
SurfaceReconstruction/
|
|-- TriDexelSnapshot.h
|-- TriDexelSnapshot.cpp
|
|-- DataRegularization.h
|-- DataRegularization.cpp
|
|-- GridTopology.h
|-- GridTopology.cpp
|
|-- BoundaryVertexCache.h
|-- BoundaryVertexCache.cpp
|
|-- BoundaryCellDetector.h
|-- BoundaryCellDetector.cpp
|
|-- BoundaryLoopExtractor.h
|-- BoundaryLoopExtractor.cpp
|
|-- BoundaryRefinement.h
|-- BoundaryRefinement.cpp
|
|-- PolygonTriangulator.h
|-- PolygonTriangulator.cpp
|
|-- PillarFastPath.h
|-- PillarFastPath.cpp
|
|-- MeshStitcher.h
|-- MeshStitcher.cpp
|
|-- MeshValidator.h
|-- MeshValidator.cpp
|
|-- IncrementalMeshUpdater.h
|-- IncrementalMeshUpdater.cpp
```

建议接口：

```cpp
class SurfaceReconstructor
{
public:
    void Initialize(const TriDexelModel& model);

    void Update(
        const TriDexelModel& model,
        const DirtyRegion& dirtyRegion);

    const Mesh& GetMesh() const;

private:
    void BuildSnapshot();

    void Regularize();

    void DetectBoundaryCells();

    void ExtractBoundaryLoops();

    void RefineBoundaryLoops();

    void RebuildPillarCells();

    void RebuildBoundaryCells();

    void StitchMeshes();

    void ValidateMesh();

private:
    BoundaryVertexCache vertexCache;

    RegularizedTriDexelView regularizedView;

    std::vector<GridCell> cells;

    Mesh mesh;
};
```

模块必须与真实材料去除算法解耦。

表面重建只能读取 Tri-Dexel 状态，不能修改实际材料区间。

---

# 14. 第十一阶段：测试用例

必须先建立专门测试集，不要只通过复杂零件观察结果。

## Test 1：圆柱外表面

参数：

- Z 轴为圆柱轴线。
- X/Y 平面为圆截面。
- 圆柱半径 R。
- 使用不同网格间距和不同网格原点偏移。

测试目标：

- 45°、70°、135°附近不允许 X/Y 重复面片。
- 圆柱壁保持连续。
- 不出现穿透三角形。
- 网格闭合。

## Test 2：圆形铣削内腔

模拟三轴圆形铣削：

- 圆柱形内腔。
- 垂直壁面。
- 水平底面。
- 壁面与底面的交界。

测试目标：

- 壁面和底面连接连续。
- 不出现底部短链。
- 不出现侧壁重复面。
- 不产生非流形边。

## Test 3：圆弧三角形切削

复现用户提供的案例：

- 三角形铣削区域。
- 圆弧转角。
- 上平面、垂直壁面和底面。
- 部分 Dexel 端点被切除。

测试目标：

- 上边缘无短链。
- 下边缘无短链。
- 圆弧表面连续。
- 凹凸转角连接正确。

## Test 4：Dexel 区间分裂

构造同一条 Dexel 上材料区间数量变化的情况。

测试目标：

- 支持多个区间。
- 不错误合并两个材料区域。
- 不生成错误封口。
- 多个边界环可以正确提取。

## Test 5：刀具连续切削

连续执行多次刀具位置更新：

```text
Initial Stock
    |
Tool Position 1
    |
Tool Position 2
    |
Tool Position 3
    |
Tool Position 4
```

测试目标：

- 局部 Mesh 正确更新。
- 未切削区域不发生不必要变化。
- 不积累重复顶点和退化三角形。
- Dirty Region 外扩后仍能保持拓扑连续。

## Test 6：随机网格相位

同一个圆柱模型，改变网格原点：

```text
Offset = (0.0, 0.0, 0.0)
Offset = (0.2δ, 0.3δ, 0.1δ)
Offset = (0.5δ, 0.5δ, 0.5δ)
```

测试目标：

- 不依赖特定网格对齐位置。
- 不在特定角度产生系统性面片交叉。
- 不因为 Dexel 端点恰好落在网格节点上而出现退化三角形。

---

# 15. 第十二阶段：验收标准

## 几何正确性

- 圆柱壁没有重复表面。
- 切削上边缘、下边缘没有短链。
- 相邻三角形没有异常穿插。
- 圆弧边界保持连续。
- 材料去除结果与原始 Tri-Dexel 状态一致。

## 拓扑正确性

对于闭合毛坯：

- 所有边均有两个相邻三角形。
- 无非流形边。
- 无 T-Junction。
- 无重复面片。
- 无孤立顶点。
- 无自相交。
- 法向量方向一致。

## 动态更新性能

记录：

- 每次更新 Dirty Cell 数量。
- 四棱柱快速重建单元数量。
- BoundaryLoop 重建单元数量。
- 规则化时间。
- 边界环提取时间。
- 三角剖分时间。
- 拼接与拓扑验证时间。
- Mesh 更新总时间。

与原有四棱柱算法比较：

- 正常区域的性能开销。
- 异常区域的重建时间。
- 整体动态仿真帧时间。
- 网格质量变化。

不要只以 FPS 作为性能指标。

---

# 16. Agent 实现要求

开始编码前，必须先阅读现有项目代码，识别：

1. Tri-Dexel 三组数据的实际存储结构。
2. 每条 Dexel 的多个材料区间如何保存。
3. 四棱柱四个端点的具体来源。
4. 现有三角面片的生成和绕序规则。
5. X/Y/Z 三组数据是否分别生成 Mesh。
6. 当前 Mesh 顶点是否有全局共享机制。
7. 切削后如何标记受影响的 Dexel 和网格区域。
8. OpenGL 显示层是否支持局部 Mesh 更新。

不能在不了解现有数据结构的情况下重新编写一套独立 Tri-Dexel 系统。

## 实施顺序

### Phase 1：问题复现与数据诊断

- 复现圆柱 X/Y 交叉。
- 复现三角形圆弧短链。
- 输出 X/Y/Z 三组 Dexel 交点。
- 输出异常单元的 8 个顶点占用状态。
- 输出 12 条网格边及其 Dexel 区间。
- 确定当前异常来自数据不一致还是表面重复生成。

### Phase 2：统一拓扑基础

- 实现 GridVertex。
- 实现 GridEdgeKey。
- 实现 Data Regularization。
- 实现 Boundary Cell Detection。
- 实现全局 BoundaryVertexCache。

完成后必须能够验证 X/Y/Z 数据进入统一边界结构。

### Phase 3：边界环算法

- 实现论文 Algorithm II 的 DFS 基础流程。
- 实现多边界环提取。
- 实现边界邻接图。
- 实现面歧义处理。
- 实现闭环检查。

### Phase 4：几何恢复

- 实现 Normal Refinement。
- 实现中间点求解。
- 实现 Apex Vertex。
- 实现局部三角剖分。

### Phase 5：与四棱柱法融合

- 正常单元使用 PillarFastPath。
- 异常单元使用 BoundaryLoop。
- 实现共享边同步细分。
- 实现模式切换和邻接单元修复。

### Phase 6：动态更新与性能优化

- 实现 Dirty Region。
- 实现局部 Mesh 删除和重建。
- 实现局部拓扑验证。
- 优化缓存和并行计算。

## 强制要求

1. 不允许用简单的顶点焊接代替边界拓扑重建。
2. 不允许对 X/Y/Z 三组 Mesh 直接进行简单合并作为最终方案。
3. 不允许用法向量主导方向选择 X/Y/Z 表面所有权。
4. 不允许只按空间距离排序边界节点。
5. 不允许通过随意补三角形掩盖边界环不闭合。
6. 不允许修改真实 Tri-Dexel 材料状态来实现表面修复。
7. 不允许为解决短链而对全局 Mesh 无条件重新三角剖分。
8. 必须提供每个阶段的单元测试和可视化调试输出。
9. 必须保留原四棱柱算法作为性能基线。
10. 必须使用实际项目的网格坐标、Dexel 区间和法向量约定，不能擅自改变坐标系。

**最终交付：**

- 可编译的 C++ 实现。
- 原四棱柱与新边界环算法的切换配置。
- 圆柱、圆形内腔、圆弧三角形三个测试案例。
- Mesh 拓扑验证工具。
- 算法耗时统计。
- 调试可视化：X/Y/Z 边界交点、异常单元、边界环、法向量、最终三角面片。