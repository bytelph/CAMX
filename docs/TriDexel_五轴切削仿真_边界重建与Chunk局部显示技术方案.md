# 五轴铣削仿真技术方案：Tri-Dexel + GPU 扫掠深度采样 + 边界表面重建 + Chunk 局部显示

**文档用途：** 作为代码 Agent 的工程实现规格，指导其阅读现有工程、设计模块、实现算法、编写测试并逐阶段交付。  
**目标技术栈：** C++17、Qt、OpenGL 4.x、GLSL、Eigen；可选 OCCT AIS 用于机床、刀具、夹具等 CAD 对象显示。  
**核心决策：** Tri-Dexel 是唯一材料几何真值；不把完整毛坯转换成 Voxel；只从 Tri-Dexel 边界重建表面网格，并按三维 Chunk 局部更新 GPU 显示缓存。

---

# 1. 目标、范围和设计原则

## 1.1 目标

开发一个适用于三轴和五轴铣削的动态材料去除与毛坯显示模块，要求：

1. 使用 X/Y/Z 三个正交方向的 Dexel 区间表示工件。
2. 根据相邻 NC 刀位姿生成五轴刀具扫掠体的离散姿态集合。
3. 使用 GPU 并行光栅化/深度缓冲采样扫掠体在 X/Y/Z 三方向上的深度数据。
4. 对回转母线参数化刀具的光栅化深度进行 GPU 解析修正，降低刀具三角面片离散采样误差。
5. 使用 CPU 对 Tri-Dexel 的多区间执行一维布尔差运算。
6. 不保存完整空气体素和内部实体体素；只提取材料边界，生成用于显示的三角网格。
7. 用 Chunk 管理显示网格，只重建实际受影响的局部区域。
8. 使用 OpenGL VBO/EBO 对局部 Chunk 网格进行更新，避免每次切削后重建整个毛坯。
9. 相机旋转、缩放和移动不触发世界空间网格重建。
10. 对 GPU/CPU 结果、网格拓扑、内存、帧率和误差提供可量化测试。

## 1.2 本方案吸收的论文思路

### 论文 A

Masatomo Inui, Nobuyuki Umezu, **Implementation of a 5-Axis Milling Simulation System Using Triple Dexel Models**, 精密工学会誌, Vol.76, No.3, 2010, pp.361–366。

本方案采用或参考其以下做法：

- 使用三个正交方向的 Dexel 组成 Tri-Dexel。
- 在相邻刀位之间插入中间刀位，近似刀具运动形成的扫掠体。
- 使用 GPU 深度缓冲机制将扫掠体转换为 Dexel 深度表示。
- 在 CPU 端进行 Dexel 区间布尔差。
- 论文提出 View-Dexel 作为显示方向相关的辅助数据。
- 论文通过扫掠体 AABB 与工件 AABB 的交集确定局部显示重绘范围。

### 论文 B

李纪倡，**《基于离散建模的五轴铣削仿真系统的设计与实现》**，华南理工大学硕士学位论文，2025。

本方案重点采用其 TriDexel 分支的以下做法：

- 三方向 Dexel 网格，每条射线允许多个区间节点。
- 根据扫掠体 AABB 和 Dexel 网格间距计算采样 ROI。
- 将刀具离散为多个位姿实例，使用 OpenGL Instanced Rendering 构造近似扫掠表面。
- 通过 SSBO 向 GPU 传递刀具实例变换矩阵。
- 使用 FBO 和深度测试提取采样方向上的深度。
- 使用 `GL_RG32F` 等浮点纹理存储深度结果。
- 使用延迟初始化、按需复用的 FBO 池减少资源创建/销毁成本。
- 将回转母线的直线段/圆弧段参数及 segment 标识传入 GPU，在片元阶段修正面片采样深度。
- 将扫掠深度结果回读 CPU，执行 TriDexel 一维区间布尔差。
- 其 TriDexel 显示重建讨论了四棱柱算法：利用相邻 Dexel 信息生成局部棱柱面片，并利用 XYZ 三方向的互补性弥补单方向在近垂直区域的缺失。

**重要范围约束：** 论文 B 的 VDB/SDF 扫掠体属于其分层模型分支，不是 TriDexel 分支的必要步骤。本方案不把 TriDexel 整体转换为 VDB，也不将论文中的 VDB 方法错误归入 TriDexel 算法。

## 1.3 本方案的工程扩展

以下内容是根据上述论文和本项目需求形成的工程设计，不应声称是论文原文算法：

- 将论文 A 的 View-Dexel 局部重绘思想替换为世界空间 Chunk Mesh Cache。
- 仅从 Tri-Dexel 的边界区间和相邻射线构造表面网格，不建立完整 Voxel 实体。
- Dirty Chunk、Halo 邻域、版本号、不可变快照和异步网格重建。
- 每个 Chunk 独立管理 CPU 网格和 GPU VBO/EBO。
- 双缓冲更新，避免重建时画面闪烁。
- 可选局部 Surface Voxel / Narrow Band SDF，但仅作为派生缓存，不作为材料真值。

## 1.4 明确不做的事情

第一版禁止：

- 将整个工件转换成稠密 Voxel。
- 以 OpenVDB 替代 Tri-Dexel 作为唯一毛坯模型。
- 每次刀具移动后重新生成完整工件网格。
- 把所有 Dexel 端点直接丢给普通点云三角化算法并将其结果当作可靠实体边界。
- 将单个方向 Dexel 当成完整三维实体。
- 假设所有扫掠体射线都只有一个连续区间，而不检查该假设是否成立。
- 在 UI 线程中执行 GPU 等待、Dexel 布尔或 Chunk 网格重建。
- 让显示网格反向修改 Tri-Dexel 材料区间。

---

# 2. 总体架构与数据流

```text
NC Program / Tool / Machine Kinematics
                  |
                  v
          Tool Pose Interpolator
                  |
                  v
       Swept AABB + Dexel ROI Builder
                  |
                  v
       GPU Sweep Surface Instancing
                  |
                  v
        X / Y / Z Depth Sampling
                  |
                  v
      GPU Revolved-Profile Correction
                  |
                  v
        FBO / PBO Asynchronous Readback
                  |
                  v
        CPU Sweep Interval Validation
                  |
                  v
         CPU Tri-Dexel Boolean Difference
                  |
          +-------+--------+
          |                |
          v                v
  Changed Dexel Rays   New TriDexel Version
          |
          v
       Dirty Chunk Tracker
          |
          v
    Boundary / Quad-Prism Extraction
          |
          v
    XYZ Surface Complement + Stitch
          |
          v
       Chunk Mesh Cache
          |
          v
       GPU VBO / EBO Update
          |
          v
       OpenGL Chunk Renderer
```

## 2.1 数据职责

| 数据对象 | 是否权威 | 作用 | 更新频率 |
|---|---|---|---|
| Tri-Dexel X/Y/Z | 是 | 工件材料区间、布尔运算、几何状态 | 每个切削运动段 |
| Cutter Profile | 是（刀具定义） | 回转母线参数 | 刀具变更时 |
| Tool Pose Set | 临时 | 当前运动段的离散刀具姿态 | 每个运动段 |
| Sweep Depth Result | 否，临时 | 当前扫掠体的采样区间 | 每个运动段 |
| Boundary Cache | 否，可重建 | 边界采样、局部轮廓 | Dirty 区域更新后 |
| Chunk CPU Mesh | 否，可重建 | 局部三角网格 | Dirty Chunk 重建后 |
| Chunk GPU Mesh | 否，可重建 | VBO/EBO 显示缓存 | 网格上传后 |
| Surface Voxel/SDF | 否，可选派生数据 | 局部特殊计算 | 按需建立 |

**不变量：** Tri-Dexel 是唯一材料真值。任何显示缓存丢失、重建失败或 GPU 资源释放，都必须能从 Tri-Dexel 重新构造显示网格。

---

# 3. 工程坐标、采样和数据结构

## 3.1 坐标系统一

使用以下坐标系：

- `WorkpieceLocal`：Tri-Dexel、Chunk、边界样本、Chunk Mesh 的存储坐标系。
- `World`：机床、刀具、工件和夹具的场景坐标系。
- `ToolLocal`：刀具母线和刀具网格的局部坐标系。
- `DexelSample`：某一方向的二维网格索引 + 沿射线的深度。

建议 Tri-Dexel 在工件局部坐标中建立，避免大型机床世界坐标带来的浮点精度损失。若工件坐标原点离模型很远，初始化时平移到工件 AABB 附近的局部原点。

GPU/CPU 必须使用完全一致的矩阵约定、列/行主序约定、长度单位和深度方向。项目中若 Eigen 使用列向量，GLSL 矩阵上传时必须明确转置策略。

## 3.2 三方向 Dexel 定义

- Z-Dexel：XY 平面规则网格，沿 +Z 方向记录材料区间。
- X-Dexel：YZ 平面规则网格，沿 +X 方向记录材料区间。
- Y-Dexel：XZ 平面规则网格，沿 +Y 方向记录材料区间。

每条射线可能与非凸实体多次相交，因此每条射线必须保存零个或多个区间：

\[
D_{ij}=\{[d_0^s,d_0^e],[d_1^s,d_1^e],\ldots\}
\]

所有区间按起点升序排列，且不允许非法重叠。

```cpp
struct DexelInterval
{
    double begin;  // 沿该 Dexel 射线的进入深度
    double end;    // 离开深度，begin < end
};

struct DexelRay
{
    std::vector<DexelInterval> intervals;
};

struct DexelGrid
{
    int uCount = 0;
    int vCount = 0;
    double uMin = 0.0;
    double vMin = 0.0;
    double du = 0.0;
    double dv = 0.0;
    std::vector<DexelRay> rays;
};

struct TriDexelModel
{
    DexelGrid xGrid; // YZ grid, depth X
    DexelGrid yGrid; // XZ grid, depth Y
    DexelGrid zGrid; // XY grid, depth Z
    uint64_t version = 0;
};
```

生产实现可以将 `vector<vector<Interval>>` 优化为连续区间池、offset/count 数组或 slab allocator，减少大量小对象分配；但先用容易验证的容器完成 CPU 参考版本。

## 3.3 Dexel 网格与模型 AABB

模型 AABB：

\[
B=[(x_{min},y_{min},z_{min}),(x_{max},y_{max},z_{max})]
\]

采样间距可按方向分别设置：

- Z-Dexel：`du = dx`, `dv = dy`
- X-Dexel：`du = dy`, `dv = dz`
- Y-Dexel：`du = dx`, `dv = dz`

不要强制三方向必须使用同一个间距；如果当前工程采用同一间距也可以，但数据结构应允许三个方向独立配置。

射线采样位置应使用网格中心约定。例如 Z-Dexel：

\[
x_i=x_{min}+(i+0.5)\Delta x
\]
\[
y_j=y_{min}+(j+0.5)\Delta y
\]

初始化和扫掠采样必须采用同一种中心/边界约定，否则会产生半个网格偏移。

## 3.4 数值容差

建立统一配置：

```cpp
struct GeometryTolerance
{
    double intersectionEpsilon;
    double intervalMergeEpsilon;
    double minIntervalLength;
    double vertexWeldEpsilon;
    double normalAngleThreshold;
    double degenerateTriangleArea;
};
```

所有阈值集中配置，不能在各算法中散落魔法数。大坐标模型使用局部坐标和 double 计算关键区间；GPU 深度输出为 float 时要单独测量 float 深度误差。

---

# 4. GPU 与 CPU 的任务边界

## 4.1 GPU 任务

GPU 负责高度并行、规则数据布局的计算：

1. OpenGL Instanced Rendering：将离散刀具姿态对应的刀具网格实例化绘制。
2. 对 X/Y/Z 三个正交方向进行扫掠深度采样。
3. 根据回转母线参数修正光栅化深度。
4. 使用浮点纹理存储深度。
5. 使用 PBO/fence 实现异步回读。
6. 绘制 Chunk Mesh。
7. 后续可选：局部边界法线计算、GPU 网格简化或表面体素辅助处理。

## 4.2 CPU 任务

CPU 负责不规则、动态、分支较多的数据结构：

1. NC 解析和刀位姿插值。
2. 扫掠体 AABB 计算和 Dexel ROI 计算。
3. FBO 池管理和 GPU 任务调度。
4. GPU 回读数据校验。
5. Tri-Dexel 多区间布尔差。
6. 记录实际发生变化的 Dexel 射线。
7. 根据变化射线定位 Dirty Chunk。
8. 边界提取、轮廓匹配、四棱柱表面重建。
9. XYZ 三方向表面互补、顶点焊接、网格验证。
10. Chunk 版本管理、异步任务和错误恢复。

## 4.3 推荐线程模型

```text
Qt UI Thread
  - UI、相机、播放控制
  - 接收进度和渲染通知
  - 不执行耗时布尔或网格重建

Simulation Thread
  - NC 插补
  - CPU Tri-Dexel 布尔
  - 变化射线记录
  - Dirty Chunk 标记

OpenGL Context Thread
  - Instanced sweep rendering
  - FBO 深度采样
  - PBO readback
  - GPU VBO/EBO 上传
  - Chunk 绘制

Surface Worker Pool
  - Dexel 边界提取
  - 局部轮廓生成
  - 四棱柱/表面片构建
  - 网格焊接与验证
```

OpenGL context 只能在创建它的线程或正确共享的 context 中使用。CPU worker 不能直接调用 OpenGL。若项目已有 Qt `QOpenGLContext` / `QOffscreenSurface` 管理体系，Agent 必须先理解后复用，不能自行创建第二套不兼容的 context。

---

# 5. 五轴刀具位姿插补和扫掠体 AABB

## 5.1 刀具位姿

每个刀位至少包含：

```cpp
struct ToolPose
{
    Eigen::Vector3d tipPosition;
    Eigen::Quaterniond orientation;
    Eigen::Vector3d toolAxis;
    Eigen::Matrix4d toolToWorld;
};
```

统一约定 `toolAxis` 在 ToolLocal 中的轴向，例如 +Z。姿态矩阵负责将 ToolLocal 变换到 World。

## 5.2 位姿插值

相邻刀位 `P0`、`P1`：

位置：

\[
p(t)=(1-t)p_0+tp_1,\quad t\in[0,1]
\]

姿态：

\[
q(t)=SLERP(q_0,q_1,t)
\]

不要对大角度五轴姿态直接对方向向量做普通线性插值而不归一化。使用四元数 SLERP，或对刀轴使用球面插值并单独处理绕刀轴旋转自由度。

## 5.3 自适应离散步数

论文 B 根据扫掠体 AABB 最大边长与 Dexel 间距计算离散次数，并引入 `k > 1` 的倍率因子。工程实现应在此基础上增加姿态变化约束：

```text
N_linear = ceil(segmentLength / maxLinearStep)
N_angular = ceil(rotationAngle / maxAngularStep)
N = max(N_linear, N_angular, 1)
```

`maxLinearStep` 和 `maxAngularStep` 应根据目标扫掠误差、刀具尺寸、Dexel 间距进行配置。论文中的参数是其实现和实验条件下的取值，不应未经验证直接作为所有刀具和机床的固定值。

对高曲率刀具路径，可进一步根据相邻刀位中点偏差或刀具包络误差自适应细分。

## 5.4 扫掠体 AABB

使用刀具局部 AABB 的八个角点，经每个离散姿态变换到工件局部坐标，累计 min/max，形成保守扫掠 AABB。更精细的实现可用刀具包络半径和路径段包围体计算，但第一版用离散位姿变换角点并额外扩张安全裕量。

```cpp
Aabb computeSweptAabb(
    const ToolLocalAabb& toolBounds,
    std::span<const ToolPose> poses,
    double safetyMargin);
```

扫掠 AABB 与工件 AABB 求交：

\[
B_{roi}=B_{sweep}\cap B_{workpiece}
\]

无交集则跳过当前运动段的材料更新。

---

# 6. GPU 扫掠体实例化与三方向深度采样

## 6.1 刀具模型与回转母线

论文 B 使用回转母线参数描述常见端铣刀。典型五参数刀具可表达平底刀、球头刀、圆角刀、锥度刀和锥度圆角刀。母线由直线段和圆弧段组成，绕刀具轴旋转形成刀具表面。

建议结构：

```cpp
enum class ProfileSegmentType : uint32_t
{
    Line = 0,
    Arc  = 1
};

struct ProfileSegmentGpu
{
    uint32_t type;
    uint32_t segmentId;
    float r0, z0;
    float r1, z1;
    float centerR, centerZ;
    float arcRadius;
    float startAngle, endAngle;
};

struct ToolProfileGpu
{
    uint32_t toolId;
    uint32_t segmentOffset;
    uint32_t segmentCount;
};
```

实际 GPU 结构必须按 std430 对齐要求设计，C++ 端使用 `static_assert(sizeof(...))` 和偏移检查，避免 SSBO 字段错位。

**适用范围：** 回转母线只适用于轴对称回转刀具。非回转体刀具、特殊成形刀具或非轴对称刀具需要独立几何表示与采样路径，不允许错误套用回转母线解析修正。

## 6.2 刀具表面网格

- 根据 ProfileSegments 在 CPU 端生成刀具表面三角网格。
- 网格顶点应携带 `segmentId`，使片元着色器知道该表面属于哪一段母线。
- 网格可采用较低但足够覆盖的面片精度，因为后续将对采样深度进行解析修正。
- 网格仍需覆盖正确的轮廓区域，不能用过低面数导致光栅化漏掉真实表面覆盖的像素。

上传 GPU：
- VAO/VBO/EBO 保存刀具模板网格。
- SSBO 保存离散刀具位姿矩阵。
- SSBO 保存刀具母线段参数及 offset。
- 实例化绘制时用 `gl_InstanceID` 获取姿态矩阵。

## 6.3 实例化生成扫掠表面

对每个运动段：

1. CPU 生成 `N+1` 个离散姿态。
2. 将每个姿态变换矩阵写入 SSBO。
3. GPU 以刀具网格为模板进行 instanced draw。
4. 顶点着色器按 `gl_InstanceID` 读取姿态。
5. 将刀具顶点从 ToolLocal 变换到 WorkpieceLocal。
6. 同时向片元阶段传递 `segmentId`、`instanceId`、世界/工件局部位置。
7. 生成近似扫掠体表面。

论文 B 的方法是将多个离散刀具对象实例化后，在 GPU 中光栅化形成扫掠体近似表面，而不是在 CPU 端先构造一个复杂的精确 B-rep 扫掠实体。

## 6.4 X/Y/Z 三方向投影采样

对每个方向分别使用正交投影，将二维 Dexel 网格与 FBO 像素对齐：

| 采样方向 | FBO 平面坐标 | 深度轴 |
|---|---|---|
| Z-Dexel | X、Y | Z |
| X-Dexel | Y、Z | X |
| Y-Dexel | X、Z | Y |

关键要求：

- FBO 的像素中心必须与对应 Dexel 射线采样中心一一对应。
- 只为 `B_roi` 投影覆盖的区域创建/使用 FBO，不创建覆盖整个工件的深度纹理。
- 在 shader 中使用明确的轴置换函数，不能通过多处散落的 if 语句隐式改变坐标约定。
- 深度输出必须还原成 WorkpieceLocal 坐标中的实际深度，不能把归一化 NDC 深度直接当成几何深度。

建议实现统一接口：

```cpp
struct DexelRoi
{
    int u0, v0;
    int width, height;
    double depthMin, depthMax;
    DexelAxis axis;
};

SweepDepthResult sampleSweepDepth(
    DexelAxis axis,
    const DexelRoi& roi,
    const ToolPoseSet& poses,
    const ToolGpuData& tool);
```

## 6.5 最小/最大深度采样

论文 B 对其端铣刀扫掠采样采用 Bottom/Top 两个深度值：通过深度测试分别获取最低和最高深度。论文说明其端铣刀模型在任意方向的单个刀具截面射线具有两个交点。

但工程中必须区分：
- 单个刀具实例的截面；
- 多个刀具实例并集形成的扫掠体；
- 一个 Dexel 射线与完整扫掠体的交集。

不能把“单个凸端铣刀有两个交点”直接推导成“任意五轴扫掠体在每条 Dexel 射线上只有一个材料区间”。路径回转、绕行、复杂运动或非连续扫掠可能形成多个分离区间。

**推荐策略：**
- 第一版针对已验证为单连续区间的常见连续刀路，使用 Bottom/Top 两层深度。
- 对可能多区间的运动段，使用多层深度 peeling、分段采样，或 CPU 几何 fallback。
- 深度层数量不足时必须显式报告 fallback，不得将中间空气错误填成材料去除区间。
- 将 `supportsSingleIntervalSweep` 作为刀路/运动段的显式判定结果，而不是全局常量。

多层结果在 CPU 端按深度排序，按进入/离开关系配对为多个 `[begin,end]` 区间。

## 6.6 GPU 深度纹理格式

论文 B 使用 32 位浮点格式（文中示例 `GL_RG32F`）保存深度数据。推荐：
- 单向单层：两个浮点通道分别保存 Bottom/Top。
- 多层：使用数组纹理、多个颜色附件或多层 pass，具体由目标 GPU 和 OpenGL 版本决定。
- 额外保存有效性标记，区分“无扫掠覆盖”与深度值恰好为零。
- 深度结果不要使用 8-bit RGBA 颜色缓冲，精度不足。

## 6.7 FBO 池

论文 B 提出 FBO 延迟初始化和按尺寸复用。工程实现：

```cpp
struct FboKey
{
    int width;
    int height;
    GLenum colorFormat;
    int layerCount;
    int depthMode;
};

class SweepFboPool
{
public:
    FboHandle acquire(const FboKey& key);
    void release(FboHandle handle);
    void trimToBudget(size_t maxBytes);
};
```

要求：
1. 首次使用某个尺寸时创建 FBO 和纹理。
2. 已创建的同尺寸资源直接复用。
3. 尺寸按固定档位向上取整，减少尺寸碎片。
4. 每次绑定前清理颜色、深度和有效性附件。
5. 设置显存预算，空闲资源使用 LRU 回收。
6. FBO 完整性检查失败时返回错误，不能继续读取未定义数据。
7. 统计创建次数、复用率、显存占用和耗时。

## 6.8 PBO 异步回读

- GPU 完成深度写入后，将结果异步拷贝到 Pixel Buffer Object。
- 使用 `glFenceSync` 标记拷贝完成。
- CPU 不应在提交 GPU 工作后立即同步 `glReadPixels` 等待。
- PBO 采用环形缓冲，至少区分 GPU 写入中、等待完成、CPU 读取中三种状态。
- 回读数据携带 `motionSegmentId`、`triDexelBaseVersion`、方向、ROI、宽高、深度格式和采样间距。
- 结果过期或版本不匹配时丢弃，不可应用到错误的工件版本。

---

# 7. GPU 回转母线解析深度修正

## 7.1 目的

传统 GPU 光栅化深度采样的误差来自刀具表面三角面片近似。论文 B 的核心改进是：先用离散刀具网格产生候选像素，再利用回转母线的参数方程对候选像素的深度进行解析计算或迭代逼近，降低面片近似带来的深度误差。

论文 B 的实验中，以三轴解析深度作为参考，对四种直径 10 mm 的端铣刀进行统计：
- 球头刀：平均 Dexel 节点深度误差由 0.003573 mm 降至 0.000376 mm。
- 圆角刀：0.001556 mm 降至 0.000040 mm。
- 锥度刀：0.001243 mm 降至 0.000193 mm。
- 锥度圆角刀：0.002395 mm 降至 0.000153 mm。
- 论文报告总体平均误差约由 0.00219 mm 降至 0.00019 mm，约 11 倍改善。

**实验边界：** 该表是论文特定刀具、工件和三轴理想深度参考下的 Dexel 节点深度误差统计，不能直接宣称所有五轴姿态、所有刀具、最终工件表面最大误差都能获得相同提升。项目必须建立自己的 CPU 参考求交和五轴测试。

## 7.2 GPU 所需输入

每个候选片元需要获得：
- `WorldPos` 或 `WorkpieceLocalPos`；
- `Segment_ID`；
- `Instance_ID`；
- 采样方向 `Dir`；
- 当前刀具 ID；
- 母线段参数；
- 当前刀具实例的逆变换矩阵。

## 7.3 修正计算流程

```text
fragment(pixel):
    if pixel is not covered:
        discard

    instanceId = interpolatedInstanceId
    segmentId  = interpolatedSegmentId

    T = ModelMatrixSet[instanceId]
    invT = inverse(T)

    rayWorld = makeDexelRay(pixel, samplingAxis)
    rayTool  = transformRay(invT, rayWorld)

    segment = ProfileSegments[toolOffset + segmentId]

    if segment.type == LINE:
        depth = intersectRevolvedLineSegment(rayTool, segment)
    else if segment.type == ARC:
        depth = intersectRevolvedArcSegment(rayTool, segment)

    if no valid root in segment parameter range:
        use conservative raster depth or mark invalid

    write corrected depth
```

## 7.4 直线母线段

直线母线绕刀具轴旋转后形成圆柱或圆锥台侧面。论文 B 根据相似三角形和像素采样射线建立求交方程。

工程实现要求：
- 将采样射线变换到刀具局部坐标系。
- 根据母线两端 `(r0,z0)`、`(r1,z1)` 建立半径随 z 变化的关系。
- 与旋转曲面方程联立求交。
- 只接受落在母线 segment 的 z 范围内的根。
- 对近似平行、相切、判别式略小于零等数值情况做 epsilon 处理。
- 结果必须与 CPU double 参考求交函数逐样本比较。

## 7.5 圆弧母线段

论文 B 对圆弧回转段讨论了两类思路：
1. 展开后形成四次方程，可尝试 Ferrari 求根。
2. 由于四次方程解析求根中间量复杂且数值误差较大，论文进一步提出在母线圆弧角度范围内使用黄金分割搜索，搜索对应旋转圆心，再求采样射线与该圆的交点，逼近深度极值。

工程建议：
- 第一版优先实现有边界区间的数值迭代版本，便于 GPU/CPU 一致验证。
- 对搜索区间必须由当前 `segmentId` 限定。
- 目标函数和极值方向必须根据当前求 Bottom 还是 Top 明确设置。
- 迭代次数、角度区间终止阈值配置化。
- GPU 结果与 CPU double 版本对照，验证最大误差。
- 若使用四次方程解析求根，必须独立测试多根、重根、近似重根和数值不稳定情况。

## 7.6 Segment 边界处理

母线相邻 segment 可能在连接点共享边界。应：
- 为 segment 参数定义一致的闭/开区间规则。
- 在连接点处允许相邻两个 segment 都产生候选根，但最后按深度和有效性去重。
- 对刀尖、端面、圆弧切线、母线拐点单独建立测试。
- 不允许修正深度超出当前 segment 几何范围。

---

# 8. CPU Tri-Dexel 多区间布尔差

## 8.1 数学定义

工件射线上的材料区间集合：

\[
W=\{[w_1^b,w_1^e],\ldots,[w_n^b,w_n^e]\}
\]

扫掠体射线上的区间集合：

\[
S=\{[s_1^b,s_1^e],\ldots,[s_m^b,s_m^e]\}
\]

更新：

\[
W_{new}=W\setminus S
\]

论文 A 与论文 B 均采用 Dexel 一维线段布尔的基本思想。论文 A 提及 Van Hook 类区间布尔处理；论文 B 以 Dexel 节点为对象讨论差运算。工程实现可先采用双指针区间差，随后与现有代码对齐。

## 8.2 区间差伪代码

```text
subtractIntervals(workpiece, sweep, eps):
    sort workpiece by begin
    sort sweep by begin
    result = []
    j = 0

    for each workpiece interval [a, b]:
        cursor = a

        while j < sweep.size and sweep[j].end <= cursor + eps:
            j = j + 1

        k = j
        while k < sweep.size and sweep[k].begin < b - eps:
            cut = sweep[k]

            if cut.begin > cursor + eps:
                leftEnd = min(cut.begin, b)
                if leftEnd - cursor > minIntervalLength:
                    result.push([cursor, leftEnd])

            cursor = max(cursor, cut.end)

            if cursor >= b - eps:
                break

            k = k + 1

        if cursor < b - eps:
            result.push([cursor, b])

    mergeAdjacentIntervals(result, mergeEpsilon)
    validateIntervals(result)
    return result
```

注意：实际实现应根据双指针索引是否跨工件区间正确维护 `j`，并用单元测试覆盖扫掠区间跨多个工件区间的情形。

## 8.3 三方向原子提交

每个运动段的 X/Y/Z 深度数据应作为一个逻辑事务：
1. 三个方向的采样结果均准备完成。
2. 校验 ROI、版本和深度有效性。
3. 在临时副本或可回滚记录上执行三方向布尔。
4. 所有方向校验通过后统一提交。
5. `triDexelVersion++`。
6. 若任何方向失败，不能只提交部分方向而让模型处于不一致状态。

## 8.4 实际变化射线

布尔差前后若区间集合相同，则该射线没有变化。必须记录真正发生变化的射线：

```cpp
struct ChangedDexelRay
{
    DexelAxis axis;
    uint32_t u;
    uint32_t v;
    Aabb changedBounds;
};
```

不要仅根据扫掠 AABB 标记所有 Chunk 为变化。扫掠 AABB 是候选范围，实际布尔差后应尽量根据 ChangedDexelRay 缩小更新范围。

---

# 9. 从 Tri-Dexel 边界生成表面：不转换完整 Voxel

## 9.1 设计原则

本方案不将 Tri-Dexel 全量转换为体素。Tri-Dexel 的区间端点提供边界采样信息，但端点点集本身不是完整三角网格。

需要结合论文 B 的四棱柱算法思想：
- 利用同一方向相邻 Dexel 射线上的区间端点，构造局部四棱柱/表面片。
- 通过四棱柱交叠关系提取表面顶点和面片。
- 去除重叠部分，避免重复面和孔洞。
- 对接近该方向采样轴的面片，依据法线/坡度阈值剔除。
- 由其他两个方向的 Dexel 表面片补足该区域。

因此建议实现 **Tri-Dexel Boundary Surface Reconstruction**，而不是简单地“端点转点云再三角化”。

## 9.2 边界端点

以 Z-Dexel 为例，每条射线 `r(i,j)` 的每个材料区间 `[zBegin,zEnd]` 提供两个边界点：

\[
p_{begin}=(x_i,y_j,z_{begin})
\]
\[
p_{end}=(x_i,y_j,z_{end})
\]

X/Y 方向通过轴置换得到同样的三维坐标。

```cpp
enum class DexelAxis : uint8_t { X, Y, Z };
enum class IntervalSide : uint8_t { Begin, End };

struct BoundarySample
{
    Eigen::Vector3d position;
    DexelAxis sourceAxis;
    IntervalSide side;
    uint32_t rayU;
    uint32_t rayV;
    uint32_t intervalIndex;
    uint32_t chunkId;
    uint64_t sourceVersion;
};
```

端点数据的用途：
- 定位边界。
- 构造相邻 Dexel 之间的轮廓段。
- 构造局部四棱柱。
- 计算局部法线和边界连续性。
- 不直接代表三角形拓扑。

## 9.3 区间匹配：不能只按 intervalIndex

相邻两条射线的区间数量可能不同。例如孔洞边缘、薄壁、凹腔和切削刚形成的边界处，某条射线可能有两个区间，邻射线可能有一个或三个区间。

禁止简单地将 `interval[0]` 与相邻射线 `interval[0]` 连接。

推荐匹配策略：
1. 取相邻射线上的区间端点。
2. 根据深度范围重叠、区间中点距离和端点类型建立候选匹配。
3. 根据局部连续性选择连接关系。
4. 如果一对一匹配不明确，则将该单元格标记为复杂拓扑。
5. 复杂拓扑使用局部细分、轮廓分支处理或保守 fallback；不得强行连接造成跨孔洞面片。

## 9.4 四棱柱/表面片构造

对同一 Dexel 方向二维网格中的相邻射线，考虑一个网格单元的四个角点射线。对可匹配的某一边界分支，获得四个深度端点：

```text
corner00: d00
corner10: d10
corner01: d01
corner11: d11
```

对应三维顶点：
- Z-Dexel：`(x0,y0,d00)`、`(x1,y0,d10)`、`(x0,y1,d01)`、`(x1,y1,d11)`。
- X/Y-Dexel 做轴置换。

将相邻端点形成的局部面片划分为两个三角形。对于论文 B 的四棱柱算法，完整处理还需要考虑相邻单元棱柱的顶面、底面和侧面、棱柱之间的交叠/并集关系及灰域面片提取。Agent 不得将其简化为“任意四个点直接连两个三角形”并声称已完整复现论文算法。

**推荐工程拆分：**
- `DexelCellBuilder`：从一个二维 Dexel 网格单元构造候选四棱柱。
- `PrismIntersectionResolver`：处理相邻四棱柱的重叠/交叠。
- `BoundaryFaceExtractor`：保留实体外边界面，去掉内部重叠面。
- `AxisFaceFilter`：依据面片法线与采样方向的夹角/坡度阈值剔除不可靠面。
- `CrossAxisPatchResolver`：利用另外两个方向的面片补足被剔除的区域。
- `MeshStitcher`：合并三方向表面片，处理共享边和顶点。

## 9.5 三方向互补

论文 B 指出，单方向 Dexel 在接近垂直于其采样方向的区域可能损失精度；其方案将三个方向分别重建，并在某方向面片接近垂直或坡度超过阈值时丢弃该方向不可靠面片，使用另外两个方向生成的面片补足。

工程实现建议：
1. 对每个候选三角面片计算单位法线 `n`。
2. 该 Dexel 采样方向单位向量为 `d`。
3. 计算 `abs(dot(n,d))`。
4. 当 `abs(dot(n,d)) < cosThreshold` 时，说明面法线与采样方向近似垂直，该方向采样对该面不可靠，剔除或降低优先级。
5. 保留其他方向更可靠的面片。
6. 在方向交界处通过空间哈希、边界顶点焊接和拓扑检查消除重复面与裂缝。

阈值必须通过球体、圆柱、斜面和垂直壁测试确定。注意不同资料对“法线夹角”和“面片坡度”的定义可能不同，代码中应使用明确数学量，不要仅写一个语义模糊的 `angleThreshold`。

## 9.6 法线

表面法线建议按以下优先级计算：

1. 从相邻 Dexel 深度变化估计局部梯度，作为初始法线。
2. 使用三个方向的可用估计进行加权融合。
3. 三角网格生成后根据三角形叉积计算几何面法线。
4. 平滑面按角度阈值共享顶点法线；锐边处拆分法线，不做跨锐边平均。

例如 Z-Dexel 上表面深度函数 `z(x,y)`：

\[
n \propto (-\partial z/\partial x,-\partial z/\partial y,1)
\]

下表面外法线方向相反。实际符号要根据区间 begin/end 对应的外侧方向统一判定。

## 9.7 端点去重和跨方向合并

同一物理表面可能同时被 X/Y/Z 三组 Dexel 采样。不能把三方向所有端点简单重复保存。

采用两级去重：
- 同方向：用 `axis + rayIndex + intervalIndex + side` 唯一标识。
- 跨方向：使用空间哈希网格，按 `vertexWeldEpsilon` 查找邻近样本；同时检查法线方向、局部轮廓连续性，避免将空间上接近但拓扑不相连的两侧薄壁合并。

仅坐标相近不足以证明两个点属于同一拓扑顶点。

## 9.8 网格拓扑检查

每个 Chunk 网格必须检查：
- 所有顶点坐标、法线为有限值。
- 不存在面积低于阈值的退化三角形。
- 三角形索引合法。
- 面片绕序一致。
- 共享边连接关系正确。
- 内部不应存在重复共面面片。
- Chunk 内部区域尽可能满足二流形要求。
- Chunk 外边界允许因分块而开放，但相邻 Chunk 的边界顶点必须严格一致。
- 对闭合工件全局抽样检查边使用次数、法线方向和有符号体积。

## 9.9 边界重建失败的处理

如果局部 Dexel 区间匹配失败：
- 不要生成猜测性三角形。
- 标记 `ReconstructionWarning`。
- 对该局部单元提高采样邻域或采用更细的局部重建。
- 可以保留旧 Chunk Mesh，直到新网格通过校验。
- 输出问题位置、Dexel 方向、区间数和版本号，便于复现。

---

# 10. Chunk 空间分块与局部更新

## 10.1 为什么不用 View-Dexel 作为主要显示缓存

论文 A 的 View-Dexel 沿当前观察方向建立显示用 Dexel，适合其局部屏幕重绘策略，但其数据与视角相关。相机方向变化时，显示方向数据需要重新生成或更新。

本项目采用世界空间 Chunk Mesh：
- 不依赖当前相机方向。
- 相机旋转不触发几何重建。
- 可以按实际材料变化局部更新。
- 方便 GPU VBO/EBO 缓存。
- 更适合后续 OCCT AIS 或自定义 OpenGL 混合显示。

仍可保留论文 A 的 AABB 局部更新思想：用扫掠 AABB 与工件 AABB 的交集找候选区域；但更新单位改成空间 Chunk，而不是屏幕矩形。

## 10.2 Chunk 数据结构

```cpp
struct ChunkCoord
{
    int x, y, z;
};

enum class ChunkState : uint8_t
{
    Clean,
    Dirty,
    Building,
    ReadyToUpload,
    Uploading,
    Failed
};

struct MeshVertex
{
    float px, py, pz;
    float nx, ny, nz;
};

struct ChunkMesh
{
    std::vector<MeshVertex> vertices;
    std::vector<uint32_t> indices;
    Aabb bounds;
    uint64_t sourceTriDexelVersion = 0;
    uint64_t meshVersion = 0;
};

struct Chunk
{
    ChunkCoord coord;
    Aabb localBounds;
    ChunkState state = ChunkState::Clean;
    ChunkMesh frontCpuMesh;
    ChunkMesh backCpuMesh;
    GpuMeshHandle frontGpuMesh;
    GpuMeshHandle backGpuMesh;
    uint64_t requestedVersion = 0;
    uint64_t uploadedVersion = 0;
};
```

## 10.3 Chunk 尺寸

Chunk 尺寸需要实验确定，不能直接假设固定 32³ 或 64³ 最优。

调参目标：
- 每个 Chunk 网格三角形数适中。
- 单次切削影响的 Chunk 数量不要过多。
- Chunk 重建时间足够短。
- 邻接 Halo 数据量可控。
- VBO/EBO 更新不会产生大量小 draw call。

初期使用世界空间等尺寸立方 Chunk，记录每个 Chunk 对应的三方向 Dexel 索引范围。若三方向 Dexel 间距不同，索引范围分别计算。

## 10.4 扫掠 AABB 到 Chunk

设实际切削候选区域：

\[
B_{roi}=B_{sweep}\cap B_{workpiece}
\]

Chunk 原点为 `origin`，边长为 `chunkSize`：

\[
c_{min}=\left\lfloor\frac{B_{roi,min}-origin}{chunkSize}\right\rfloor
\]
\[
c_{max}=\left\lfloor\frac{B_{roi,max}-origin}{chunkSize}\right\rfloor
\]

遍历该范围标记候选 Dirty Chunk。布尔运算后再使用 `ChangedDexelRay` 过滤无实际变化的 Chunk。

为了保证局部表面重建完整，变化区域外扩一个或多个采样单元作为 Halo；Halo 仅用于读取邻域，不修改邻居 Chunk 的权威材料数据。

## 10.5 Dexel 射线与 Chunk 的映射

不能仅按射线所在平面位置给射线分配一个 Chunk，因为一条 Dexel 射线沿深度方向可能穿过多个 Chunk。

建议维护：
- `DexelRay -> intersected Chunk range/list`；
- 或在更新时根据射线的深度区间变化计算其覆盖的 Chunk 深度索引范围。

Z-Dexel 射线 `(i,j)` 的材料区间沿 Z 延伸，可能对应多个 Z Chunk；X/Y 同理。

第一版允许保守标记多一个邻接 Chunk，避免漏更新。后续再做精确范围过滤。

## 10.6 Halo

局部表面重建至少读取相邻采样单元。起始可设 `haloCells = 1`，如果轮廓匹配或四棱柱构造需要更宽邻域则扩大。

Chunk 边界顶点坐标必须使用全局 Dexel 网格索引计算，不能由各 Chunk 自己累加浮点步长，否则会出现边界裂缝。

## 10.7 Dirty Chunk 合并

- 使用 bitset 或 hash set 记录 Dirty Chunk。
- 同一 Chunk 在尚未开始重建时重复 Dirty，只更新 requestedVersion。
- Building 期间再次 Dirty，当前任务完成后比较版本；版本过期则丢弃并重排。
- 多个连续小刀位可在短时间窗口内合并显示更新，但 Tri-Dexel 每个运动段的材料去除不能跳过。

---

# 11. Chunk Mesh GPU 显示

## 11.1 显示架构

建议毛坯动态网格使用自定义 OpenGL Renderer：
- 每个 Chunk 一套 VAO/VBO/EBO。
- VBO 保存顶点位置和法线。
- EBO 保存三角形索引。
- 绘制时使用工件局部到世界矩阵和相机矩阵。

机床、夹具、刀具、刀柄等 B-rep/STEP 对象可继续使用 OCCT AIS。若 OCCT 与自定义渲染共享 OpenGL context，必须做好状态隔离；不能假设 OCCT 渲染结束后所有 OpenGL 状态都恢复为默认值。

## 11.2 GPU 缓冲区更新

```cpp
struct GpuMeshHandle
{
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
    GLsizei indexCount = 0;
    size_t vertexCapacityBytes = 0;
    size_t indexCapacityBytes = 0;
};
```

更新规则：
- 新数据不超过容量：使用 `glBufferSubData` 或映射缓冲更新。
- 超过容量：按倍增/容量档位重新分配。
- 高频更新 Chunk 可评估 persistent mapped buffer，但需确认 OpenGL 版本和驱动支持。
- 不要每次切削都创建/销毁 VAO/VBO/EBO。
- 资源删除应考虑 GPU 是否仍在使用；必要时使用 fence 延迟回收。

## 11.3 双缓冲

每个 Chunk 维护 front/back：
- front：当前稳定显示网格。
- back：后台生成和上传的新网格。
- 新网格通过校验、上传完成且 fence signal 后，原子交换 front/back。
- 若新网格失败，继续显示旧 front，并保持 Dirty 状态。
- 不能先删除旧网格再等待新网格生成，否则会产生闪烁或空白。

## 11.4 相机变化

世界空间 Chunk Mesh 与相机无关：
- 相机旋转只更新 view matrix。
- 相机缩放只更新 projection/视图参数。
- 相机平移只更新 view matrix。
- 不触发 Boundary Extraction 或 Mesh Reconstruction。

可选 LOD：
- 远距离显示简化网格。
- 近距离显示完整网格。
- LOD 是显示缓存，不得改变 Tri-Dexel 真值。

---

# 12. 可选 Surface Voxel / Narrow Band

第一版不实现。只有当后续算法确实需要三维邻域查询、距离场、局部碰撞或 GPU 体数据计算时再增加。

## 12.1 原则

- 不对整个工件体素化。
- 仅在局部 ROI/Chunk 的边界附近建立稀疏 Surface Voxel 或 Narrow Band SDF。
- 不保存远离表面的空气体素和大块内部实体体素。
- Surface Voxel 是 Tri-Dexel 的派生缓存，不能成为材料真值。
- Tri-Dexel 更新后，相关缓存必须失效或增量更新。

## 12.2 需要存储的内容

- 边界活动标记。
- 可选的有符号距离值。
- 可选法线。
- Chunk ID。
- 来源 Tri-Dexel 版本。

**注意：** 单层表面体素壳并不等于完整实体占据模型，不能未经验证就用于任意实体布尔差或无漏检碰撞检测。

---

# 13. 并发、版本和事务一致性

## 13.1 版本字段

维护：
- `triDexelVersion`：每次成功提交布尔后递增。
- `chunk.requestedVersion`：当前 Chunk 需要的最新版本。
- `chunk.mesh.sourceVersion`：CPU Mesh 的源 Tri-Dexel 版本。
- `chunk.uploadedVersion`：GPU 已上传版本。

只有 `uploadedVersion == requestedVersion` 才能将 Chunk 标记为 Clean。

## 13.2 不可变快照

Surface Worker 不得在 Tri-Dexel 正被修改时无锁读取数据。

建议流程：
1. Simulation Thread 完成一次布尔事务。
2. 生成 Dirty Chunk 的只读 Dexel Snapshot（包含 Halo）。
3. Snapshot 带 `triDexelVersion`。
4. Worker 只读 Snapshot 构建网格。
5. 构建结果带 sourceVersion。
6. 发布前检查 requestedVersion 是否仍一致。
7. 过期结果丢弃并重新排队。

## 13.3 事务

Tri-Dexel 三方向更新要么全部提交，要么全部回滚。显示缓存可以延迟更新，但必须清楚标记其版本滞后状态。

---

# 14. 推荐 C++ 模块目录与接口

```text
Simulation/
  NC/
    NCProgram.h
    ToolPose.h
    ToolPoseInterpolator.h

  Tool/
    RevolvedProfile.h
    ToolGeometry.h
    ToolGpuData.h

  Sweep/
    SweptAabbBuilder.h
    SweepPoseSampler.h
    SweepGpuRenderer.h
    SweepDepthSampler.h
    SweepDepthResult.h
    SweepFboPool.h
    SweepReadbackQueue.h
    ProfileDepthCorrector.h

  Dexel/
    DexelInterval.h
    DexelRay.h
    DexelGrid.h
    TriDexelModel.h
    TriDexelBoolean.h
    ChangedDexelRay.h

  Surface/
    BoundarySample.h
    BoundaryExtractor.h
    DexelIntervalMatcher.h
    DexelCellBuilder.h
    QuadPrismBuilder.h
    PrismIntersectionResolver.h
    AxisFaceFilter.h
    CrossAxisPatchResolver.h
    MeshStitcher.h
    MeshValidator.h

  Chunk/
    ChunkCoord.h
    Chunk.h
    ChunkManager.h
    ChunkDirtyTracker.h
    ChunkSnapshot.h
    ChunkMeshBuilder.h
    ChunkMeshCache.h

  Render/
    GpuMesh.h
    ChunkRenderer.h
    RenderScheduler.h

  Common/
    Aabb.h
    GeometryTolerance.h
    VersionId.h
    SimulationConfig.h
```

## 14.1 核心接口

```cpp
class ToolPoseInterpolator
{
public:
    ToolPoseSet interpolate(
        const ToolPose& from,
        const ToolPose& to,
        const InterpolationConfig& config) const;
};

class SweepGpuRenderer
{
public:
    SweepDepthResult renderSweepDepth(
        DexelAxis axis,
        const DexelRoi& roi,
        const ToolPoseSet& poses,
        const ToolGpuData& tool);
};

class TriDexelBoolean
{
public:
    BooleanUpdateResult subtract(
        TriDexelModel& model,
        const SweepDepthResultSet& sweepSet);
};

class BoundaryExtractor
{
public:
    BoundarySnapshot extract(
        const TriDexelSnapshot& snapshot,
        const ChunkRegion& region) const;
};

class SurfaceReconstructor
{
public:
    ChunkMesh build(
        const BoundarySnapshot& boundary,
        const ReconstructionConfig& config) const;
};

class ChunkManager
{
public:
    void markDirty(const ChangedDexelRegion& changed);
    std::vector<ChunkId> consumeDirtyChunks();
    void publishMesh(ChunkId id, ChunkMesh mesh, uint64_t sourceVersion);
};

class ChunkRenderer
{
public:
    void uploadReadyChunks();
    void draw(const CameraState& camera);
};
```

Agent 必须先适配现有项目命名和模块，不得为套用本文档而重复创建已存在的同类模块。

---

# 15. 核心流程伪代码

## 15.1 单个 NC 运动段

```text
processMotionSegment(pose0, pose1):
    poses = interpolatePoseSet(pose0, pose1)

    sweptAabb = computeSweptAabb(toolLocalBounds, poses)
    roiAabb = intersect(sweptAabb, workpieceAabb)

    if roiAabb is empty:
        return NoMaterialInteraction

    for axis in [X, Y, Z]:
        dexelRoi = projectAabbToDexelGrid(axis, roiAabb)
        depthResult[axis] = gpuSweepSampler.sample(
            axis, dexelRoi, poses, toolProfile)

    validateDepthResults(depthResult)

    beginTriDexelTransaction()

    for axis in [X, Y, Z]:
        changed[axis] = triDexelBoolean.subtract(
            triDexel[axis], depthResult[axis])

    if any axis update failed:
        rollbackTriDexelTransaction()
        return Error

    commitTriDexelTransaction()
    triDexelVersion++

    changedRegion = computeChangedRegion(changed)
    dirtyChunks = mapChangedDexelsToChunks(changed)
    markDirty(dirtyChunks, triDexelVersion)

    enqueueChunkRebuilds(dirtyChunks)
```

## 15.2 Chunk 网格重建

```text
rebuildChunk(chunkId):
    requestedVersion = getRequestedVersion(chunkId)
    snapshot = createTriDexelSnapshot(chunkId, haloCells)

    samples = extractBoundaryEndpoints(snapshot)
    intervalMatches = matchNeighboringDexelIntervals(snapshot)
    candidatePrisms = buildQuadPrisms(samples, intervalMatches)

    candidateFaces = resolvePrismOverlaps(candidatePrisms)
    candidateFaces = filterUnreliableAxisFaces(candidateFaces)
    candidateFaces = complementUsingOtherDexelAxes(candidateFaces)

    mesh = triangulateBoundaryFaces(candidateFaces)
    mesh = weldVerticesWithTopologyConstraints(mesh)
    mesh = computeAndOrientNormals(mesh)

    if not validateMesh(mesh):
        runLocalFallbackOrMarkFailure()
        return

    if snapshot.version != getRequestedVersion(chunkId):
        discard mesh
        enqueueLatestChunkBuild(chunkId)
        return

    publishCpuMesh(chunkId, mesh, snapshot.version)
```

## 15.3 GPU 上传

```text
uploadReadyChunks():
    for chunk in readyChunks:
        if chunk.mesh.sourceVersion != chunk.requestedVersion:
            discard stale mesh
            continue

        upload chunk.mesh into back VBO/EBO
        fence = insertGpuFence()

        when fence is signaled:
            swap front and back GPU mesh
            chunk.uploadedVersion = chunk.mesh.sourceVersion

        if chunk.uploadedVersion == chunk.requestedVersion:
            chunk.state = Clean
        else:
            chunk.state = Dirty
```

---

# 16. 精度、内存和性能分析

## 16.1 内存增长模型

本方案的主要几何存储是：
- Tri-Dexel：与三个方向的二维射线数量及每条射线区间数相关。
- Boundary Cache：只为需要显示的边界区域生成。
- Chunk Mesh：只存储当前显示所需的表面三角网格。
- GPU Buffer：只上传 Chunk Mesh。
- 可选 Surface Voxel：只为局部 ROI 建立。

因此不会像全局稠密 Voxel 一样按整个三维包围盒的体积立方增长。但如果 Tri-Dexel 三方向网格分辨率过高，Dexel 射线数量仍然可能很大，必须测量。

## 16.2 主要误差来源

1. Tri-Dexel 网格间距。
2. STL 初始化射线与三角形求交误差。
3. 刀位姿离散误差。
4. GPU 面片光栅化采样误差。
5. 回转母线解析修正误差。
6. 深度浮点精度和回读格式。
7. 区间布尔 epsilon。
8. 四棱柱表面重建误差。
9. 三方向面片融合、去重和拓扑拼接误差。
10. Chunk 边界坐标一致性。

必须分别测试，不可只通过最终渲染画面观感评价精度。

## 16.3 性能统计

每个运动段输出：
- 位姿插补耗时。
- Sweep AABB 计算耗时。
- GPU sweep instancing 耗时。
- X/Y/Z 深度采样耗时。
- Profile correction 耗时。
- PBO readback 等待时间和传输耗时。
- CPU Boolean 耗时。
- Changed Dexel Ray 数量。
- Dirty Chunk 数量。
- Boundary extraction 耗时。
- Quad-prism construction 耗时。
- Mesh stitching/validation 耗时。
- GPU upload 耗时。
- 渲染帧耗时。
- CPU 内存、GPU 显存峰值。
- Chunk 三角形/顶点数量。

---

# 17. 测试与验收

## 17.1 Dexel 布尔单元测试

必须覆盖：
- 扫掠区间与工件区间无交集。
- 完全覆盖。
- 从左端切入。
- 从右端切入。
- 中间切除，产生两个剩余区间。
- 多个扫掠区间切同一工件区间。
- 一个扫掠区间跨越多个工件区间。
- 区间端点重合。
- epsilon 附近的极短区间。
- 非凸实体的一条射线有多个材料区间。

## 17.2 GPU 深度采样测试

建立 CPU double 参考求交：
- 圆柱刀具直线运动。
- 球头刀直线运动。
- 圆角刀直线运动。
- 锥度刀直线运动。
- 圆弧母线段。
- 五轴倾斜姿态。
- 刀轴方向连续变化。
- 刀具进入/离开工件。
- 射线与刀具相切。
- 母线 segment 连接处。
- 多个离散刀具实例的扫掠体。
- 单射线可能出现多个扫掠区间的路径。

统计最大误差、平均误差、P95/P99 误差和无效采样比例。

## 17.3 表面重建测试

测试几何：
- 立方体。
- 球体。
- 圆柱体。
- 圆锥体。
- 台阶块。
- 带通孔块体。
- U 型槽。
- 深腔。
- 薄壁。
- 多个分离实体。
- 凹凸混合模型。

重点检查：
- 近垂直面是否由其他 Dexel 方向补足。
- 孔洞是否被错误封闭。
- 是否跨越薄壁连接不相干表面。
- 是否出现重复面、裂缝和退化三角形。
- XYZ 方向交界处是否存在明显接缝。
- Chunk 边界是否有裂缝。

## 17.4 五轴切削集成测试

- 三轴平底刀开槽。
- 球头刀曲面加工。
- 倾斜刀轴侧铣。
- 连续改变刀轴方向的五轴刀路。
- 刀具从工件外进入并退出。
- 运动路径跨多个 Chunk。
- 刀具沿 Chunk 边界切削。
- 同一 Chunk 在短时间内连续多次变化。
- 多区间扫掠体 fallback 路径。

## 17.5 验收条件

第一版至少满足：
1. CPU Dexel 区间布尔测试全部通过。
2. GPU 深度结果与 CPU 参考结果在设定容差内。
3. 三方向 Tri-Dexel 更新事务一致。
4. 基准模型没有明显漏面、孔洞封闭、跨薄壁误连接。
5. 相机旋转不触发 Chunk 网格重建。
6. 单次切削只更新实际受影响的 Chunk 和必要邻域。
7. 旧网格在新网格生成期间可继续显示。
8. 失败任务不会污染 Tri-Dexel 或覆盖新版本网格。
9. CPU/GPU 内存峰值和每阶段耗时有日志记录。
10. 可以从 Tri-Dexel 全量重建所有显示网格。

---

# 18. 分阶段实施计划

## Phase 0：现有工程审计

Agent 先检查：
- 构建系统、C++ 标准、Qt/OpenGL 版本。
- 现有 Tri-Dexel X/Y/Z 数据结构。
- STL 初始化和 AABB 计算。
- 当前刀具模型和刀位姿插补。
- 当前扫掠体 GPU 渲染/FBO 代码。
- 当前 CPU Boolean。
- 当前毛坯显示和网格生成代码。
- OpenGL context 和线程归属。

交付《现有工程与本方案差距分析》，不修改代码。

## Phase 1：CPU Tri-Dexel 数据和布尔正确性

交付：
- 三方向多区间数据结构。
- 区间排序、归并和差运算。
- Changed Dexel Ray 记录。
- 事务提交、回滚和版本号。
- 完整单元测试。

## Phase 2：GPU 扫掠深度采样

交付：
- 刀具模板网格。
- Tool Pose SSBO。
- Instanced Rendering。
- X/Y/Z 正交投影。
- FBO 池。
- PBO 异步回读。
- GPU 深度与 CPU 参考测试。

## Phase 3：回转母线解析修正

交付：
- Profile Segment GPU 数据布局。
- segmentId/instanceId 传递。
- 直线母线解析求交。
- 圆弧母线迭代求交。
- 边界情况测试。
- 修正前后误差报告。

## Phase 4：Dexel 边界与四棱柱表面重建

交付：
- 端点提取。
- 相邻射线区间匹配。
- 候选四棱柱生成。
- 重叠/交叠面处理。
- XYZ 方向可靠性筛选和互补。
- 网格焊接、法线、拓扑验证。
- 基准几何测试。

## Phase 5：Chunk Mesh Cache 与局部 GPU 更新

交付：
- Chunk Manager。
- Dirty Tracker。
- Dexel Ray → Chunk 映射。
- Halo Snapshot。
- 异步网格构建。
- CPU/GPU 双缓冲。
- VBO/EBO 局部上传。
- 相机变化不触发重建的测试。

## Phase 6：性能优化

交付：
- FBO 池容量策略。
- PBO 环形缓冲。
- Chunk 尺寸调优。
- 多运动段批处理。
- GPU buffer 复用。
- 可选 LOD。
- 可选局部 Surface Voxel/SDF（只有明确需求时实施）。

---

# 19. Agent 的编码执行规范

Agent 必须遵守：

1. 先读工程代码，确认已有实现，再提出改造方案。
2. 不要在第一轮就批量创建文件或重写架构。
3. 每个阶段先定义数据结构、接口和测试，再写实现。
4. CPU 参考算法先实现，GPU 算法随后实现并与 CPU 对照。
5. Tri-Dexel 必须保留 X/Y/Z 三个方向，不能退化为单方向高度场。
6. 每条 Dexel 射线必须支持多个材料区间。
7. 必须判断扫掠体射线是单区间还是多区间；不能静默用 Bottom/Top 填满中间空隙。
8. 回转母线解析只应用于适配的轴对称刀具。
9. 端点不是完整网格，必须实现区间匹配、四棱柱/面片构造、方向互补和拓扑验证。
10. 不得把论文 B 的 VDB 分层模型算法误用于 Tri-Dexel 流程。
11. 不得全局体素化工件。
12. 不得每次切削重建完整毛坯网格。
13. 不得让 UI 线程执行重型任务。
14. 不得让 Surface Cache 成为材料真值。
15. 不得因相机变化重建世界空间 Chunk Mesh。
16. 所有任务带版本号，过期结果不得覆盖新结果。
17. 每个阶段提交后报告：修改文件、算法说明、时间/空间复杂度、测试结果、未解决问题。
18. 若论文没有给出某项实现细节，必须标注为工程设计/待验证，不得宣称是论文原算法。
19. 对任何近似算法，必须说明假设条件、误差来源和 fallback。
20. 不允许通过删除测试或放宽容差来“修复”算法失败。

## 19.1 Agent 第一轮提示词

```text
请先阅读本技术方案和当前代码仓库，不要立即编写代码。

第一阶段：工程审计
1. 检查项目语言、构建系统、C++ 标准、Qt 版本、OpenGL 版本。
2. 找到现有 Tri-Dexel 的 X/Y/Z 数据结构、初始化、区间布尔实现。
3. 找到刀具参数、刀具表面网格、NC 刀位姿插补实现。
4. 找到 GPU sweep 渲染、FBO、深度采样、GPU->CPU 回读实现。
5. 找到毛坯表面重建和显示代码。
6. 确认 OpenGL context 所属线程和当前线程模型。

第二阶段：差距分析
输出：
- 可以直接复用的类/函数/文件；
- 需要修改的模块；
- 需要新增的模块；
- 数据结构和坐标约定风险；
- 多区间扫掠风险；
- GPU/CPU 同步风险；
- 当前表面重建算法的拓扑风险。

第三阶段：最小实现计划
优先实现 CPU Tri-Dexel 区间布尔和单元测试，不要先做 GPU 优化或大规模重构。

编码时必须遵循：
Tri-Dexel 是唯一材料真值；
显示网格是派生缓存；
只更新 Dirty Chunk；
每个异步结果必须带版本号；
不得全局 Voxel 化；
不得把 Dexel 端点直接当作完整三角网格。
每个阶段完成后提供修改文件清单、算法解释和测试结果。
```

---

# 20. 参考资料与归属说明

1. **Inui, Masatomo; Umezu, Nobuyuki.** “Implementation of a 5-Axis Milling Simulation System Using Triple Dexel Models.” *精密工学会誌*, Vol.76, No.3, 2010, pp.361–366.  
   本方案引用其 Tri-Dexel、五轴刀具运动离散、GPU 深度缓冲扫掠体采样、CPU Dexel 布尔、View-Dexel 和 AABB 局部显示思想。

2. **李纪倡.**《基于离散建模的五轴铣削仿真系统的设计与实现》. 华南理工大学硕士学位论文，2025。  
   本方案引用其 TriDexel 数据模型、STL 初始化、OpenGL 实例化扫掠体采样、FBO 池、回转母线 GPU 深度修正、CPU 区间布尔以及四棱柱表面重建和 XYZ 互补思想。

3. **工程扩展说明：** Chunk Mesh Cache、Dirty Chunk、Halo、版本控制、PBO 环形缓冲、双缓冲、异步任务和局部 Surface Voxel 均为本方案面向现代工程实现提出的设计，不属于上述论文已明确给出的完整实现。

---

# 21. 最终技术选型

第一版最终采用：

**Tri-Dexel（唯一材料真值）  
+ GPU Instanced Sweep Sampling  
+ GPU Revolved-Profile Depth Correction  
+ FBO Pool / PBO Readback  
+ CPU Multi-Interval Boolean Difference  
+ Dexel Boundary / Quad-Prism Surface Reconstruction  
+ XYZ Cross-Direction Complement  
+ 3D Chunk Mesh Cache  
+ GPU VBO/EBO Local Update**

不采用：
- 全局稠密 Voxel。
- 全局 OpenVDB 工件实体。
- View-Dexel 作为唯一显示缓存。
- 全局每帧重建网格。

可选扩展：
- 局部 Surface Voxel / Narrow Band SDF。
- 多级 LOD。
- GPU 边界网格后处理。
- 更完善的多区间扫掠体深度提取。

**验收重点：** 材料去除正确、GPU/CPU 深度一致、表面拓扑稳定、薄壁和孔洞不误连接、Chunk 边界无裂缝、相机变化不触发几何重建、内存随 Dexel/活动边界/Chunk 网格增长，而不是随完整三维包围盒体积立方增长。
