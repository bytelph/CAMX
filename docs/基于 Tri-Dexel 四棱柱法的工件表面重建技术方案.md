# 基于 Tri-Dexel 四棱柱法的工件表面重建技术方案

**面向五轴 CAM 切削仿真系统 | C++ / OpenGL | Agent 编码实现规范**

版本：2.0

---

# 1. 项目目标

## 1.1 开发目标

开发一个基于 Tri-Dexel 数据模型的工件表面重建模块。

系统在切削过程中，通过 GPU 扫掠体深度采样和 CPU 区间布尔运算更新 Tri-Dexel 材料状态，再使用四棱柱算法将更新后的 Tri-Dexel 数据转换为三角网格，供 OpenGL 实时显示。

本模块重点解决：

1. 单方向 Dexel 表面重建时的边缘精度损失。
2. 相邻 Dexel 区域重建面片时的连接问题。
3. 四棱柱之间重叠产生的内部面片。
4. 棱柱交并关系造成的局部边界变化。
5. XYZ 三方向重建结果的互补和重复面处理。
6. 切削过程中局部区域的表面更新。
7. 多区间 Dexel、孔洞、薄壁和复杂曲面的重建问题。

## 1.2 总体技术路线

```text
                  NC 刀位数据
                       |
                       v
                 五轴刀具位姿插补
                       |
                       v
             OpenGL 刀具实例化渲染
                       |
                       v
               GPU 扫掠体深度采样
                       |
                       v
             回转母线参数深度矫正
                       |
                       v
               GPU 深度数据回读
                       |
                       v
             Tri-Dexel 区间布尔差
                       |
                       v
                更新工件材料状态
                       |
                       v
          +------------+------------+
          |            |            |
          v            v            v
       X-Dexel      Y-Dexel      Z-Dexel
          |            |            |
          v            v            v
       四棱柱构造    四棱柱构造    四棱柱构造
          |            |            |
          v            v            v
       棱柱交并处理  棱柱交并处理  棱柱交并处理
          |            |            |
          v            v            v
       灰域顶点提取  灰域顶点提取  灰域顶点提取
          |            |            |
          v            v            v
       外露壁面三角化 外露壁面三角化 外露壁面三角化
          |            |            |
          +------------+------------+
                       |
                       v
              XYZ 三方向互补合并
                       |
                       v
                网格拓扑检查
                       |
                       v
                Chunk 局部更新
                       |
                       v
                 OpenGL 显示
```

**核心原则：**

- Tri-Dexel 是工件材料状态的权威数据。
- 四棱柱是由 Dexel 数据构造的局部几何单元。
- 四棱柱交并处理用于提取工件真实外露边界。
- 最终输出的是三角面片网格。
- OpenGL 只负责显示，不负责改变材料状态。

---

# 2. 论文算法依据

## 2.1 第 2.4.1 节：四棱柱算法

论文对四棱柱算法的描述包括以下步骤：

1. 利用网格中相邻四方区域的 Dexel 信息，计算每个单元格内的四棱柱形状。
2. 将原始 Dexel 数据转换为一组垂直四棱柱体。
3. 对四棱柱体的四条棱柱深度数据执行特定布尔运算。
4. 计算四棱柱之间的交集和并集。
5. 获取灰域。
6. 在灰域中选择用于构建三角面片的顶点。
7. 移除重叠部分，保证表面水密。
8. 将收集的顶点与四棱柱壁面三角化，生成可渲染的表面模型。

论文还指出，四棱柱法继承了单方向 Dexel 的缺陷：接近垂直的区域会损失精度，垂直区域边缘表现较差。

针对 Tri-Dexel，论文采用 XYZ 三个方向分别重建的策略。当某个方向生成的面片接近垂直或者坡度超过阈值时，丢弃该方向对应面片，使用另外两个方向的面片进行补充。

### 重要的论文边界

论文没有在第 2.4.1 节完整列出以下内容：

- 灰域的完整数学定义；
- 四棱柱所有交并情况的判定表；
- 任意部分重叠面的精确裁剪公式；
- 所有退化拓扑的处理规则；
- 动态阈值的固定数值。

因此，本文后续给出的面片裁剪、空间索引、拓扑检查和多区间处理，是为了让 Agent 能够实际编码而提出的工程实现方案。不能将这些补充描述为论文明确给出的公式。

## 2.2 第 3.2 节：Tri-Dexel 数据模型

论文中的 Tri-Dexel 由三个相互正交且独立的单向 Dexel 模型组成。

每个单向 Dexel 模型具有：

- 二维等距采样网格；
- 与采样方向平行的射线；
- 每条射线与实体相交形成的多个 Dexel 区间；
- 每个区间记录 start 和 end；
- 多个 Dexel 节点按照深度升序连接成链表。

例如 Z-Dexel：

```text
               Z 方向
                 ^
                 |
            +----|----+
            |    |    |
            |    |    |
            +----|----+
                 |
                 |
             DexelLine
```

单条射线可能存在多个实体区间：

```text
Z 方向：

     空气
       |
   [80,100]  材料
       |
       空气
       |
   [30,50]   材料
       |
       空气
       |
    [0,10]   材料
       |
```

实际存储时按照深度升序排列：

```text
[0,10] -> [30,50] -> [80,100]
```

Tri-Dexel 通过 X、Y、Z 三个方向的射线信息互相补充，减少单方向采样造成的边缘信息丢失。

## 2.3 第 4.2 节：切削与材料更新

第 4.2 节研究的是 Tri-Dexel 模型的并行化加工仿真。

它的处理链路是：

1. 将相邻刀具位姿离散为多个子位姿。
2. 使用 OpenGL Instanced Rendering 绘制刀具实例。
3. 使用 FBO 和深度测试获取扫掠体深度。
4. 将深度数据传回 CPU。
5. 对工件 Tri-Dexel 射线执行区间布尔差。
6. 更新工件材料状态。

第 4.2.2 节进一步利用回转母线的 Line、Arc 参数，在 GPU 端修正离散刀具表面采样深度。

这些步骤负责准确更新 Tri-Dexel，而不是负责最终工件三角网格的重建。

---

# 3. 总体模块设计

建议把表面重建独立成一个模块，不要直接将四棱柱代码混入 Tri-Dexel 布尔运算。

```text
TriDexel/
    DexelGrid
    DexelArray
    DexelNode
    DexelBoolean

SurfaceReconstruction/
    PrismBuilder
    PrismBoolean
    GrayRegionExtractor
    PrismFaceExtractor
    TriangleBuilder
    DirectionalSurfaceBuilder
    TriDexelSurfaceMerger
    SurfaceMeshValidator

Rendering/
    ChunkMeshCache
    OpenGLMeshBuffer
    SurfaceRenderObject
```

## 3.1 数据职责

| 模块 | 职责 |
|---|---|
| TriDexel | 保存工件材料状态 |
| PrismBuilder | 由相邻 Dexel 信息构造四棱柱 |
| PrismBoolean | 处理四棱柱交并关系 |
| GrayRegionExtractor | 提取边界候选顶点 |
| PrismFaceExtractor | 识别外露壁面和重叠面 |
| TriangleBuilder | 生成三角面片 |
| DirectionalSurfaceBuilder | 单方向四棱柱重建 |
| TriDexelSurfaceMerger | XYZ 方向互补合并 |
| SurfaceMeshValidator | 网格质量检查 |
| ChunkMeshCache | 缓存和更新局部显示网格 |

---

# 4. 四棱柱几何构造

## 4.1 基本构造思想

四棱柱算法以相邻 Dexel 射线形成的局部网格区域为基础。

以 Z-Dexel 为例，二维网格中存在四个相邻采样位置：

```text
P00 -------- P10
 |             |
 |             |
 |    Cell     |
 |             |
 |             |
P01 -------- P11
```

四个位置分别对应四条 Dexel 射线。

每条射线记录材料区间：

```cpp
struct DexelInterval
{
    double start;
    double end;
};

using DexelIntervals = std::vector<DexelInterval>;
```

对于四条射线中相互对应的材料区间，读取四个 start 和四个 end，构造局部四棱柱。

需要注意：论文给出了相邻区域构造四棱柱的原理，但没有公开全部区间对应和拓扑分支的具体计算公式。Agent 需要将区间匹配作为独立算法实现，不能简单把每条射线的第一个区间强制连接。

## 4.2 四棱柱顶点

以 Z-Dexel 为例：

四个底部顶点：

```text
P00s = (x0, y0, z00_start)
P10s = (x1, y0, z10_start)
P11s = (x1, y1, z11_start)
P01s = (x0, y1, z01_start)
```

四个顶部顶点：

```text
P00e = (x0, y0, z00_end)
P10e = (x1, y0, z10_end)
P11e = (x1, y1, z11_end)
P01e = (x0, y1, z01_end)
```

组成：

- 底面；
- 顶面；
- 四个侧面。

示意：

```text
             P01e -------- P11e
            / |           / |
           /  |          /  |
       P00e -------- P10e   |
          |   |         |   |
          |   P01s -----|---P11s
          |  /          |  /
          | /           | /
       P00s -------- P10s
```

对于 X-Dexel 和 Y-Dexel，只改变坐标轴映射。

## 4.3 四棱柱数据结构

```cpp
enum class DexelAxis
{
    X,
    Y,
    Z
};

struct PrismVertex
{
    Vec3d position;
};

struct PrismCell
{
    PrismVertex vertices[8];

    DexelAxis sourceAxis;

    uint32_t cellU;
    uint32_t cellV;

    uint32_t intervalId;

    AABB bounds;
};
```

要求：

1. 所有顶点使用统一世界坐标。
2. 保留来源方向和原始 cell 索引。
3. 保存 AABB，方便后续空间查询。
4. 保留区间 ID，避免不同材料层错误连接。
5. 所有几何计算优先使用 double。

## 4.4 多区间匹配

一条 Dexel 射线可能有多个材料区间。

例如：

```text
Ray A: [0,10], [30,50]
Ray B: [0,12], [32,48]
Ray C: [0,11], [31,49]
Ray D: [0,13], [33,47]
```

这些区间具有明确的层次对应关系，可以构造两组局部四棱柱。

但以下情况不能简单按区间数组下标匹配：

```text
Ray A: [0,10], [30,50]
Ray B: [0,10], [20,25], [30,50]
```

如果强制按下标连接，就可能将不同实体层连接在一起。

工程实现建议：

1. 收集四条射线的所有 start/end 深度。
2. 将深度事件排序。
3. 按深度划分局部区间。
4. 查询各射线在每个深度范围内的材料占据状态。
5. 根据占据关系构造对应棱柱片段。
6. 不同材料连通分支必须独立处理。
7. 对不具备明确对应关系的区域进行局部拓扑检查。

这是多区间场景的工程补充，不是论文给出的完整原始公式。

---

# 5. 四棱柱布尔运算与灰域提取

这是整个四棱柱算法最重要的部分。

## 5.1 为什么不能直接连接四棱柱

如果直接将每个四棱柱的六个面全部三角化，再将所有三角形合并，会出现：

- 相邻四棱柱内部面没有删除；
- 重叠区域出现双层面；
- 部分覆盖区域出现残留三角形；
- 共享边不一致；
- 最终表面出现裂缝或非流形边。

因此，四棱柱的表面不能简单理解为所有局部棱柱表面的集合。

真正需要的是：

**四棱柱集合的外部边界。**

## 5.2 棱柱交并处理

论文描述对四棱柱的深度数据执行布尔运算，计算所有四棱柱的交集和并集。

工程上可以将每个棱柱的候选壁面分为：

```text
Top
Bottom
Side0
Side1
Side2
Side3
```

每个面都需要与邻近四棱柱进行关系判断。

定义候选面：

```cpp
struct PrismFace
{
    std::vector<Vec3d> vertices;

    Vec3d normal;

    AABB bounds;

    uint32_t prismId;

    FaceType type;
};
```

建议将面片分为三种状态：

| 状态 | 几何意义 | 处理方式 |
|---|---|---|
| Internal | 面片两侧均属于材料内部 | 删除 |
| External | 面片一侧为材料，另一侧为空气 | 保留 |
| Partial | 只有部分区域外露 | 裁剪后保留外露部分 |

不能只用面片中心点判断整个面是否外露，因为部分覆盖面可能只在局部发生重叠。

## 5.3 空间加速结构

不要让每个面片都与全部四棱柱进行相交检测。

建议建立四棱柱 AABB 空间索引。

第一版可以使用：

- Uniform Grid；
- BVH；
- AABB Tree。

查询流程：

```text
Candidate Face
      |
      v
计算 Face AABB
      |
      v
查询相交 AABB 的邻近 Prism
      |
      v
执行精确几何关系判断
      |
      v
得到 Internal / External / Partial
```

对于规则 Dexel 网格，优先利用网格索引限制候选范围，再用 AABB 进行过滤。

## 5.4 部分重叠面裁剪

对于 Partial 面，必须识别真正外露的多边形区域。

建议：

1. 将候选面投影到自身局部二维坐标平面。
2. 将邻近棱柱与候选面的相交区域转换到二维。
3. 求出覆盖多边形。
4. 从原候选面中减去覆盖区域。
5. 得到剩余外露多边形。
6. 对剩余多边形执行三角化。

工程实现可以使用成熟的二维多边形布尔库，也可以在第一阶段实现仅支持凸多边形的裁剪算法。

必须注意：二维投影裁剪只适用于候选面和相交区域能够稳定投影到同一平面参数域的情况。退化共面、近似共面和复杂非凸区域需要专门处理。

## 5.5 灰域提取

论文将四棱柱交并关系产生的灰域作为三角面片顶点的来源。

实现时将灰域提取设计成独立模块：

```cpp
class GrayRegionExtractor
{
public:

    GrayRegionResult extract(
        const std::vector<PrismCell>& prisms,
        const PrismSpatialIndex& index);
};
```

建议输出：

```cpp
struct GrayRegionResult
{
    std::vector<Vec3d> boundaryVertices;

    std::vector<Polygon3d> exposedPolygons;

    std::vector<uint32_t> sourcePrismIds;
};
```

具体处理：

1. 从棱柱交并关系中获得候选边界。
2. 计算棱柱壁面与相交区域的交点。
3. 将交点归属到对应壁面。
4. 删除位于最终材料内部的候选点。
5. 合并空间位置重复的顶点。
6. 形成外露多边形边界。

**注意：论文没有公开灰域的完整公式。Agent 必须把灰域判定规则作为独立、可测试的工程实现，不得仅凭“灰色区域”三个字自行猜测一个不可靠的几何规则。**

---

# 6. 三角面片生成

## 6.1 三角化输入

三角化的对象不是全部四棱柱，而是经过交并处理和重叠移除后留下的外露壁面。

输入：

```cpp
struct ExposedPolygon
{
    std::vector<Vec3d> boundary;

    Vec3d normal;

    uint32_t sourcePrismId;
};
```

输出：

```cpp
struct SurfaceTriangle
{
    uint32_t i0;
    uint32_t i1;
    uint32_t i2;

    DexelAxis sourceAxis;
};
```

## 6.2 三角化规则

对于三角形：

直接生成一个三角面片。

对于四边形：

使用固定的对角线规则，保证相邻区域对共享四边形采用一致的剖分方式。

对于一般简单多边形：

采用 Ear Clipping 或成熟的二维多边形三角化方法。

必须处理：

- 顶点顺序；
- 自交多边形；
- 零面积面片；
- 重复顶点；
- 共享边；
- 面片朝向。

## 6.3 法向计算

三角形法向：

\[
n = \frac{(v_1-v_0)\times(v_2-v_0)}
{\|(v_1-v_0)\times(v_2-v_0)\|}
\]

法向必须指向材料外部。

不能只根据 Dexel 的正方向确定所有三角形法向，因为同一方向重建的顶面和底面朝向相反。

建议通过材料内外测试修正方向。

---

# 7. Tri-Dexel XYZ 三方向互补

## 7.1 为什么需要三个方向

单方向 Dexel 在接近垂直的区域容易丢失精度。

例如 Z-Dexel：

```text
       Z
       ^
       |
       |     |
       |     |
       |     |
       |     |
       +-----+------> X
```

Z 方向射线难以准确表达某些竖直侧壁的边界细节。

因此论文对 X、Y、Z 三个方向分别执行四棱柱表面重建，再利用方向之间的互补关系改善表面完整性。

## 7.2 单方向动态阈值

对某方向生成的面片，根据面片法向与 Dexel 采样方向的夹角判断其是否可靠。

定义：

- \(n\)：面片单位法向；
- \(d\)：Dexel 采样方向单位向量；
- \(\theta_{\max}\)：阈值角度。

计算：

\[
\theta=\arccos(|n\cdot d|)
\]

当面片接近与采样方向垂直时，该方向的面片可靠性降低。

为了减少计算量，可以使用：

\[
|n\cdot d| < \cos(\theta_{\max})
\]

作为筛选条件。

论文没有给出统一的阈值数值，必须通过不同曲面、网格间距和加工案例标定。

配置：

```cpp
struct DirectionalFilterConfig
{
    double maxAngleDeg;
};
```

## 7.3 XYZ 合并

处理步骤：

```text
X-Dexel 四棱柱重建
          |
          v
X 方向阈值筛选
          |
          +-------------------+
                              |
Y-Dexel 四棱柱重建             |
          |                   |
          v                   |
Y 方向阈值筛选                 |
          |                   |
          +-------------------+
                              |
Z-Dexel 四棱柱重建             |
          |                   |
          v                   |
Z 方向阈值筛选                 |
          |                   |
          +-------------------+
                              |
                              v
                    XYZ 面片互补合并
                              |
                              v
                       重复面处理
                              |
                              v
                       顶点焊接
                              |
                              v
                       法向统一
                              |
                              v
                       网格质量检查
```

不能直接将三个 Mesh 的三角形数组 Append 到一起。

需要识别不同方向生成的重复面和重叠面。

建议每个三角形保存：

```cpp
struct TriangleMetadata
{
    DexelAxis sourceAxis;

    uint32_t sourceCellId;

    Vec3d normal;

    AABB bounds;
};
```

后续根据空间位置、面片法向、面积和局部材料边界关系判断是否重复。

**特别注意：** XYZ 互补是论文提出的主要思想，但不能假设简单合并就能自动得到严格水密的流形网格。复杂拓扑仍需额外验证。

---

# 8. 与第 4.2 节 GPU 切削算法集成

## 8.1 总体数据流

```text
刀具位姿 LastPosture
        |
        v
刀具位姿 TargetPosture
        |
        v
生成中间刀具位姿集合
        |
        v
OpenGL Instanced Rendering
        |
        v
GPU 扫掠体深度采样
        |
        v
FBO 保存 Bottom / Top
        |
        v
回转母线参数解析深度矫正
        |
        v
深度数据传回 CPU
        |
        v
Tri-Dexel 区间布尔差
        |
        v
更新材料数据
        |
        v
标记受影响区域
        |
        v
四棱柱表面重建
```

## 8.2 GPU 扫掠体深度采样

根据论文第 4.2.1 节：

1. 计算刀具扫掠体 AABB。
2. 根据工件 AABB 和扫掠体 AABB 确定采样范围。
3. 根据 Dexel 网格计算像素索引。
4. 从 FBO 池提取自定义帧缓冲。
5. 构建刀具表面模型 VAO。
6. 将刀具位姿矩阵集合通过 SSBO 传给 GPU。
7. 执行 OpenGL 实例化渲染。
8. 顶点着色器进行实例变换和坐标轴置换。
9. 片元阶段通过深度测试提取深度。
10. 将深度数据保存到浮点纹理。
11. 将结果传回 CPU。

论文使用 `GL_RG32F` 自定义帧缓冲纹理存储深度数据。

工程注意：

- 应区分 OpenGL 非线性深度缓冲值与世界坐标线性深度。
- 采样方向必须与对应 Dexel 射线方向一致。
- Bottom 和 Top 必须保持统一坐标约定。
- 采样范围应限制在扫掠体和工件相交的 ROI。

## 8.3 回转母线参数深度矫正

第 4.2.2 节针对回转母线刀具模型进行深度矫正。

论文将刀具母线分解为：

- Line 直线段；
- Arc 圆弧段。

GPU 通过刀具实例 ID、刀具 ID、母线段 ID 等信息找到当前采样位置对应的刀具参数。

Line 段通过回转面解析求交，计算理想深度与面片采样深度的差值。

Arc 段则利用圆弧参数进行深度求解，论文进一步讨论了四次方程求根和黄金分割搜索等方法。

这一阶段只负责提高扫掠体深度采样精度。

表面重建模块不需要重复实现刀具母线求交。

## 8.4 Tri-Dexel 区间布尔差

对每条 Dexel 射线：

- 原材料区间集合：W
- 扫掠体区间集合：S
- 更新后材料区间：W' = W \ S

例如：

```text
原材料：
[0,100]

扫掠体：
[20,40]

布尔差：
[0,20] U [40,100]
```

多个扫掠区间：

```text
原材料：
[0,100]

扫掠体：
[20,40] U [60,80]

布尔差：
[0,20] U [40,60] U [80,100]
```

更新完成后：

1. 保持区间深度升序。
2. 删除无效区间。
3. 合并允许合并的相邻区间。
4. 更新对应 Dexel 链表。
5. 增加材料状态版本号。
6. 标记需要重建的空间区域。

---

# 9. Chunk 局部表面重建

## 9.1 为什么需要 Chunk

如果每次刀具移动后都重新构建整个工件的四棱柱和三角网格，会产生大量不必要计算。

论文第 4.2 节解决的是 GPU 扫掠体采样和材料布尔效率；Chunk 局部表面更新属于工程层面的扩展。

建议采用：

**全局 Tri-Dexel 材料状态 + 局部四棱柱重建 + Chunk Mesh 缓存。**

## 9.2 Dirty 区域计算

根据本次扫掠体 AABB：

```cpp
AABB sweptBounds;
```

计算受影响的区域：

```cpp
AABB dirtyBounds =
    intersect(sweptBounds, workpieceBounds);
```

考虑四棱柱需要访问相邻射线，实际重建区域需要扩展邻域。

```cpp
AABB rebuildBounds =
    expand(dirtyBounds, haloDistance);
```

将该区域转换为 Chunk 索引范围。

## 9.3 Halo 机制

Chunk 边缘的四棱柱可能需要访问相邻 Chunk 的 Dexel 数据。

因此每个 Chunk 应包含：

- Core：实际归属该 Chunk 的区域；
- Halo：用于计算邻接关系的外围数据。

Halo 只提供邻域数据，不能重复输出其他 Chunk 的面片。

## 9.4 Chunk 缓存

```cpp
struct ChunkSurfaceCache
{
    uint32_t chunkId;

    uint64_t stockVersion;

    uint64_t meshVersion;

    SurfaceMesh mesh;

    bool dirty;
};
```

每次切削更新：

1. 更新 Tri-Dexel。
2. 找到 Dirty Chunk。
3. 使用 Chunk + Halo 读取 Dexel 数据。
4. 构造局部四棱柱。
5. 执行交并处理。
6. 提取外露壁面。
7. 三角化。
8. 更新 Chunk Mesh。
9. 在渲染线程上传 VBO/EBO。

异步重建任务必须带版本号，防止旧任务覆盖新工件状态。

---

# 10. C++ 接口设计

## 10.1 基础数据结构

```cpp
struct SurfaceVertex
{
    Vec3f position;

    Vec3f normal;
};

struct SurfaceTriangle
{
    uint32_t i0;
    uint32_t i1;
    uint32_t i2;

    DexelAxis sourceAxis;
};

struct SurfaceMesh
{
    std::vector<SurfaceVertex> vertices;

    std::vector<SurfaceTriangle> triangles;
};
```

## 10.2 四棱柱构造

```cpp
class PrismBuilder
{
public:

    std::vector<PrismCell> build(
        const DexelGridView& grid,
        const IndexRect& roi);
};
```

## 10.3 四棱柱布尔

```cpp
class PrismBoolean
{
public:

    PrismBooleanResult compute(
        const std::vector<PrismCell>& prisms);
};
```

## 10.4 灰域提取

```cpp
class GrayRegionExtractor
{
public:

    GrayRegionResult extract(
        const PrismBooleanResult& booleanResult);
};
```

## 10.5 单方向重建

```cpp
class DirectionalSurfaceBuilder
{
public:

    SurfaceMesh build(
        const DexelGridView& grid,
        const IndexRect& roi,
        const SurfaceRebuildConfig& config);
};
```

## 10.6 Tri-Dexel 重建入口

```cpp
class TriDexelSurfaceReconstructor
{
public:

    SurfaceMesh rebuild(
        const DexelGridView& xGrid,
        const DexelGridView& yGrid,
        const DexelGridView& zGrid,
        const AABB& roi,
        const SurfaceRebuildConfig& config);
};
```

## 10.7 网格验证

```cpp
class SurfaceMeshValidator
{
public:

    MeshValidationResult validate(
        const SurfaceMesh& mesh);
};
```

---

# 11. Agent 实现伪代码

## 11.1 单方向四棱柱重建

```text
BuildDirectionalSurface(grid, roi):

    1. 创建空 Prism 集合

    2. 遍历 roi 中每个相邻四方网格区域

    3. 读取四条 Dexel 射线的材料区间

    4. 根据区间深度和对应关系
       构造局部四棱柱

    5. 为每个 Prism 计算 AABB

    6. 建立 Prism 空间索引

    7. 遍历 Prism 的六个候选壁面

    8. 查询可能与候选壁面相交的邻近 Prism

    9. 判断候选面：
       Internal：删除
       External：保留
       Partial：执行面片裁剪

   10. 从外露壁面和交并边界提取灰域候选顶点

   11. 对外露多边形执行三角化

   12. 统一面片法向

   13. 删除退化三角形

   14. 返回单方向 SurfaceMesh
```

## 11.2 Tri-Dexel 三方向合并

```text
RebuildTriDexelSurface(X, Y, Z):

    1. BuildDirectionalSurface(X)

    2. BuildDirectionalSurface(Y)

    3. BuildDirectionalSurface(Z)

    4. 根据各方向采样方向和面片法向
       执行动态阈值筛选

    5. 合并三个方向保留的面片

    6. 检查空间重叠和重复面

    7. 合并重复顶点

    8. 统一三角面片方向

    9. 检查边界边和非流形边

   10. 返回最终 SurfaceMesh
```

---

# 12. 网格质量检查

每次重建完成后至少检查：

| 检查项 | 目的 |
|---|---|
| 退化三角形 | 防止零面积面片 |
| 重复三角形 | 防止双层表面 |
| 反向重复三角形 | 防止内部面残留 |
| 法向一致性 | 保证显示和后续处理正确 |
| 边界边 | 检查表面是否存在裂缝 |
| 非流形边 | 检查复杂交汇拓扑 |
| 顶点焊接 | 消除重复顶点 |
| Chunk 接缝 | 检查局部重建是否连续 |

注意：对于包含孔洞的封闭工件，孔洞内壁也属于工件表面。不能将孔洞误判为网格缺陷。

---

# 13. 测试用例

## 13.1 基础几何测试

1. 立方体；
2. 长方体；
3. 圆柱体；
4. 球体；
5. 圆锥体；
6. 带孔圆柱；
7. 两个分离实体；
8. 薄壁实体；
9. 斜面实体；
10. 近垂直侧壁。

## 13.2 切削测试

1. 三轴直线切削；
2. 三轴圆弧切削；
3. 五轴刀轴方向变化；
4. 球头刀曲面切削；
5. 圆角刀台阶切削；
6. 连续多段 NC 加工；
7. 薄壁区域加工；
8. 切削后产生多个分离材料区间。

## 13.3 重点验证

对每个测试模型比较：

- 原始 Tri-Dexel 数据；
- 单方向四棱柱重建；
- XYZ 三方向互补重建；
- 全局重建；
- Chunk 局部重建。

重点检查边缘突变、面片重叠、局部裂缝和薄壁丢失。

---

# 14. Agent 分阶段开发任务

## Phase A：工程审计

先阅读当前项目代码，不立即修改代码。

确认：

- Tri-Dexel XYZ 数据结构；
- Dexel 多区间存储；
- 当前区间布尔实现；
- GPU 深度采样实现；
- 工件表面显示实现；
- OpenGL 版本和线程管理；
- Chunk 或局部更新机制。

输出项目现有代码结构和复用建议。

## Phase B：单方向四棱柱构造

实现：

- Dexel 相邻网格访问；
- 四棱柱顶点生成；
- 多区间对应关系；
- 四棱柱 AABB；
- 四棱柱线框调试显示。

先不实现 XYZ 合并。

## Phase C：交并与灰域提取

实现：

- 棱柱空间索引；
- 候选壁面生成；
- 棱柱交并关系；
- 内部面剔除；
- 部分覆盖面裁剪；
- 灰域候选顶点提取。

此阶段必须通过立方体、长方体、圆柱体测试。

## Phase D：表面三角化

实现：

- 外露多边形三角化；
- 顶点去重；
- 法向修正；
- 退化三角形删除；
- 网格验证。

## Phase E：XYZ 三方向互补

实现：

- X-Dexel 重建；
- Y-Dexel 重建；
- Z-Dexel 重建；
- 动态阈值；
- 三方向面片合并；
- 重复面处理。

重点验证近垂直面、尖角和薄壁。

## Phase F：GPU 切削集成

接入：

- OpenGL 扫掠体深度采样；
- 回转母线参数深度矫正；
- Tri-Dexel 区间布尔差；
- 材料状态更新；
- 表面重建触发。

## Phase G：Chunk 局部更新

实现：

- Dirty ROI；
- Halo；
- Chunk 缓存；
- 后台重建；
- 渲染线程 VBO/EBO 更新；
- 版本号管理。

---

# 15. 最终开发约束

1. 不允许将四棱柱法替换为 Marching Cubes 作为主重建方法。
2. 不允许直接连接相邻 Dexel 端点后就认为表面拓扑正确。
3. 不允许把全部四棱柱的六个面直接合并成最终 Mesh。
4. 不允许只用面片中心点判断部分重叠。
5. 不允许将 XYZ 三方向网格无条件 Append。
6. 不允许只处理每条 Dexel 的第一个区间。
7. 不允许通过全局平滑掩盖拓扑错误。
8. 不允许表面 Mesh 反向修改 Tri-Dexel 材料状态。
9. 不允许每次切削后无条件重建整个工件。
10. 不允许在未验证局部拓扑的情况下宣称水密。

**最终架构：GPU 负责扫掠体深度采样，CPU 负责 Tri-Dexel 材料布尔，四棱柱法负责工件表面重建，XYZ 三方向负责边缘互补，Chunk 负责局部更新，OpenGL 负责实时显示。**

---

# 16. 参考论文

李纪倡：《基于离散建模的五轴铣削仿真系统的设计与实现》，华南理工大学硕士学位论文。

重点参考：

- 第 2.4.1 节：四棱柱算法；
- 第 3.2 节：TriDexel 建模方法；
- 第 4.2.1 节：面向 TriDexel 的五轴扫掠体 OpenGL 表面建模采样算法；
- 第 4.2.2 节：基于回转母线参数解析的扫掠体并行优化算法。

**论文原理与工程扩展必须在代码注释和技术设计记录中分别标注。**