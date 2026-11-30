# 仿真内核(Sim)开发计划与技术方案

> 复现论文《基于离散建模的五轴铣削仿真系统的设计与实现》(李纪倡) 的**几何切削仿真**,按论文**主路线**(自研「八叉树 + 有向距离场 SDF」)实现。
> 本文档是 `PLAN.md` §6.3 的细化与修订,以论文正文主体篇幅(第 3.3.2.1、3.4、4.3.1.1、4.3.2.1 节)为算法依据。

---

## 1. 目标与范围

### 1.1 目标

在 CAMX 的 `src/Sim` 模块实现一个**几何切削仿真内核**(材料去除仿真),给定毛坯、刀具与刀路(CLData),输出被铣削后的工件几何,并可渲染与导出。

### 1.2 范围(本方案做什么/不做什么)

| 做 | 不做(后续阶段) |
|---|---|
| 工件离散建模:自研八叉树 + SDF | 物理仿真(力/热/颤振/变形) |
| 刀具建模:回转母线(5 参数→Line/Arc) | 机床运动学仿真(RTCP/旋转轴) |
| 扫掠体 SDF(解析 + 迭代搜索) | TriDexel 内核(论文另一条腿,留作扩展) |
| 布尔减(材料去除) | OpenVDB 后端(留作可选优化) |
| Marching Cubes 表面重构 | 碰撞/过切判定的产品化 |
| 静态细分重构(动态低模—静态高模) | |

### 1.3 对齐的既有设计

- `CLAUDE.md`:严格分层;`Sim` 为 **Qt-free** 内核,复用给 GUI / MCP / 无头批处理。
- `PLAN.md` §6.1:CLData(ISO 3592/APT)是核心中间层;§6.3:几何仿真第一优先。
- 渲染走现有 `Graphics` 模块(OCCT AIS),Sim 不直接依赖 Qt/OCCT 渲染,只输出三角网格。

---

## 2. 论文方法综述

### 2.1 论文在做什么

论文的「几何仿真」是纯**材料去除仿真**:工件用离散模型表达,刀具沿刀路运动形成**扫掠体**,工件与扫掠体做**布尔差**(减料),再**表面重构**渲染。论文给出两套内核并各自对标 VERICUT:

| 内核 | 数据结构 | 布尔 | 重构 | 特点 |
|---|---|---|---|---|
| TriDexel | 3 正交 Dexel 网格 | 一维线段减 | 四棱柱算法 | 精度固定、简单快 |
| **分层模型(本方案)** | **八叉树 / VDB + SDF** | **SDF 更新(式 4-26)** | **Marching Cubes** | 自适应采样、可静态细分 |

论文对「分层模型」分「主/辅」:工件模型以**自研八叉树 + SDF**为主,VDB(OpenVDB)为辅(用于扫掠体与 VDB 工件变体)。本方案跟随**主路线**。

### 2.2 端到端流水线

```
毛坯 STL/BRep
   │  ① 体素化 + SDF 初始化(第 3.3.2.1 节)
   ▼
八叉树 + SDF 工件模型
   │  每条刀路指令(CLData)
   ▼
刀具回转母线 ──▶ 刀具 SDF(式 4-17~4-21) ──▶ 扫掠体 SDF(式 4-22/4-23)
   │
   ▼
布尔减: SDF_new = max(−SDF_SV, SDF_old)   (式 4-26)
   │  周期性
   ▼
Marching Cubes 表面重构(第 2.4.2 节) ──▶ 三角网格 ──▶ AIS 渲染
   │  静态观察时
   ▼
静态细分重构(Bricks, 式 4-27/4-28) ──▶ 高精度模型
```

---

## 3. 技术路线与总体架构

### 3.1 论文五层架构 ↔ CAMX 模块映射

| 论文层 | 职责 | CAMX 模块 |
|---|---|---|
| 基础数学库 | 向量/矩阵/三角面片运算 | `Base`(Eigen)、`Core`(OCCT) |
| 数据管理层 | 工件/刀具/数控指令数据 | `ToolLib`、`Cam`、`App` |
| **仿真内核与计算层** | 扫掠体/布尔/重构/细分算法 | **`Sim`(本方案)** |
| 逻辑控制层 | 铣削流程编排 | `App`(Command/Workbench) |
| 用户界面层 / 渲染 | 视图与交互 | `Gui` + `Graphics` |

### 3.2 Sim 模块定位与依赖

- `src/Sim` 编译为静态库 **`camx_sim`**,Qt-free。
- 依赖:`Base`(数学,可先用 Eigen)、标准库。**首版零 OpenVDB、零 OCCT**。
- 输入:毛坯三角网格 + 刀具回转母线 + CLData 指令序列。
- 输出:三角网格(重构结果),供 `Graphics` 层转 `Poly_Triangulation` → AIS。

### 3.3 数据流

```
CLData(JSON) ─▶ CldataReader ─▶ Instruction[ ](GOTO/CIRCLE/RAPID/TOOLNO)
                                        │
毛坯 Mesh ─▶ OctreeStock::initialize ─▶ 八叉树+SDF
                                        │
SimController 逐指令: ToolProfile ─▶ SweepSdfFn ─▶ OctreeMilling::booleanSubtract
                                        │
                          周期: reconstructSurface() ─▶ Mesh ─▶ AIS
                                        │
                          静态: staticSubdivide() ─▶ 高精度八叉树
```

---

## 4. 核心数据结构设计

### 4.1 八叉树 + SDF 工件模型

```cpp
// 叶子节点:存 8 个角顶点的 SDF,不存子节点
enum class LeafState : uint8_t { Empty, Solid, Face };

struct LeafNode {
    double sdf[8];        // 8 个角顶点有向距离场(内负外正)
    uint8_t bitState;     // 8 顶点内外位(内=1): Empty=0, Solid=0xFF, 其余=Face
    int32_t sweptId[8];   // 每顶点对应扫掠属性索引(-1=无)
    Bricks*  bricks;      // 静态细分用(可空)
};

struct Bricks {
    int nBrick;                    // 每维微体素数 N
    std::vector<double> sdf;       // N^3 个微体素 SDF
};

// 中间节点:8 个子节点指针 + 空间范围(用于 AABB 剪枝)
struct InterNode {
    Node* child[8];
    Aabb  box;
};
```

关键约定:内部点 SDF 为**负**,外部为正,表面为 0。最小体素边长 `voxelSize` 即仿真精度。

### 4.2 刀具回转母线(二维 radial × height)

```cpp
struct LineSeg { double rad_start, rad_end, height_start, height_end, cos_ang; };
struct ArcSeg  { double center_rad, center_height, arc_rad,
                         cos_ang_start, cos_ang_end, height_start, height_end; };
struct Segment { enum Type { Line, Arc } type; LineSeg line; ArcSeg arc; };

using ToolProfile = std::vector<Segment>;   // 首尾相连,自刀尖向刀柄
```

五参数刀具(总长 L、刃长 FL、锥角 A、圆角半径 R、直径 D)转母线(锥度圆角刀,式 3-15/3-16):

- `L1`(底):`rad 0→D/2`, `cos_ang=1`, `height=0`
- `A1`(圆角):`arc_rad=R`, `cos_ang_start=1`, `cos_ang_end=cos A`, `center=(R,R)`, `height_end=R(1−sin A)`
- `L2`(锥面):`cos_ang=cos A`, `rad_start=D/2+R·cos A`, `height_end=FL`, `rad_end=rad_start+(FL−A1_height_end)·tan A`
- `L3`(刀身):`rad=L2.rad_end`, `cos_ang=0`, `height FL→L`
- `L4`(闭合):`rad L3.rad_end→0`, `cos_ang=−1`, `height=L`

### 4.3 位姿 / 指令 / CLData 映射

```cpp
struct Posture { Vec3 position; Vec3 direction; };  // 刀尖 + 单位刀轴矢量

enum class InstructionType { RapidMove, LinearInterp, CircularInterp, ChangeTool };
struct Instruction { InstructionType type; Posture target; double feed; int toolNo; ... };
```

CLData ↔ 论文 G 代码映射(PLAN.md §6.1 已定 CLData 为中间层):

| CLData | 论文 G 代码 | 含义 |
|---|---|---|
| `GOTO / x,y,z,i,j,k` | G01 (直线) | 直线插补 + 刀轴 |
| `CIRCLE / x,y,z,i,j,k,r` | G02/G03 (圆弧) | 圆弧插补 |
| `RAPID` | G00 | 快移(不切削) |
| `TOOLNO / n` | T_M6 | 换刀 |
| `FEDRAT` | F | 进给 |

> 复现论文的 NC 示例需要 G 代码→CLData 导入器(放 `Cam` 或 `Sim` 侧工具),首版可先手写 CLData 测试用例驱动。

---

## 5. 核心算法设计

### 5.1 工件初始化:STL → 八叉树 + SDF(第 3.3.2.1 节)

**步骤 1 — Dexel 辅助网格判内外。** 取 STL 的 AABB `[(xmin,ymin,zmin),(xmax,ymax,zmax)]`,以 `voxel_edge` 为间距建 N×N 二维 Dexel 网格。体素角顶点坐标:

```
(Xmin + a·voxel_edge, ymin + b·voxel_edge, zmin + c·voxel_edge), a,b,c ∈ {0..N}    (式 3-7)
```

若存在 Dexel 节点满足 `dexel_min < zmin+c·voxel_edge < dexel_max`(式 3-8),则该角顶点在模型内,否则在外。

**步骤 2 — 粗糙八叉树 + 自底向上合并。** 从根到最大层数细分,记录各节点 8 顶点内外状态;再自底向上合并:同父 8 子全 Empty/Solid 则合并;全 Face 时用临时距离场 `Distance_temp` 做三线性插值,判 `abs(Child_Distance − liner_distance) < K`(K 为误差阈值)则合并(平坦区域),否则保留。

**步骤 3 — 提取待算点 + 精确距离场。** 遍历叶子,把待算 SDF 的顶点加入 `OctreePoints`。精确距离 = 点到 STL 所有三角面片的最短距离。论文用 OpenGL 计算着色器并行(210s→9s);首版 CPU 多线程,后续上 GPU。

**步骤 4 — 点到三角形最短距离(式 3-9~3-13)。**

```
边向量  V21=V2−V1, V32=V3−V2, V13=V1−V3
偏移    P1=p−V1, P2=p−V2, P3=p−V3
法向    n = V21 × V13
内外判  sign(V21×n·P1)+sign(V32×n·P2)+sign(V13×n·P3) == ±3  → 垂点在内   (式 3-11)
在内:   d_face = |n·P1| / |n|                                          (式 3-12)
在外:   对每条边, t = (V21·P1)/(V21·V21), d_edge = |V21·clamp(t,0,1) − P1|,取三边最小 (式 3-13)
```

**步骤 5 — 回填精确 SDF(式 3-14)。** 用 `(X,Y,Z)` 组合哈希键 `Key_Vertex` 映射到精确无向距离,再:

```
SDF_Final = sign(Distance_Temp) · Distance_Map[Key_Vertex]                 (式 3-14)
```

### 5.2 刀具 SDF:空间点 → 回转母线最短有向距离(第 4.3.1.1 节)

把世界点变换到二维刀具坐标系(刀尖为原点、刀轴为 Z):

```
Pz = (Pworld − C) · D                                              (式 4-19)
Px = |((Pworld − C) · D) · D − (Pworld − C)|
```

在二维 `(Px, Pz)` 平面求点到各 Line/Arc 段的最短距离:

- **直线段**:投影到线段,投影点在线段内则取投影距离,否则取到两端点距离的较小值。
- **圆弧段**(式 4-20/4-21):`θA = atan2(center_height−Pz, center_rad−Px)`,若 `θs<θA<θe` 则
  `|PA| = |sqrt((center_height−Pz)² + (center_rad−Px)²) − arc_rad|`,否则取到两端点距离较小值。

**内外定号**:从 P 沿 +Z 引射线,数其与母线线段的交点数,偶数在外、奇数在内,据此调整最短距离符号。

### 5.3 扫掠体 SDF:迭代搜索(式 4-22/4-23)

对直线/圆弧插补,起终点位姿 `Posture_start/Posture_end`,线性插值:

```
Posture_t = Posture_start·(1−t) + Posture_end·t,  t ∈ [0,1]        (式 4-23)
```

扫掠体距离场 = 找使 `Tool_SDF(p, Posture_t)` 最小的 t:

```
SV_SDF(p, SV) = min_{t∈[0,1]} Tool_SDF(p, Posture_t)              (式 4-22)
```

用**黄金分割/梯度下降**在 [0,1] 内迭代搜索(论文 4.2.2 的圆弧母线解析求交也同思路)。

### 5.4 布尔减:材料去除(第 4.3.2.1 节)

- 逐层遍历八叉树,`SVboundBox` 与 `NodeBox` 在 xy/xz/yz 三平面投影相交测试剪枝,不相交跳过。
- 叶子节点获取角顶点对应扫掠体距离场 `SDF_SV`,按:

```
SDF_new = max(−SDF_SV, SDF_old)                                     (式 4-26)
```

- 节点分类处理:
  - **Empty**:若存在顶点在窄带内(可能含微小棱角)则更新保留,否则删除。
  - **Solid/Face**:更新全部 8 顶点;全正→Empty、全负→Solid;有内有外→Face,若达最大细分则结束,否则按局部误差 K 判断是否继续细分。
- 同步保存扫掠属性 `SweptAttribute={ID_tool, InsID_last, InsID_end}` 到 `SweptAttributeArray`,叶子顶点存 `sweptId` 索引。

> 说明:式 4-26 即 CSG difference(内负约定),等价于 PLAN.md 提到的 `csgDifference` 语义,但此处用**解析扫掠体 SDF**而非网格盖章,精度更高、无缝隙。

### 5.5 Marching Cubes 表面重构(第 2.4.2 节)

- 8 顶点内外态 → 15 种基本配置 + 查找表。
- 用 SDF **线性插值**求三角形顶点坐标(比纯符号场更逼近理想表面)。
- 遍历 Face/窄带叶子,输出三角网格(顶点 + 法向 + 索引)。

### 5.6 静态细分重构(第 4.3.2.1 节,「动态低模—静态高模」)

- 动态仿真用低精度八叉树;静态观察时对窄带内叶子节点细分。
- 叶子节点挂 `Bricks`(N×N×N 微体素),不强行提升八叉树层数。
- 微体素采样点(式 4-28):`p = LeafVertex_min + Index_brick · VoxelSize / N_brick`
- 微体素 SDF(式 4-27,依算法 4-4):`SDF_micro = min_i (−SDF(p, SV_i))`,i 遍历该叶子记录的扫掠体。
- 若 Bricks 全部 SDF>0(全在外)则删节点,否则替换 `LeafNode.bricks`。

---

## 6. 模块与类设计

### 6.1 策略模式接口

```cpp
// 工件模型侧(可扩展 TriDexel/VDB)
class MillingKernelModel {
public:
    virtual ~MillingKernelModel() = default;
    virtual void initialize(const TriMesh& stock) = 0;                 // STL → 离散模型
    virtual void booleanSubtract(const SweepSdfFn& sv, SweepAttr a) = 0; // 式 4-26
    virtual TriMesh reconstructSurface() = 0;                          // MC
    virtual void staticSubdivide(int nBrick) = 0;                      // 细分
};

// 算法侧(策略模式,论文 Millingkernel 类)
class MillingKernel {
public:
    virtual ~MillingKernel() = default;
    virtual void buildSweepSdf(const ToolProfile&, const Posture&, const Posture&) = 0;
    virtual void applyInstruction(const Instruction&) = 0;
};
```

### 6.2 文件清单

```
src/Sim/
├─ sim_types.h              # Vec3 / Posture / Aabb / TriMesh
├─ octree_node.h            # InterNode / LeafNode / Bricks
├─ octree_stock.h/.cpp      # 八叉树+SDF 初始化/遍历/合并
├─ distance_field.h/.cpp    # 点-三角形距离、Dexel 辅助内外判断
├─ tool_profile.h/.cpp      # 回转母线 + 5参数→segments
├─ tool_sdf.h/.cpp          # toolSdf()(式 4-17~4-21)
├─ sweep_sdf.h/.cpp         # sweepSdf() 迭代搜索(式 4-22/4-23)
├─ milling_kernel.h         # 抽象接口
├─ octree_milling.h/.cpp    # 布尔减(4-26)+ 扫掠属性 + 静态细分
├─ marching_cubes.h/.cpp    # MC 15态表 + SDF 插值
├─ instruction.h            # CLData 抽象指令
├─ cldata_reader.h/.cpp     # CLData(JSON)→Instruction
└─ sim_controller.h/.cpp    # 编排:逐指令 sweep→boolean→(周期)reconstruct
```

### 6.3 渲染集成

MC 输出纯三角网格 → `Graphics` 层转 `Poly_Triangulation` → `GraphicsMeshDataSource`/`GraphicsShapeObjectDriver` → `GraphicsScene::addObject` → redraw。`Sim` 不触碰 OCCT/OpenGL,保持 Qt-free。

---

## 7. 开发计划(里程碑)

| 里程碑 | 内容 | 交付物 / 验收标准 |
|---|---|---|
| **P0 脚手架** | 建 `src/Sim` 静态库 + `sim_types.h` + 八叉树节点 + CLData 最小定义;接入 `src/CMakeLists.txt` | `camx_sim` 编译链接通过 |
| **P1 工件建模** | STL→AABB→Dexel→粗糙八叉树+合并→点-三角距离(CPU)→精确 SDF 回填 | 单测:立方体/球体 SDF 符号与距离正确 |
| **P2 刀具 SDF** | 五参数→回转母线→`toolSdf()` | 单测:平底/球头/圆角/锥度刀点内外/距离正确 |
| **P3 扫掠+布尔** | `sweepSdf()` 迭代搜索 + 八叉树布尔(式 4-26 + AABB 剪枝 + 节点分类) | 长方体毛坯被直槽/球头扫掠切出正确形状 |
| **P4 重构+渲染** | MC → 三角网格 → AIS 视口显示 | 屏幕看到被铣毛坯 |
| **P5 完整流程** | `SimController` 逐 CLData 驱动 + 周期重构 + 刀具动画 | 跑通论文三轴/五轴案例 |
| **P6 静态细分** | Bricks 细分 + 窄带跳过 | 细分后细节/精度提升(对标论文 0.48→0.16mm) |
| **P7 优化(可选)** | CPU 并行(OpenMP/TBB)、窄带剔除、GPU 计算着色器、OpenVDB 扫掠 Grid(4.3.1.2) | 单步布尔 ~1ms、面生成 <100ms |

**依赖关系**:P0→P1→P2→P3→P4→P5→P6,P7 可与 P6 并行。

---

## 8. 测试与验证策略

- **单元测试**:点-三角形距离、toolSdf 符号/距离、sweepSdf 单调性、布尔公式 4-26 的边界(内部/外部/表面)。
- **解析基准**:平底刀直槽(深度=刃长)、球头刀球窝(半径=刀半径)、已知深度的型腔,结果可解析对照。
- **对标 VERICUT/论文**:复现论文三轴(130×70×30 毛坯、Φ6 平底刀)与五轴(球头刀)案例,比对轮廓/拓扑与性能数据(单步布尔 1.1~1.7ms、面生成 14~112ms)。
- **回归**:初始化与布尔结果哈希/快照,保证重构不改变几何语义。

---

## 9. 性能目标与优化路径

| 阶段 | 手段 | 目标 |
|---|---|---|
| 首版 | CPU 多线程点-三角距离 | 正确性优先,允许慢 |
| 优化 | 窄带剔除(跳过 |SDF|>wide 的体素) | 减算量 |
| 优化 | OpenMP/TBB 并行布尔 | 单步布尔 ~1ms |
| 进阶 | OpenGL 计算着色器点-三角距离(论文 23:1) | SDF 初始化数量级提速 |
| 可选 | OpenVDB 扫掠体 Grid(4.3.1.2,解耦布尔与 SDF) | 大规模并行 |

---

## 10. 风险与开放问题

1. **G 代码→CLData 导入器**:论文吃 G 代码,CAMX 定 CLData 中间层;复现论文 NC 示例需导入器(或首版手写 CLData)。
2. **GPU 计算着色器**是论文性能关键,首版跳过,先 CPU 跑通正确性。
3. **MC 重构质量**:自写 MC(15 态表 + SDF 插值)以精确复刻论文;注意水密性/法向一致。
4. **OpenVDB 后端**:论文辅路线(4.3.1.2/4.3.2.2),作为 P7 可选优化,不阻塞主路线。
5. **局部误差阈值 K / 窄带 wide / 体素尺寸**等超参需按案例标定。

---

## 11. 与 PLAN.md §6.3 的差异说明

`PLAN.md` §6.3 现为 OpenVDB + `csgDifference` + `volumeToMesh` 的粗线条草案。本方案**改按论文主路线**:工件用自研八叉树+SDF,扫掠体用解析 SDF 函数,布尔用式 4-26,重构用 MC,并加静态细分。二者语义一致(都是 SDF 差运算),差异在于:**本方案精度更高(解析扫掠体 vs 网格盖章)、零 OpenVDB 依赖、可精确复刻论文八叉树主路线**;OpenVDB 退为后续可选优化。实现时建议将 `PLAN.md` §6.3 的代码示例替换为本方案引用。
