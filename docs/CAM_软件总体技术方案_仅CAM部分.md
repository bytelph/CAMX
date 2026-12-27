# CAM 软件总体技术方案（仅 CAM 部分）

**版本：** V1.0\
**技术路线：** Hybrid（OCCT 几何内核 + 自研 CAM 策略内核）\
**产品形态：** Windows Desktop\
**开发顺序：** 三轴 → 四轴 → 3+2 → 五轴联动 → 叶轮/叶盘

> 本文只覆盖 CAM 编程部分：CAD
> 几何处理、加工区域、刀具与工艺、工序策略、刀路数据、刀路优化、机床运动学和
> NC 后处理。明确不包含材料去除仿真、Tri-Dexel/Voxel/OpenVDB
> 毛坯更新、刀具扫掠体仿真、IPW
> 仿真、动态网格、仿真碰撞检测及机床动画。CAM
> 刀路规划所需的几何可达性、刀轴限位和运动学约束仍属于本方案。

------------------------------------------------------------------------

## 1. 项目目标与总体原则

开发一套模块化桌面 CAM 软件，支持三轴、四轴、3+2
和五轴加工。采用第三方几何内核与自研 CAM 算法相结合的 Hybrid 路线。

核心原则：

1.  OCCT 负责 B-Rep
    几何、拓扑访问、曲线曲面求值和几何求交；自研模块负责加工语义、策略和刀路。
2.  加工策略输出工件坐标系下的 CL 刀路；机床运动学将 CL
    转换为机床轴运动；后处理器再输出控制器 NC。
3.  从第一天起，刀位就包含 TCP、刀轴方向和完整姿态，不能只保存 XYZ。
4.  多个工序复用通用算法，不为每个工序复制一套几何算法。
5.  公共数据结构先冻结，策略模块通过稳定接口协作。
6.  所有工序均可校验、取消、重新计算，并保留输入版本和输出版本。

### 1.1 技术选型

  类别       技术                          用途
  ---------- ----------------------------- ----------------------------
  语言       C++17                         核心算法与应用
  UI         Qt 6 Widgets                  桌面端交互
  CAD 几何   OCCT                          B-Rep、拓扑、曲线曲面
  数学       Eigen                         向量、矩阵、姿态与变换
  构建       CMake + Ninja                 工程构建
  编译器     MSVC / Visual Studio 2022     Windows 编译
  测试       GoogleTest 或 Catch2、CTest   单元与集成测试
  序列化     JSON/YAML + 项目资源文件      项目、工序、刀具和机床配置

------------------------------------------------------------------------

## 2. 软件总体架构

``` text
Qt Desktop Application
  ├─ Project / Model / Operation Tree
  ├─ Geometry Selection / Parameter Panel
  ├─ Tool Library / Machine Setup
  └─ Toolpath View / NC Editor
          │
CAM Application Layer
  ├─ Project Manager
  ├─ Operation Manager / Registry
  ├─ Recompute Scheduler
  └─ Persistence / Versioning
          │
CAM Strategy Layer
  ├─ mill_planar
  ├─ mill_contour
  ├─ hole_making
  ├─ mill_rotary
  ├─ mill_multi_axis
  └─ mill_multi_blade
          │
Toolpath Common Layer
  ├─ CL Data / ToolPose / Segment
  ├─ Sampling / Compensation
  ├─ Lead-in / Lead-out / Linking
  └─ Smoothing / Feed Planning
          │
Geometry Services
  ├─ Topology / Boundary / Region
  ├─ 2D Boolean / Offset / Projection
  └─ Curve / Surface / Intersection
          │
Machine Kinematics & Postprocessor
  ├─ Machine Model / FK / IK
  ├─ Axis Limits / Solution Selection
  └─ Controller-specific Post
          │
Foundation
  └─ C++17 / OCCT / Eigen
```

### 2.1 模块职责边界

  模块              职责                                  禁止耦合
  ----------------- ------------------------------------- ----------------
  Core              ID、单位、坐标系、错误码、版本        具体工序算法
  CadAdapter        OCCT 导入、拓扑封装、几何引用         UI 参数逻辑
  Geometry          边界、区域、偏置、投影、求交          控制器 NC 语法
  Tool              刀具定义、刀具装配、刀具库            工序路径生成
  Workpiece/Setup   零件、毛坯几何输入、工件坐标系        材料去除计算
  Operation         工序生命周期、参数、注册、调度        几何算法实现
  Strategies        各工序刀路生成                        机床轴坐标输出
  Toolpath          CL 数据、连接、补偿、平滑、进给规划   控制器方言
  Kinematics        机床运动链、正逆解、限位、连续性      加工区域识别
  Postprocessor     CL/轴运动到 NC                        刀路几何生成
  UI                用户交互与显示                        核心算法实现

------------------------------------------------------------------------

## 3. 项目对象与几何数据模型

### 3.1 项目层级

``` text
CAMProject
 ├─ CADModels
 │   ├─ PartModel
 │   └─ ReferenceModel
 ├─ WorkpieceDefinition
 │   ├─ PartGeometry
 │   └─ StockGeometry（仅作为加工边界输入）
 ├─ MachineSetup
 │   ├─ MachineDefinition
 │   ├─ WorkCoordinateSystem
 │   └─ SetupOrientation
 ├─ ToolLibrary
 │   ├─ ToolDefinition
 │   └─ ToolAssembly
 ├─ OperationGroups
 │   └─ Operation
 │       ├─ GeometryReferences
 │       ├─ StrategyParameters
 │       └─ ToolpathGroup
 └─ PostprocessorConfiguration
```

### 3.2 持久化几何引用

不要将 OCCT Face/Edge 的运行期遍历序号作为持久化
ID。模型拓扑可能因重新导入或修改而变化。

``` cpp
using ModelId = std::string;
using GeometryId = std::string;
using OperationId = std::string;
using ToolId = std::string;

enum class SubShapeType
{
    Vertex, Edge, Wire, Face, Shell, Solid
};

struct GeometryReference
{
    ModelId modelId;
    GeometryId geometryId;
    SubShapeType type;
    int runtimeIndex = -1; // 仅运行期解析
};

struct GeometrySelection
{
    std::vector<GeometryReference> selected;
    std::vector<GeometryReference> excluded;
};

struct CadModel
{
    ModelId id;
    std::string name;
    std::string sourceFile;
    uint64_t geometryVersion = 0;
    TopoDS_Shape shape;
};
```

应建立持久化命名/几何签名映射，模型变化后执行引用恢复；无法恢复时明确提示用户重新选择。

### 3.3 加工区域

``` cpp
enum class RegionType
{
    Planar, Pocket, Floor, Wall, Profile, Surface,
    Slot, Hole, Rotary, Tube, Impeller, Custom
};

struct MachiningRegion
{
    std::string id;
    RegionType type;

    GeometrySelection floors;
    GeometrySelection walls;
    GeometrySelection boundaries;
    GeometrySelection driveGeometry;

    TopoDS_Shape regionShape;
    gp_Ax3 localCoordinateSystem;

    double topLevel = 0.0;
    double bottomLevel = 0.0;
    bool isClosed = false;
};
```

加工区域是带有加工语义的对象，不只是一个
Shape。还应能表达底面、壁面、边界、驱动几何、排除区域和局部坐标系。

------------------------------------------------------------------------

## 4. 刀具与工艺数据结构

### 4.1 刀具类型

``` cpp
enum class ToolType
{
    FlatEndMill, BallEndMill, BullNoseEndMill,
    TaperedEndMill, LollipopCutter, BarrelCutter,
    TSlotCutter, ChamferTool,
    Drill, DeepHoleDrill, Reamer, BoringTool,
    Tap, ThreadMill, BackChamferTool, CustomTool
};

struct ToolDefinition
{
    ToolId id;
    std::string name;
    ToolType type;

    double diameter = 0.0;
    double cornerRadius = 0.0;
    double taperAngle = 0.0;

    double cuttingLength = 0.0;
    double fluteLength = 0.0;
    double overallLength = 0.0;
    double shankDiameter = 0.0;
    int fluteCount = 0;

    double maxSpindleSpeed = 0.0;
};

struct ToolAssembly
{
    ToolId toolId;
    std::vector<TopoDS_Shape> componentShapes;
    double gaugeLength = 0.0;
    double totalLength = 0.0;
};
```

刀具定义和装配分开：前者保存切削参数，后者描述刀具、接杆、刀柄和夹持器的装配几何。

### 4.2 切削参数

``` cpp
struct CuttingParameters
{
    double cuttingSpeed = 0.0;       // m/min
    double spindleSpeed = 0.0;       // rpm
    double feedRate = 0.0;           // mm/min
    double feedPerTooth = 0.0;      // mm/tooth

    double axialDepth = 0.0;         // mm
    double radialWidth = 0.0;        // mm

    double stockAllowanceXY = 0.0;   // mm
    double stockAllowanceZ = 0.0;    // mm
    double tolerance = 0.01;         // mm
    double safeDistance = 5.0;       // mm

    bool climbMilling = true;
};

struct PocketParameters
{
    CuttingParameters cutting;
    double stepover = 0.0;
    double maximumStepDown = 0.0;
    bool useHelicalEntry = true;
    bool useAdaptiveClearing = false;
};
```

公共切削参数与工序专用参数组合使用。内部统一长度 mm、角度 rad、进给
mm/min、转速 rpm。

------------------------------------------------------------------------

## 5. 统一刀路数据结构

### 5.1 设计要求

-   CL 刀路使用工件坐标系，不绑定具体机床轴。
-   每个刀位包含 TCP、刀轴和完整姿态。
-   支持直线、圆弧、螺旋线、样条和离散轨迹。
-   区分切削、快速、进刀、退刀、连接、定位和暂停。
-   支持三轴到五轴，不在后期推翻基础数据结构。

### 5.2 ToolPose

``` cpp
struct ToolPose
{
    Eigen::Vector3d tcpPosition{0, 0, 0};
    Eigen::Vector3d toolAxis{0, 0, 1};
    Eigen::Quaterniond orientation =
        Eigen::Quaterniond::Identity();

    double feedRate = 0.0;
    double spindleSpeed = 0.0;
};
```

`tcpPosition`
必须统一定义为刀具参考点，并明确其与刀尖、刀具中心及量规点的关系。`toolAxis`
应与 `orientation` 一致。

### 5.3 运动类型与轨迹几何

``` cpp
enum class MotionType
{
    Rapid, Cutting, Approach, Retract,
    Linking, LeadIn, LeadOut, Dwell,
    Indexing, RotarySync
};

struct LineGeometry
{
    Eigen::Vector3d start;
    Eigen::Vector3d end;
};

struct ArcGeometry
{
    Eigen::Vector3d center;
    Eigen::Vector3d normal;
    double radius = 0.0;
    double startAngle = 0.0;
    double sweepAngle = 0.0;
};

struct HelixGeometry
{
    Eigen::Vector3d center;
    Eigen::Vector3d axis;
    double radius = 0.0;
    double pitch = 0.0;
    double startAngle = 0.0;
    double sweepAngle = 0.0;
};

struct DiscreteGeometry
{
    std::vector<ToolPose> samples;
};

struct BSplineGeometry
{
    int degree = 0;
    std::vector<double> knots;
    std::vector<double> weights;
    std::vector<Eigen::Vector3d> controlPoints;
};

using SegmentGeometry = std::variant<
    LineGeometry, ArcGeometry, HelixGeometry,
    DiscreteGeometry, BSplineGeometry
>;
```

### 5.4 Toolpath 与分组

``` cpp
struct ToolpathSegment
{
    uint64_t id = 0;
    SegmentGeometry geometry;
    MotionType motionType = MotionType::Cutting;
    double feedRate = 0.0;
    bool isCutting = false;
};

struct Toolpath
{
    std::string id;
    OperationId operationId;
    ToolId toolId;

    std::vector<ToolpathSegment> segments;

    double totalLength = 0.0;
    double estimatedTime = 0.0;

    bool isValid = false;
    std::vector<std::string> validationMessages;
};

struct ToolpathGroup
{
    OperationId operationId;
    std::vector<Toolpath> toolpaths;
    uint64_t inputRevision = 0;
    uint64_t outputRevision = 0;
    bool generated = false;
};
```

### 5.5 旋转同步数据

``` cpp
struct RotarySyncData
{
    double workpieceAngle = 0.0;
    double workpieceAngularSpeed = 0.0;
    double toolSpindleSpeed = 0.0;
    double phaseOffset = 0.0;
    bool synchronized = false;
};
```

车铣必须表达工件主轴与铣刀主轴的同步关系，不能简单把工件旋转角塞进 TCP
XYZ。

------------------------------------------------------------------------

## 6. 工序框架与接口

### 6.1 工序类型注册

工序按 NX 类别分组管理：

-   `mill_planar`
-   `mill_contour`
-   `hole_making`
-   `mill_rotary`
-   `mill_multi_axis`
-   `mill_multi_blade`

每个菜单工序是一个可配置的 Operation
类型，但多个工序可以复用同一底层策略算法。

``` cpp
struct OperationContext
{
    OperationId operationId;

    const CadModel* partModel = nullptr;
    const CadModel* stockModel = nullptr;

    std::vector<MachiningRegion> regions;

    ToolDefinition tool;
    ToolAssembly toolAssembly;
    CuttingParameters cutting;

    Eigen::Matrix4d workCoordinate =
        Eigen::Matrix4d::Identity();

    std::string machineId;
    std::string setupId;
};

class IOperationStrategy
{
public:
    virtual ~IOperationStrategy() = default;

    virtual OperationType type() const = 0;
    virtual ValidationResult validate(
        const OperationContext& context) const = 0;
    virtual ToolpathGroup generate(
        const OperationContext& context) = 0;
};
```

配套建立 `OperationRegistry`、`OperationFactory` 和参数序列化机制。UI
参数对象与算法参数对象之间使用显式映射。

### 6.2 任务执行要求

-   进度回调和取消请求。
-   输入快照化，避免计算期间数据被 UI 修改。
-   失败时保留上一版有效刀路。
-   记录错误码、诊断消息和计算日志。
-   几何、刀具或参数版本变化后使相关刀路失效。
-   支持单工序重算和按依赖关系批量重算。

------------------------------------------------------------------------

## 7. 通用 CAM 几何算法库

所有策略尽量复用以下服务。

### 7.1 拓扑和几何分析

-   Shape、Solid、Shell、Face、Edge、Wire 遍历。
-   面邻接关系与边界边识别。
-   外环、内环、开口边和闭合边识别。
-   平面、圆柱、圆锥、球面和自由曲面分类。
-   面法向、曲率、曲面参数域计算。
-   几何引用解析、丢失检测和恢复。

### 7.2 二维区域算法

-   曲线投影到加工平面。
-   闭合轮廓构建和多环管理。
-   岛屿与孔洞处理。
-   自交检测和轮廓修复。
-   Union、Difference、Intersection。
-   内外偏置与偏置自交处理。
-   窄槽、短边和退化区域处理。
-   扫描线与区域交点计算。

### 7.3 曲线与曲面算法

-   曲线等弧长/弦高离散。
-   曲面 UV 参数域采样。
-   曲线-曲面求交。
-   点投影到曲面。
-   曲面法向和曲率计算。
-   曲面边界裁剪。
-   驱动曲线映射到曲面。
-   曲面路径弦高和姿态误差控制。

### 7.4 刀具接触和姿态

-   平底刀、球头刀、牛鼻刀、锥刀、鼓形刀几何。
-   接触点、接触法向与 TCP 转换。
-   刀具半径补偿。
-   前倾角、侧倾角和倾斜方向计算。
-   刀轴变化连续性与可达性初步检查。
-   刀具装配几何的规划阶段干涉判断。

------------------------------------------------------------------------

## 8. 加工策略与方法

## 8.1 mill_planar：平面加工

  工序                     核心方法                  输入/输出重点
  ------------------------ ------------------------- --------------------------------
  面铣-中间刀路            中轴或凸包驱动            平面底面、区域边界；生成主刀路
  面铣-单向                平行扫描线                底面、边界、步距；单方向多行
  面铣-往复                Zigzag 扫描               相邻扫描行交替方向
  不含壁的底面加工         底面区域偏置/扫描         只加工底面区域
  底壁铣                   底面与壁联合区域          底面和壁面组合加工
  腔铣                     区域分层与偏置            底面、壁面、毛坯边界
  不含底面的壁 2D 轮廓铣   壁边界轮廓                壁面和加工深度
  含底面的壁 2D 轮廓铣     底面/壁面轮廓组合         底面和壁面
  2D 线框平面轮廓          线框偏置与分层            平面边界、底部切削层
  平面铣                   Z 分层 + 区域清除         部件边界、毛坯边界、底面
  槽铣削                   槽中心线与刀具约束        槽几何、T 型刀
  手工面铣                 区域分组 + 独立模式       每个区域可指定不同切削模式
  平面文本                 文本曲线投影 + 深度控制   文本、底面、深度
  平面去毛刺               边提取 + 2D 去毛刺路径    平面边和排除边

**公共子算法：**
`PlanarRegionBuilder`、`PlanarOffsetGenerator`、`ScanlineGenerator`、`ConvexHullGenerator`、`ZLayerPlanner`、`PocketIslandHandler`、`LeadPlanner`。

## 8.2 mill_contour：三轴轮廓加工

  -------------------------------------------------------------------------------------------
  工序                    核心方法                         输入/输出重点
  ----------------------- -------------------------------- ----------------------------------
  型腔铣                  Z 分层 + 轮廓偏置清除            部件、毛坯、加工边界

  3D 自适应粗加工         自适应清除/恒定负载路径          平滑转弯、控制切削负载

  插铣                    插削点与插削轨迹规划             深腔区域、刀具

  快速粗加工              分层区域清除                     优先效率的粗加工

  剩余铣                  前序加工信息驱动的残留区域识别   前序工序数据、参考刀具、目标几何

  深度轮廓铣-陡峭         Z-Level 曲面交线                 陡峭区域等高精加工

  深度加工底切            分层轮廓与专用刀具               底切壁、T 型/鼓形/球刀

  固定轴引导曲线          导轨驱动曲面路径                 曲面、导轨、球头刀

  区域轮廓铣              区域驱动曲面路径                 选定面和切削区域

  清根铣-单刀路           拐角/凹部检测与单路径追踪        单条清根路径

  清根铣-多刀路           多偏置/多层清根                  多条清根路径

  清根铣-参考刀具         参考刀具可达区域差异分析         参考刀具和当前刀具

  曲线驱动                曲线/点驱动                      用户选择的曲线或点

  实体 3D 轮廓铣          直壁边界追踪                     部件和壁几何

  3D 轮廓铣               3D 边/曲线追踪                   空间边界

  轮廓文本                文本曲线投影                     文本、部件和深度

  流线                    流曲线与交叉曲线驱动             驱动面、流线、交叉线

  曲面区域轮廓铣          曲面区域栅格驱动                 面阵列和切削模式

  3 轴去毛刺              边检测 + 固定轴球刀路径          边、排除边
  -------------------------------------------------------------------------------------------

### 型腔粗加工核心流程

1.  提取外环、内岛、开口和加工边界。
2.  根据刀具半径计算刀具中心允许区域。
3.  计算加工层高度。
4.  每层执行偏置清除或自适应清除。
5.  处理窄槽、尖角、孤岛和小区域。
6.  规划进刀、退刀和层间连接。
7.  清理短段、重复段和不连续路径。

自适应粗加工不能简单等同于普通偏置路径加圆角，应考虑通道宽度、局部负载、转弯半径和路径连续性。

### 等高精加工核心流程

1.  指定 Z 高度与目标曲面求交。
2.  提取闭合或开放交线。
3.  根据加工区域裁剪交线。
4.  计算刀具中心轨迹。
5.  路径排序和方向统一。
6.  按弦高误差离散。
7.  生成进退刀和连接。

### 清根核心流程

1.  识别凹角和窄区域。
2.  根据刀具半径判断可加工区域。
3.  计算参考刀具与当前刀具的可达区域差异（属于几何规划，不是材料去除仿真）。
4.  生成单刀路或多刀路清根轨迹。
5.  执行去重、短段清理和连续化。

## 8.3 hole_making：孔加工

  工序           核心方法                   输出
  -------------- -------------------------- -------------------
  定心钻         孔轴线定位和定心深度       定心钻路径/循环
  钻孔           孔轴线、入口面和深度规划   钻孔循环
  钻深孔         分段进给/啄钻策略          深孔循环
  顺序钻         中断孔识别与钻削规划       断续孔路径
  惚孔           轴线和顶部几何定位         惚孔路径
  孔铣           平面螺旋/圆弧插补          盲孔、通孔铣削
  凸台铣         外轮廓螺旋/圆弧路径        圆柱凸台路径
  钻埋头孔       埋头参数化                 埋头钻循环
  沉头孔加工     顶部扩孔/平底加工          沉头路径
  背面埋头钻孔   背面定位与反向接近         背面埋头路径
  孔倒斜铣       圆弧/螺旋倒角路径          孔口倒角
  径向槽铣       圆弧轨迹                   T 型刀径向槽路径
  镗孔/铰        孔轴线精加工               镗孔/铰孔路径
  攻丝           螺距与主轴同步             刚性攻丝/同步循环
  螺纹铣         螺旋插补                   内螺纹路径
  凸台螺纹铣     外螺纹螺旋插补             外螺纹路径

``` cpp
struct HoleFeature
{
    std::string id;
    Eigen::Vector3d axisOrigin;
    Eigen::Vector3d axisDirection;

    double diameter = 0.0;
    double depth = 0.0;

    bool throughHole = false;
    bool interrupted = false;
};
```

先建立统一孔特征表达，再开发钻削、孔铣、镗削和螺纹策略。必须明确孔轴线、入口面、出口面、深度基准及孔类型。

## 8.4 mill_rotary：旋转加工与车铣

  工序             核心方法                 输出重点
  ---------------- ------------------------ ---------------------------
  车-铣            工件旋转与铣刀运动协调   旋转对称/偏心曲面同步加工
  旋转部件粗加工   圆柱层分层清除           4 轴粗加工路径
  旋转底面铣       旋转底面驱动             圆柱端面精加工
  旋转去毛刺       旋转边追踪与刀轴规划     4 轴或 4+1 路径

关键算法：

-   建立旋转轴局部坐标系。
-   圆柱面/旋转面参数化。
-   轴向与周向路径生成。
-   周向角度与线性进给关系计算。
-   工件旋转轴同步数据生成。
-   角度跨越、回绕和连续旋转处理。
-   4+1 模式先分度，再在固定姿态下生成路径。

车铣必须明确工件主轴、刀具主轴、转速方向、相位关系和同步进给语义。普通四轴铣削与车铣同步加工不能混为一类。

## 8.5 mill_multi_axis：多轴加工

  工序                     核心方法                         输出重点
  ------------------------ -------------------------------- ----------------
  多轴粗加工               多轴分层 + 跟随部件/自适应驱动   多层多轴粗加工
  可变引导曲线             可变刀轴导轨驱动                 底切区域精加工
  外形轮廓铣               刀具侧刃与斜壁接触规划           斜壁侧刃路径
  可变流线铣               流线/交叉曲线 + 可变刀轴         流线曲面路径
  可变轮廓铣               多驱动方式与刀轴规律             可变轴曲面路径
  壁精加工鼓形刀侧刃加工   鼓形刀接触高度控制               壁面侧刃精加工
  深度五轴铣               分层轮廓 + 侧倾规划              深区域五轴路径
  顺序铣                   多曲面/曲线顺序驱动              连续多轴运动
  管粗加工                 管中心线与截面驱动               管内粗加工
  管精加工                 管面精加工驱动                   管内精加工
  多轴去毛刺               边追踪 + 自动侧倾                多轴去毛刺路径

五轴刀轴规划流程：

1.  生成驱动路径参数（曲线参数、曲面 UV 或层参数）。
2.  根据目标曲面计算接触点和法向。
3.  根据策略计算初始刀轴。
4.  完成接触点到 TCP 的转换。
5.  对刀轴方向进行连续性平滑。
6.  通过机床逆运动学生成候选轴解。
7.  根据轴限位、连续性、奇异性和运动代价选解。
8.  对不可达或不连续区段标记并返回策略层调整。

必须考虑前倾角、侧倾角、刀轴变化率、轴限位、奇异点、刀具装配几何干涉和姿态连续性。

### 3+2 与五轴联动

-   **3+2：**
    旋转轴先定位到固定角度，再执行固定刀轴方向的三轴加工；不同加工面之间重新分度。
-   **五轴联动：**
    刀具位置与刀轴方向在加工过程中连续变化，需要连续逆解、姿态平滑和多轴进给规划。

## 8.6 mill_multi_blade：叶轮与叶盘

  -----------------------------------------------------------------------------------
  工序                    核心方法                 输入/输出重点
  ----------------------- ------------------------ ----------------------------------
  叶轮粗加工              轮毂/包覆间分层清除      叶片和分流叶片间粗加工

  叶轮轮毂精加工          轮毂曲面驱动             轮毂精加工

  叶轮叶片精加工          叶片多层曲面驱动         主叶片/分流叶片精加工

  叶轮圆角精加工          圆角曲面/边界驱动        叶根圆角路径

  叶轮叶片侧刃            侧刃接触与姿态规划       叶片侧刃路径

  叶盘粗加工              叶片间区域分层清除       叶盘粗加工

  叶盘轮毂精加工          轮毂曲面驱动             轮毂精加工

  叶盘叶片精加工          叶片曲面驱动             叶片精加工

  叶盘圆角精加工          叶根圆角驱动             圆角精加工

  非旋转叶盘系列          非旋转轮毂专用区域驱动   对应粗加工、轮毂、叶片和圆角路径
  -----------------------------------------------------------------------------------

叶轮模块需定义轮毂、包覆、主叶片、分流叶片、叶根圆角和流道区域等语义几何，再分别实现粗加工、轮毂、叶片、圆角和侧刃策略。建议放在通用五轴能力稳定之后开发。

------------------------------------------------------------------------

## 9. 刀路公共处理链

``` text
Strategy Output
  → Geometry Validation
  → Tool Contact / TCP Conversion
  → Sampling & Tolerance Control
  → Lead-in / Lead-out
  → Path Linking
  → Smoothing
  → Feedrate Planning
  → Kinematics Mapping
  → Axis Limit / Continuity Validation
  → Postprocessor
  → NC Program
```

### 9.1 采样与公差

-   解析直线、圆弧尽量保留，不无条件离散。
-   曲线/曲面路径按弦高误差、法向变化和姿态变化自适应采样。
-   XYZ 位置误差与刀轴角度误差分别控制。
-   记录采样点对应的原始段和参数位置。

### 9.2 进退刀与连接

支持直线、圆弧、螺旋、斜坡和轴向进刀；支持安全平面退刀。同层、层间、多区域、往复换向及单向返回连接应由公共
Linker 管理。

路径排序不能只考虑最短距离，还应考虑抬刀次数、换向次数、空行程和安全约束。

### 9.3 平滑与进给规划

-   删除重复点和零长度段。
-   合并共线段，拟合圆弧。
-   检查曲率连续性。
-   平滑刀轴姿态且控制偏差。
-   按曲率、转角、姿态变化限制进给。
-   考虑旋转轴速度、加速度与线性轴协调。
-   检查目标控制器支持的插补类型。

------------------------------------------------------------------------

## 10. 机床运动学

### 10.1 机床轴定义

``` cpp
enum class AxisKind { Linear, Rotary };

struct MachineAxis
{
    std::string name;
    AxisKind kind;

    Eigen::Vector3d axisDirection;
    Eigen::Vector3d pivotPoint;

    double minimum = 0.0;
    double maximum = 0.0;
    double maxVelocity = 0.0;
    double maxAcceleration = 0.0;
};

struct MachineDefinition
{
    std::string id;
    std::string name;
    std::vector<MachineAxis> axes;

    // 正式实现还需保存父子运动链、轴顺序、
    // 零位变换、运动部件归属和局部坐标变换。
};
```

支持 XYZ 三轴、XYZ+单旋转轴、AC/BC
双转台、3+2、五轴联动，并为摆头、头转台等结构预留扩展。

### 10.2 正逆运动学接口

``` cpp
struct MachineAxisPosition
{
    std::unordered_map<std::string, double> values;
};

struct IKResult
{
    bool reachable = false;
    std::vector<MachineAxisPosition> candidates;
    std::vector<std::string> diagnostics;
};

class IKinematicsSolver
{
public:
    virtual ~IKinematicsSolver() = default;

    virtual ToolPose forward(
        const MachineAxisPosition& axes) const = 0;

    virtual IKResult inverse(
        const ToolPose& target,
        const MachineAxisPosition& seed) const = 0;
};
```

逆解可能有多组。应把"计算候选解"和"选择连续可执行解"分开。选择时考虑轴限位、相邻刀位连续性、旋转轴回绕、速度/加速度、奇异区域惩罚和运动代价。

------------------------------------------------------------------------

## 11. NC 后处理

### 11.1 转换链

``` text
CL Toolpath
  → Machine Kinematics
  → Machine Axis Motion
  → Controller-specific Post
  → NC Program
```

后处理器接收运动学转换后的机床轴运动，不能把工件坐标系 CL 点直接写成 NC
XYZABC。

### 11.2 接口

``` cpp
struct PostContext
{
    MachineDefinition machine;
    std::string controllerName;
    std::string programName;
    std::string outputPath;
};

class IPostprocessor
{
public:
    virtual ~IPostprocessor() = default;

    virtual ValidationResult validate(
        const PostContext& context) const = 0;

    virtual std::string generate(
        const MachineMotionProgram& motion,
        const PostContext& context) = 0;
};
```

### 11.3 功能清单

-   程序头尾、程序号和注释。
-   刀具调用、换刀和刀长补偿。
-   主轴启停、转速和冷却液。
-   快速定位、直线和圆弧插补。
-   钻孔、攻丝等固定循环。
-   四轴旋转和五轴联动输出。
-   工件坐标系和控制器变量。
-   角度回绕、旋转轴方向和单位转换。
-   控制器专用语法、格式和宏变量。

后处理测试必须覆盖直线、圆弧、坐标系、刀长补偿、旋转轴方向、角度回绕、五轴姿态连续性和控制器不支持的插补类型。

------------------------------------------------------------------------

## 12. 桌面端功能

建议采用传统工程软件布局：

-   左侧：模型树、工序树、刀具库。
-   中间：OCCT 三维视窗，显示 CAD 几何和 CAM 刀路。
-   右侧：工序参数编辑器。
-   底部：消息、计算日志、刀路统计、NC 输出。
-   顶部：项目、几何、刀具、工序、机床和后处理菜单。

首批功能：

1.  项目新建、打开、保存。
2.  STEP/IGES 导入。
3.  零件、毛坯几何指定。
4.  工件坐标系创建和编辑。
5.  刀具库管理。
6.  工序树创建、复制、删除和排序。
7.  面、边、曲线、点选择。
8.  工序参数编辑。
9.  刀路生成、取消和重算。
10. 快速/切削路径区分显示。
11. 刀路统计和错误提示。
12. 机床配置和后处理器选择。
13. NC 导出。

此视窗只承担 CAD 选择和刀路显示，不实现动态材料去除仿真。

------------------------------------------------------------------------

## 13. 项目目录结构

``` text
CAM/
├── CMakeLists.txt
├── CMakePresets.json
├── README.md
├── cmake/
├── src/
│   ├── Core/
│   │   ├── Types/ Math/ Coordinate/ Version/ Error/
│   ├── CadAdapter/
│   │   ├── Import/ Export/ Topology/ PersistentNaming/
│   ├── Geometry/
│   │   ├── Boundary/ Region/ Offset/ Boolean2D/
│   │   ├── Projection/ Intersection/ Curve/ Surface/
│   ├── Tool/
│   │   ├── Definition/ Assembly/ Library/
│   ├── Workpiece/
│   │   ├── Part/ StockDefinition/ Setup/
│   ├── Operation/
│   │   ├── Framework/ Registry/ Parameters/ Region/
│   ├── Toolpath/
│   │   ├── CLData/ Geometry/ Sampling/ Compensation/
│   │   ├── Lead/ Linking/ Smoothing/ FeedPlanning/
│   ├── Strategies/
│   │   ├── MillPlanar/ MillContour/ HoleMaking/
│   │   ├── MillRotary/ MillMultiAxis/ MillMultiBlade/
│   ├── Kinematics/
│   │   ├── MachineModel/ TransformChain/ Forward/ Inverse/
│   │   ├── AxisLimit/ SolutionSelection/ FeedCoordination/
│   ├── Postprocessor/
│   │   ├── Interface/ Parser/ Templates/ Controllers/
│   ├── Project/
│   │   ├── Document/ Serialization/ Recompute/
│   └── UI/
│       ├── MainWindow/ ModelView/ OperationTree/
│       ├── ParameterPanel/ ToolLibrary/ ToolpathView/ NCEditor/
├── tests/
│   ├── Core/ Geometry/ Toolpath/ Strategies/
│   ├── Kinematics/ Postprocessor/ Integration/
├── examples/
│   ├── Planar/ Pocket/ Hole/ Rotary/ ThreePlusTwo/ FiveAxis/
└── docs/
    ├── Architecture/ DataModel/ Interfaces/ Algorithms/
    ├── Operations/ Postprocessor/ Testing/ AgentTasks/
```

------------------------------------------------------------------------

## 14. 开发里程碑与验收

工期应在技术预研和任务拆分后估算。以可重复测试和端到端 NC
输出验收，不以菜单数量衡量。

### M0：工程骨架与公共规范

**任务：** CMake 工程；集成
Qt/OCCT/Eigen；日志、错误码、单位、ID、坐标系；定义项目、几何、刀具、工序、刀路数据结构；工序注册和测试框架。

**验收：** STEP
导入显示；项目保存/重开；创建空工序并保存；序列化并恢复测试 CL 刀路。

### M1：几何基础服务

**任务：**
拓扑遍历、几何引用、曲面分类、边界环提取、二维布尔与偏置、曲线投影、曲面求值、曲线离散。

**验收：**
矩形、带孔、多岛区域正确；凹凸角、窄槽、自交轮廓测试通过；输出
MachiningRegion。

### M2：三轴平面加工

**优先工序：** 面铣中间刀路、单向/往复、不含壁底面、底壁铣、基础腔铣、2D
线框平面轮廓、平面铣、基础槽铣。

**验收：**
矩形、台阶、带岛区域生成路径；路径满足加工边界；支持进退刀和连接；输出基础三轴
NC。

### M3：三轴轮廓加工

**优先工序：**
型腔铣、分层粗加工、自适应粗加工、等高精加工、曲线驱动、区域轮廓、清根、3D
轮廓、3 轴去毛刺。

**验收：**
模具型腔测试；多层顺序正确；曲面路径满足弦高公差；清根路径覆盖指定区域；三轴
NC 可输出。

### M4：孔加工

**优先工序：**
定心钻、钻孔、深孔钻、孔铣、镗孔、铰孔、沉头/埋头、倒角、攻丝和螺纹铣。

**验收：**
盲孔、通孔、阶梯孔和倾斜孔；轴线、入口、深度基准正确；固定循环或展开路径正确；螺纹参数匹配。

### M5：四轴和旋转加工

**优先工序：** 旋转部件粗加工、旋转底面铣、旋转去毛刺、基础车铣。

**验收：**
旋转轴坐标系正确；圆柱回转路径正确；角度连续与回绕正确；目标四轴 NC
输出正确。

### M6：3+2 加工

**任务：** AC/BC
双转台机床模型；旋转轴定位；固定姿态加工；多方向工序；分度角度规划；逆运动学和限位。

**验收：**
多面零件加工；每个方向姿态正确；分度坐标变换正确；机床轴位置符合目标机床结构。

### M7：五轴联动

**优先工序：**
可变引导曲线、可变流线、可变轮廓、深度五轴、外形轮廓、顺序铣、多轴去毛刺。

**验收：** TCP
与刀轴正确；逆解连续；不可达点、限位和奇异区域可识别；姿态变化满足约束；生成目标控制器
NC。

### M8：叶轮与叶盘

**优先工序：**
叶轮粗加工、轮毂精加工、叶片精加工、圆角精加工、叶片侧刃，以及叶盘和非旋转叶盘对应策略。

**验收：**
叶轮语义几何完整；生成流道粗加工和叶片精加工路径；姿态连续且机床可达；目标机床后处理验证通过。

------------------------------------------------------------------------

## 15. Agent 并行开发组织

### 15.1 分组

**A 组：基础与几何**

  Agent   任务
  ------- --------------------------------
  A01     Core：ID、单位、坐标系、错误码
  A02     OCCT Adapter 与拓扑访问
  A03     GeometryReference 与持久化命名
  A04     Boundary 与 MachiningRegion
  A05     2D Boolean 与 Offset
  A06     Curve、Surface、Projection

**B 组：刀具与刀路公共层**

  Agent   任务
  ------- ------------------------------
  B01     ToolDefinition、ToolAssembly
  B02     CL Data、ToolPose、Segment
  B03     Sampling 与 Tolerance
  B04     Lead 与 Linking
  B05     Compensation 与 Smoothing
  B06     Feed Planning

**C 组：加工策略**

  Agent   任务
  ------- ---------------------------
  C01     mill_planar
  C02     mill_contour 粗加工
  C03     mill_contour 精加工与清根
  C04     hole_making
  C05     mill_rotary
  C06     mill_multi_axis
  C07     mill_multi_blade

**D 组：机床与输出**

  Agent   任务
  ------- -------------------------
  D01     Machine Model
  D02     Forward Kinematics
  D03     Inverse Kinematics
  D04     Axis Solution Selection
  D05     Postprocessor Framework
  D06     控制器后处理器

### 15.2 Agent 任务模板

每个任务必须明确：

``` text
任务编号：
模块名称：
目标：
功能边界：
依赖模块：
输入数据结构：
输出数据结构：
必须实现的类：
必须实现的方法：
算法步骤：
异常与边界情况：
单元测试：
验收标准：
禁止事项：
```

### 15.3 交付规范

每个 Agent 提交：

1.  C++17 源码和头文件。
2.  CMake 构建配置。
3.  单元测试与测试数据。
4.  算法说明。
5.  接口变更说明。
6.  性能和已知限制说明。

公共数据结构由架构负责人维护。禁止 Agent 自行复制公共类型、策略直接输出
NC 字符串、策略依赖 Qt UI、将机床轴坐标当作通用 CL
刀位。所有模块必须独立测试并保持集成分支可编译。

------------------------------------------------------------------------

## 16. 首期优先级

### P0：先完成

1.  项目与模型管理。
2.  OCCT 几何访问。
3.  稳定几何引用。
4.  MachiningRegion。
5.  ToolDefinition / ToolAssembly。
6.  ToolPose / ToolpathSegment / Toolpath。
7.  2D Boolean / Offset。
8.  扫描线生成。
9.  分层规划。
10. 工序注册框架。

### P1：形成三轴 CAM 闭环

1.  面铣单向/往复。
2.  平面轮廓。
3.  基础腔铣。
4.  型腔分层粗加工。
5.  等高精加工。
6.  进退刀与路径连接。
7.  三轴机床配置。
8.  三轴后处理器。
9.  NC 导出与格式检查。

### P2：扩展能力

自适应粗加工、清根、剩余铣、曲面驱动、孔加工、四轴旋转、3+2、五轴联动、叶轮/叶盘。

------------------------------------------------------------------------

## 17. 首期端到端验收流程

``` text
导入 STEP 零件
    ↓
指定加工坐标系
    ↓
定义毛坯几何（仅作为 CAM 加工边界输入）
    ↓
创建刀具
    ↓
创建面铣/型腔铣工序
    ↓
选择加工面与边界
    ↓
填写切削参数
    ↓
生成 Toolpath
    ↓
路径检查、连接与优化
    ↓
映射到三轴机床坐标
    ↓
执行三轴后处理
    ↓
输出 NC 文件
```

首期必须满足：

-   项目可保存和重新打开。
-   几何引用可恢复或明确报错。
-   刀路可重复生成。
-   UI、策略、CL 数据和后处理相互独立。
-   刀路包含运动类型和进给信息。
-   NC 输出匹配配置的机床和控制器。
-   有自动化单元测试与集成测试。

------------------------------------------------------------------------

## 18. 主要技术风险

  --------------------------------------------------------------------------------
  风险                    影响                    预防措施
  ----------------------- ----------------------- --------------------------------
  OCCT 拓扑索引变化       工序引用丢失            持久化命名和引用恢复

  2D Offset 退化          型腔路径错误            容差、自交、短边和窄区域测试

  每种工序独立造算法      重复代码、结果不一致    公共区域、偏置、分层、连接服务

  CL 仅保存 XYZ           五轴扩展困难            初期支持 TCP、刀轴和姿态

  CL 与机床轴混合         多机床适配困难          独立运动学转换层

  五轴逆解跳变            NC 轴运动不连续         候选解筛选和连续性代价

  路径离散过密            NC 文件过大             自适应弦高/姿态采样

  参数结构混乱            UI 和算法难维护         公共参数与专用参数分离

  Agent 接口漂移          集成失败                冻结接口、自动编译和契约测试

  后处理耦合策略          控制器扩展困难          统一中间表示和后处理插件
  --------------------------------------------------------------------------------

------------------------------------------------------------------------

## 19. 最终实施建议

项目实施顺序：

**公共数据模型 → 几何服务 → 三轴平面加工 → 三轴轮廓加工 → 孔加工 → CL
公共处理 → 三轴运动学与后处理 → 四轴 → 3+2 → 五轴联动 → 叶轮/叶盘。**

最重要的五项决策：

1.  先冻结
    GeometryReference、MachiningRegion、ToolDefinition、ToolPose、ToolpathSegment、Toolpath
    和 OperationContext。
2.  优先开发可复用的区域构建、偏置、扫描线、分层、曲面交线、路径连接和公差控制算法。
3.  先跑通三轴 NC 闭环，不以 UI 菜单数量或工序枚举数量代替真实加工能力。
4.  从架构上兼容多轴，但在三轴基础算法稳定前不堆叠复杂五轴策略。
5.  机床运动学和后处理独立；同一份 CL 刀路应可适配不同机床结构和控制器。

首期交付目标是：CAD
几何输入、工序定义、三轴基础刀路生成、刀路优化、机床坐标转换和 NC
程序输出。后续在不推翻公共数据模型的前提下扩展四轴、3+2、五轴和叶轮叶盘加工。
