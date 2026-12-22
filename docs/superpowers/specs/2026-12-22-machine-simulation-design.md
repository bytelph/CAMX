# 机床仿真（Machine Simulation）设计

- 日期：2026-12-22
- 状态：待评审
- 第一阶段范围：机床模型数据结构 + 模型导入 + 正/逆运动学 + RTCP 五轴联动 + 3D 视口整机运动动画 + 机床上的材料去除切削仿真（不含碰撞检测、不含车床运动学）。

## 1. 背景与目标

现有仿真只在「工件坐标下的刀具位姿」层面做材料去除（`Sim/NC/tool_pose.h` 的
`ToolPose`、`Sim/ZMap`、Tri-Dexel），没有机床本体：不知道 X/Y/Z/A/C 各轴怎么动、
主轴/转台/门等部件在哪里，也无法验证五轴 RTCP 程序与机床结构是否匹配。
`library/machine/` 已提供 6 套机床模型（`.qmch` 配置 + STL），覆盖三轴铣、五轴
XYZ-AC、五轴 XYZ-BC 和三类车床。

**目标**

1. 新增 Qt-free / OCCT-free 的 `src/Sim/Machine/` 模块：
   - `MachineDefinition`：通用机床数据结构（部件树、部件类型、局部坐标系、轴绑定
     与行程、STL 列表与模型矩阵、颜色/显示方式），支持 XYZ / XYZ-C / XYZ-AC /
     XYZ-BC 拓扑模板；
   - `.qmch` 导入器：解析 XML 配置与相对路径 STL，生成 `MachineDefinition` +
     合并后的部件显示网格；
   - 正运动学：轴值 → 每个部件的世界矩阵、主轴/刀具位姿、工件坐标系；
   - 逆运动学 / RTCP：按拓扑识别 + 闭式求解，支持 XYZ-AC 双转台、XYZ-BC
     摆头+转台、XYZ-C、XYZ；带行程限位检查、奇异位形提示；
   - NC 输入扩展：在现有 G0/G1/G2/G3 基础上支持 A/B/C 轴词、G43.4/G43.5
     （RTCP 开/关）、G54–G59、G90/G91、G53；非 G53 块的 X/Y/Z 统一按工件坐标
     刀尖解释（与材料去除仿真同一刀路），G53 按机床轴坐标；
   - 刀路位姿流输入：直接接收「工件坐标刀尖位置 + 刀轴方向」（`ToolPose` 序列，
     可带转轴提示），逆解成各轴位置；
   - 轨迹构建与采样：把 NC 块或位姿流转换成可回放的 `MachineTrajectory`。
2. GUI：
   - 视口新增整机显示：每个部件一个 AIS 网格对象，随轨迹逐帧更新局部变换；
     外壳/门可切换显示；显示刀具；支持播放/暂停/拖动进度；
   - 新增「机床仿真」入口与对话框（选机床/qmch、NC 文件或内置示例刀路、
     刀具长度、工件偏置），进度与播放条沿用主窗口底部仿真控制栏；
   - 对「刀路位姿流」提供控制器 API（供后续 CAM 模块直接调用）与内置示例入口。

## 2. 非目标 / 反目标

**非目标（第一阶段）**

- 不做碰撞/干涉检测（机床部件之间、刀具/刀柄与转台/外壳、毛坯与机床）。
- 不做车床（走心机、斜床身、立车）运动学；车床 `.qmch` 可导入并静态显示
  （部件按 `InitValue` 摆好），轨迹构建返回明确的「不支持该拓扑」错误。
- 不做完整数控系统语义：G41/G42 刀补、G68 坐标旋转、宏程序、子程序、固定循环、
  刀具表/自动换刀（T/M06 只记录不换刀）、进给率驱动的真实时间仿真。
- 不做可编辑的机床 JSON 工程文件、机床建模编辑器；手工自定义机床只通过代码
  构造 `MachineDefinition`（预留给后续阶段）。
- 不改动现有材料去除仿真（`SimulationController`/NcSimulationDialog）的行为。

**反目标**

- 不在 `Sim/Machine` 引入 Qt / OCCT / 第三方 XML/JSON 库。
- 不把具体机床的 STL 文件名或偏移硬编码进运动学核心；机器数据只从
  `MachineDefinition`（导入或代码模板）来。
- 逆解无解、超行程、奇异位形不静默输出错误结果：必须给出结构化错误/警告并
  在状态栏可见。

## 3. 约束与已知数据事实

- 构建：Windows + MSVC C++17；`camx_sim` 为静态库，Qt-free、无 OCCT；`Mat4`
  为列主序（`Sim/Common/mat4.h`），`Quat` 提供 `fromAxisAngle` / `slerp`。
- 已有可复用件：`Sim/Stock/stl_reader`（binary/ASCII STL → `TriMesh`，已按
  程序过滤非法三角形）、`Sim/Common/mat4.h`、`Sim/NC/nc_program.*`。
- **Windows 中文路径**：`library/machine` 中存在中文 STL 文件名（如 `主轴.stl`）。
  现有 `readStlFile(const std::string&)` 用 `std::ifstream(std::string)`，在 MSVC
  下按系统 ANSI 代码页解释 UTF-8 路径会失败。需新增接受
  `std::filesystem::path` 的重载（内部用 `std::ifstream(std::filesystem::path)`），
  `.qmch` 为 UTF-8，路径用 `std::filesystem::u8path` 转换。
- 已有视口能力：`GraphicsViewport` 通过 `Mayo::shapeFromTriMesh` + `AIS_Shape`
  显示 `TriMesh`，`GraphicsScene::setObjectTransformation(object, gp_Trsf)` 可逐帧
  更新单个对象位姿；已有 `m_scene` 的 add/erase 与线程安全 `m_input` 待处理字段
  机制。

**`library/machine` 数据现状（已核对）**

| 机床 | 文件 | 拓扑 |
|---|---|---|
| `Mill_5Axis_AC_Hermle42` | .qmch + 43 STL | XYZ-AC 双转台（`Base→Y→X→Z→UpperTurret→Spindle→Tool`；`Base→A→C→Attachment`；A 限位 ±90°） |
| `Mill_5Axis_BC_DMU80P` | .qmch + 12 STL | XYZ-BC 摆头+转台（`Base→X→Z→B→UpperTurret→Spindle→Tool`；`Base→Y→C→Attach`；B 初值姿态含 `Rotation I=45`，子 Spindle `I=-45` 抵消） |
| `Mill_3Axis_MikronHEM800` | .qmch + 31 STL | XYZ（Base→Y→X；Z 在 Base 上；主轴/刀具链） |
| `Lathe_3Axis_M08SY` / `VLathe_4Axis_C_YouJiKV1200` / `Composite_StarSR20` | .qmch + STL | 车床，仅导入显示 |

`.qmch` 关键元素：

- `<Component Name Type Subsystem Draw>`：`Type` 有 `base / linear / rotary /
  spindle / tool / attach / gang_tooling_post / other`；`Draw` 为 `shaded` 或
  `translucent`。
- `<Attach>ParentName</Attach>`：父部件名，空表示根。
- `<Position X Y Z>`、`<Rotation I J K>`：部件相对父部件的局部位姿（角度，度）。
- `<Link Axis Register MaxLinearVelocity InitValue TlMin TlMax>`：`Axis` 是轴方向
  字母（X/Y/Z，部件局部坐标；车床数据中出现带符号写法如 `-Z`、`-Y`），
  `Register` 是数控轴名（X/Y/Z/A/B/C；空表示不由 NC 驱动，仅静态/装饰）。
- `Subsystem` 属性标记主/副系统（车床走心机有两个子系统，存在同名 `Register`
  的 `X/Y/Z/C` 各一份）；`MachineType` 为 `Mill` 或 `Lathe`。
- `<STL><File>…</File><ModelMatrix>…</ModelMatrix></STL>`：一个部件可挂多个 STL；
  `ModelMatrix` 由 `MatrixXAxis/MatrixYAxis/MatrixZAxis`（三个基向量列）与
  `MatrixOrigin` 组成。
- `<Appearance R G B Ambient Diffuse …>`：颜色。
- 特殊子元素：`<Turret TurretLocation>`、`<Tool TurretIndex Type>`、
  `<Spindle SpindleType>`，第一阶段只保存不参与运动学。

**从数据核对出的约定（实现时用 FK 与 STL 包围盒测试固化）**

- 部件世界矩阵：
  `W(comp) = W(parent) · T(Position) · R(Rotation I,J,K) · M_axis(q)`。
  - 线性轴：沿 `Link.axisDir`（`Link.Axis` 带符号，如 `-Z` → `(0,0,-1)`）平移
    `q`（绝对机床轴坐标，不是相对 `InitValue` 的增量）；旋转轴：绕
    `Link.axisDir` 旋转 `q` 度。
  - 初始显示/静态姿态取 `InitValue`（Hermle：X=340,Y=370,Z=220；DMU Z=600）。
    对 Hermle 用该约定算出的主轴原点 ≈ (340,370,220)、C 转台中心 ≈
    (400,420,-150) 且台面顶 z=0（局部）与 STL 一致；DMU 主轴原点 ≈ (0,-4,597)。
  - `Rotation I,J,K` 视为绕 X/Y/Z 轴的角度；常见数据为单轴角（`I=45`、
    `K=-60`）。多轴角时的组合顺序在实现时与参考数据核对（暂定
    `R = Rz(K)·Ry(J)·Rx(I)`，以 STL 装配无错位为准并写测试）。
- STL 模型矩阵是**部件局部坐标内的摆放**：先对 STL 三角形应用 `ModelMatrix`
  （`axisX*x + axisY*y + axisZ*z + origin`），再随部件 `W(comp)` 一起变换。
- 主轴/刀具约定：主轴部件原点为刀具安装基准点（gauge point），主轴网格从
  基准点向 +Z 延伸，刀具从基准点向 -Z 伸出；刀具长度 `L` 时刀尖在主轴坐标系
  `(0,0,-L)`。**刀轴方向**（`toolAxis`）沿用现有 `ToolPose` 约定：单位向量从
  刀尖指向主轴/刀柄方向，即主轴/刀具部件局部 `+Z`（竖直加工时为 `(0,0,1)`，
  与 `src/Sim/Demo/*.cpp` 一致）。Hermle 与 DMU 的主轴链在初始姿态下都与机床
  +Z 竖直、刀尖朝下一致。
- 工件装夹坐标系：取类型为 `attach` 的部件（Hermle 为 `Attachment`、DMU 为
  `Attach`，均挂在转台旋转链末端；其原点在台面顶面中心）作为工件坐标系基准，
  再叠加可配置的工件偏置（默认 0）。若缺失 `attach` 部件，取转台链末端或根。
- 已知数据瑕疵：Hermle `Spindle` 同时列了 HSK63 与 SK40 两个同心主轴变体 STL
  （包围盒重叠）。第一阶段全部按配置渲染；导入器保留每个 STL 条目的可见性
  标记（`MachineMesh::visible`），后续可在机床配置里关掉重复项，不在核心里
  写死文件名规则。
- `.qmch` 文件用 UTF-8；XML 简单（无命名空间、无 CDATA、单层嵌套），Sim 内实现
  一个最小 XML DOM 解析器即可（标签/自闭合/属性/文本/注释/XML 声明/基本实体
  转义），不引入第三方库。

## 4. 方案与选择

- **方案 A（已选）**：通用机床数据结构 + 拓扑模板 + qmch/STL 导入 + 拓扑识别
  闭式逆解 + 视口整机动画。
- 方案 B（未选）：按拓扑硬编码类，门/外壳/混合结构难统一表达，新增结构要加类。
- 方案 C（未选）：完全通用树 + 数值逆解，实时回放稳定性与奇异点处理不可靠。

A 用通用树做建模、显示与正解，逆解识别链结构后按拓扑闭式求解，并全部用
「IK 结果再正解 = 目标位姿」的往返测试兜底。

## 5. 总体架构

```
src/Sim/Machine/                      (Qt-free, 无 OCCT)
  machine_definition.h/.cpp          数据结构、轴寄存器、拓扑识别辅助、校验
  xml_lite.h/.cpp                    极简 XML DOM 解析（UTF-8）
  qmch_importer.h/.cpp               .qmch + STL → MachineDefinition + 部件网格
  kinematics.h/.cpp                  正运动学（任意树）：世界矩阵/刀尖/刀轴/工件系
  machine_nc.h/.cpp                  机床 NC 解析（A/B/C、G43.4/43.5、G54-59…）
  machine_ik.h/.cpp                  拓扑识别 + 闭式逆解 / RTCP 求解
  machine_trajectory.h/.cpp          NC / 位姿流 → 采样轴值轨迹
  (nc_words.h                       从 nc_program.cpp 提取的公共分词，两个解析器复用)

src/Gui/
  GraphicsViewport.{h,cpp}           机床部件显示 API（AIS 网格 + 逐帧变换 + 可见性）
  MachineSimulationController.{h,cpp} QObject 控制器（加载、轨迹、播放、seek）
  qml/MachineSimulationDialog.qml    机床/NC/参数选择对话框
  qml/Ribbon.qml, CamxWindow.qml     入口按钮、底部播放条切换绑定、对话框实例
  qml.qrc                           注册新 QML 文件
  CMakeLists.txt                     新源文件（在 CAMX_WITH_OCCT 块中）
  main.cpp                           注册 MachineSimulationController QML 类型

tests/sim/
  test_qmch_importer.cpp             解析真实 library .qmch（Hermle/DMU/Mikron）
  test_machine_kinematics.cpp        正解、逆解往返、限位、奇异、各拓扑
  test_machine_nc.cpp                A/B/C、G43.4/43.5、G54-59、G53、增量
  test_machine_trajectory.cpp        NC/位姿流 → 采样轨迹、RTCP 五轴联动
```

`src/Sim/CMakeLists.txt` 加入新源文件；测试注册到 `tests/sim/CMakeLists.txt`。

## 6. 详细设计

### 6.1 `MachineDefinition`

```cpp
enum class MachineComponentType { Base, Linear, Rotary, Spindle, Tool, Workpiece,
                                  Attach, GangToolPost, Enclosure, Door, Other };
enum class AxisRegister { None, X, Y, Z, A, B, C }; // 可扩展
enum class DrawStyle { Shaded, Translucent };

struct AxisLink {
    char axisLetter = 0;            // 部件局部轴方向字母: 'X'/'Y'/'Z'（去符号后）
    int axisSign = 1;               // 符号: "Axis=-Z" → letter 'Z', sign -1
    Vec3 axisDir{0,0,1};            // 单位方向 = 字母基向量 * sign
    AxisRegister reg = AxisRegister::None; // NC 轴名;None=不驱动
    double minValue = -1e7, maxValue = 1e7; // 来自 TlMin/TlMax
    double initValue = 0.0;
    double maxVelocity = 0.0;
    bool finiteLimits() const;      // 非 ±1e7 级别默认视为无限位
};

struct MachineMesh {
    std::string relativePath;       // 相对 .qmch 目录
    Mat4 modelMatrix;               // STL 局部摆放
    bool visible = true;
    TriMesh mesh;                   // 可选:已加载/已预变换的显示网格
};

struct MachineComponent {
    std::string name;
    std::string subsystem;          // 原样保留 qmch 的 Subsystem
    MachineComponentType type = MachineComponentType::Other;
    int parent = -1;                // 根为 -1
    Vec3 position;                  // Position
    Vec3 rotationDeg;               // Rotation I,J,K
    DrawStyle draw = DrawStyle::Shaded;
    AxisLink link;
    Color { float r,g,b; } appearance; // Appearance RGB/255
    std::vector<MachineMesh> meshes;
};

struct MachineDefinition {
    std::string name;
    std::string machineType;        // "Mill" / "Lathe"
    std::string sourcePath;
    std::vector<MachineComponent> components;
    // 拓扑模板(代码构造,预留给无 .qmch 的手工机床):
    static MachineDefinition presetXyz();
    static MachineDefinition presetXyzC();
    static MachineDefinition presetXyzAC();
    static MachineDefinition presetXyzBC();
    ValidationResult validate(std::string* error) const; // 单根/无环/父存在/寄存器唯一
    int findByRegister(AxisRegister) const;
    int findWorkpieceAttach() const; // attach 部件,否则转台链末端,否则根
};
```

- `AxisRegister` 到 QML 展示/状态字符串可映射；内部轴值用
  `AxisValues {double x,y,z,a,b,c; bool has(AxisRegister)}`（未配置的寄存器忽略）。
- `validate()` 检查并把问题分为 error / warning：
  - error：多于一个根（允许根无父但必须唯一）、`parent` 非法或成环、`Axis`
    不是带可选负号的 X/Y/Z、线性轴 `Register` 非 X/Y/Z/None、旋转轴 `Register`
    非 A/B/C/None；
  - warning：`Register` 重复（车床双子系统的 `X/Y/Z/C` 会重复，保留 `subsystem`
    区分，`findByRegister` 取首个，显示不受影响；铣削拓扑识别时若相关链上寄存器
    不唯一则判 `Unsupported`）、无 `attach` 部件、未知 `Type`。
  - `validate()` 本身只返回结构化 error/warning 列表，不直接失败；`qmch` 导入
    在存在 error 时失败，仅有 warning 时成功并展示警告摘要（保证车床 `.qmch` 能
    正常导入显示）。
- 拓扑模板 `presetXyz/presetXyzC/presetXyzAC/presetXyzBC` 构造对应部件树与
  `AxisLink`（无网格，供单测与无 .qmch 的演示使用）。

### 6.2 `.qmch` 导入

`QmchImportResult importQmch(path, options)`：

- 输入 `.qmch` 路径，输出 `MachineDefinition`（已加载全部 STL 到内存）及
  警告列表（缺 STL、未知类型、旋转约定提示等）。
- 解析 XML → 按文档顺序建立部件（先收集名字，再解析 `Attach` 解析父下标）。
- 对每个 `<STL>`：`File` 相对 `.qmch` 所在目录解析（`std::filesystem::u8path`）；
  调用 `readStlFile(path)` 重载读取；把三角形按 `ModelMatrix` 预变换并合并到
  该部件的显示网格 `TriMesh`（保留原 `MachineMesh` 列表用于诊断）。应用
  `Draw` 与 `Appearance`（RGB 0..255 → 0..1）。
- `Link`：`Axis` 解析为方向（含 `-Z`/`-Y` 负号）；`Register` 字母映射到
  `AxisRegister`，`Register` 为 `Spindle` 等非轴名字或空时视为 `None`。
- 部件 `Type` 映射：`base/linear/rotary/spindle/tool/attach/gang_tooling_post`
  直接映射；`other` 映射为 `Other`，再按名称归类——名称含 `Enclosure`/
  `外壳` → `Enclosure`；名称含 `Door`/`门` → `Door`。此外父链已属于
  `Enclosure`/`Door` 且 `Register=None` 的部件（如 DMU80P 挂在 `Enclosure` 下
  的 `Front Door/Side Door/Tool Changer Door`，其 qmch `Type` 为 `linear`）
  也归为 `Door`（保留其原 `AxisLink`，首期不驱动）。未知类型归 `Other` 并记
  警告。`Turret` / `Spindle` / `Tool` 子元素只保留名称/属性字符串。
- 除 `.qmch` 中被 `<STL>` 引用的文件外，还会自动补全同目录下未被引用且文件名
  含 `enclosure`/`door`/`logo`/`name` 的 STL（如 Hermle42 的外壳、门、红色
  把手与标识）：这些附件与基座 STL 处于同一装配坐标系，使用基座首个 STL 的
  ModelMatrix 作为装配变换，挂到 Base 部件下并归类为静态 `Enclosure`/`Door`
  （参与「隐藏外壳/门」开关）；其他未引用文件（备用主轴/夹具/激光等）不加载。
- 导入后调用 `validate()`：有 error 时返回失败与错误信息；仅 warning 时成功，
  警告随 `QmchImportResult` 返回（车床的重复 `Register`、`-Z`/`-Y` 轴方向均属
  正常数据，不失败）。
- 支持一次性导入目录内某台机床（`library/machine/<name>/<name>.qmch`）。GUI 扫描
  `library/machine`（从应用目录和当前目录向上查找，或环境变量
  `CAMX_MACHINE_LIBRARY` 指定）列出所有 `.qmch`；也允许用户手选文件。

### 6.3 正运动学（`kinematics.h`）

```cpp
struct AxisValues {
    double x=0,y=0,z=0,a=0,b=0,c=0;
    double& operator[](AxisRegister);
    double operator[](AxisRegister) const;
};

struct KinematicsState {
    std::vector<Mat4> componentWorld; // 与 components 同序
    Mat4 toolFrame;                   // 主轴/刀具基准系(世界)
    Vec3 toolTip;                     // 世界刀尖 = toolFrame*(0,0,-toolLength)
    Vec3 toolAxis;                    // 单位刀轴(世界)= +Z(toolFrame),从刀尖指向主轴,
                                      // 与 ToolPose.toolAxis / 刀柄方向一致
    Mat4 workpieceWorld;              // 工件装夹系(世界,含偏置)
    Mat4 workpieceToWorld() const;    // = workpieceWorld
    Mat4 worldToWorkpiece() const;    // = workpieceWorld.inverseRigid()
};

KinematicsState evaluateKinematics(const MachineDefinition& def,
                                   const AxisValues& axes,
                                   double toolLength,
                                   const Vec3& workpieceOffset = {});
```

- 通用部件树正向遍历：按 6.1 约定累乘局部矩阵；轴值按部件 `link.reg` 取值。
- `workpieceWorld` = `W(attachComp) · T(workpieceOffset)`。
- 刀具链末端：`Spindle` 类型部件（没有则 `Tool` 类型部件，再没有则根到最深的
  子链末端）；`toolFrame = W(spindle)`，`toolAxis = +Z(toolFrame)`（即
  `toolFrame` 旋转部分第三列，从刀尖指向主轴/刀柄，与 `ToolPose.toolAxis`
  同向同义），`toolTip = toolFrame * (0,0,-L)`（物理切削方向为 -Z，刀尖在
  基准点下方 L 处）。
- 组件矩阵用于视口显示；刀具与工件查询用于逆解与测试。

### 6.4 拓扑识别与逆运动学 / RTCP

`enum class MachineTopology { Xyz, XyzC, XyzAC, XyzBC, Unsupported };`
`MachineTopology classifyTopology(const MachineDefinition&)`：

- 找刀具链（根→tool/spindle）与工件链（根→attach/转台末端）上的寄存器。
- 规则：
  - 仅有 X/Y/Z 线性 → `Xyz`；
  - 线性 X/Y/Z + 工件侧单个 C（绕 Z 的旋转轴）→ `XyzC`；
  - 线性 X/Y/Z + 工件侧 A 且 A 下挂 C（无刀具侧旋转）→ `XyzAC`；
  - 线性 X/Y/Z + 刀具侧 B + 工件侧 C → `XyzBC`；
  - 其余（含车床、缺轴、多轴）→ `Unsupported`。
- 判定同时校验各轴在链上的位置，不要求名字固定为 `"X"` 等，只看 `Register`。

求解接口：

```cpp
struct WorkpiecePose {
    Vec3 tip;        // 工件坐标刀尖
    Vec3 toolAxis;   // 工件坐标单位刀轴,从刀尖指向主轴(同 ToolPose.toolAxis;
                     // 竖直铣削时为 (0,0,1),此时与机床主轴 +Z 同向)
    bool hasHint = false;   // 位姿流可选转轴提示
    AxisValues rotationHint; // 如 XYZ-C 的 C、奇异点的 C
};

struct SolveOptions {
    double toolLength = 0.0;
    Vec3 workpieceOffset{0,0,0};
    AxisValues previous;      // 用于奇异点/多解分支选择与增量连续性
    bool checkLimits = true;
};
struct SolveResult {
    bool ok = false;
    std::string error;              // 无解/不支持的拓扑/刀轴不可达
    std::vector<std::string> warnings; // 超行程、奇异位形(附轴名与值)
    AxisValues axes;
};
```

1. **RTCP NC 求解** `solveRtcpBlock(def, commandedRotary, targetTipWp, options)`：
   - 转轴（A/C 或 B/C）直接取程序块命令值写入 `axes`；
   - 由正运动学公式反求线性轴：目标机床刀尖 = `W_workpiece(rotaries) · tip_wp`，
     线性轴链的平移贡献与机床 X/Y/Z 一一对应（链上常量偏移由
     `evaluateKinematics` 在零线性轴时求得，或解析累加），得到 X/Y/Z；
   - 校验刀轴与目标一致（理论上由转轴命令决定）；限位检查。
2. **位姿流求解** `solveWorkpiecePose(def, WorkpiecePose, options)`：
   - 按拓扑闭式解：
     - 通用关系：`a_tool_machine` 为机床刀轴（各拓扑由主轴链 `+Z` 求得，零轴
       位姿下为 `(0,0,1)`），则 `R_wp · toolAxis_wp = a_tool_machine`。
     - `XyzAC`（双转台）：求 A,C 使 `R_wp(A,C) · toolAxis_wp = a_tool_machine`
       （等价 `R_wp(A,C)^T · a_tool_machine = toolAxis_wp`）；写成分量方程先解
       A（绕 X）、再解 C（绕 Z）；两解/多解时选满足限位、与 `previous` 角度差
       最小且连续的分支；A≈0（刀轴与 C 转台轴近平行、C 无法由刀轴确定）时
       C 奇异，保留 `previous.c`/`hint` 并记警告。随后同 RTCP 解 X/Y/Z。
     - `XyzBC`（摆头 B + 转台 C）：刀轴在机床中的方向由 B 决定，再经 C 转台逆
       旋转到工件坐标；解 B、C；刀轴近竖直（B≈0 或奇异）时 C 不定，用
       `previous`/`hint` 并记警告。随后解 X/Y/Z。
     - `XyzC`：刀具始终竖直，`toolAxis_wp` 必须为 `(0,0,1)`（容差内，同
       `ToolPose` 约定），否则报「4 轴机床无法实现倾斜刀轴」；C 取 `hint`
       （位姿流无 hint 则保持 `previous.c`，初始 0）；再解 X/Y/Z。
     - `Xyz`：`toolAxis_wp` 必须为 `(0,0,1)`；解 X/Y/Z。
   - 所有拓扑都做限位检查（超行程写入 warnings，不截断轴值）。
   - 闭式公式不要求写死在 `.h` 注释里；实现以「`evaluateKinematics(solve(pos)).toolTip/toolAxis`
     等于输入（误差 < 1e-6 mm / 1e-9）」往返测试为准，并覆盖两解分支与奇异点。

### 6.5 机床 NC 解析（`machine_nc.h`）

现有 `parseNcText` 保持行为不变（材料去除仿真在用，遇到 A/C 置
`hasRotaryMotion` 并拒绝）。新增：

```cpp
enum class MachineMoveKind { Rapid, Linear, Arc };
enum class Plane { XY, XZ, YZ };

struct MachineNcBlock {
    MachineMoveKind kind = MachineMoveKind::Rapid;
    Plane plane = Plane::XY;
    std::uint32_t line = 0;
    bool hasWord[6];      // X,Y,Z,A,B,C 是否在本块出现
    double word[6];       // 本块轴词原始数值(mm 或度);模态/增量由轨迹构建器
                          // 按当前模式(轴坐标/RTCP)解释
    bool incremental = false; // 当前 G91 生效(G90/G91 模态)
    bool hasI=false,hasJ=false,hasK=false;
    double i=0,j=0,k=0;
    bool clockwise = false;   // G2=true, G3=false（仅 Arc 有效）
    bool rtcp = false;        // 当前 G43.4 生效
    bool machineCoords=false; // G53 块
    bool absolute = true;     // G90/G91
    int tool = 1;
    double feed = 0.0;
};

struct MachineNcProgram {
    bool ok=false;
    std::string error;
    std::vector<MachineNcBlock> blocks;
    std::uint32_t skipped=0, unsupported=0;
};
MachineNcProgram parseMachineNcText(const std::string&, std::size_t maxLines=0);
MachineNcProgram parseMachineNcFile(const std::string& path, std::size_t maxLines=0);
```

- 分词逻辑与 `nc_program.cpp` 共用（提取到 `nc_words.h`，不改原解析器语义）。
- 模态：G90/G91 绝对/增量（对 X/Y/Z 和 A/B/C 都生效）；G20/G21 单位（度不受
  单位影响）；G17/G18/G19 平面（圆弧首期支持 XY 平面，XZ/YZ 记 unsupported）；
  G43.4 开 RTCP、G43.5 关（或按控制器约定：G43.4 开启，G49/G43.5 关闭，均
  识别）；G53 仅影响本块为机床坐标；G54–G59 记录但不改变坐标（工件偏置由
  对话框参数提供）；G0/G1/G2/G3 模态保持。
- **工件坐标块（所有非 G53 块，含 G43.4 开启与普通 G 代码）**：X/Y/Z 为工件
  坐标系下的刀尖位置（工件系由装夹部件 + 对话框 `workpieceOffset` 决定，等价
  于 G54 之后的编程坐标），A/B/C 为转轴指令角度；只出现旋转词或只出现位置词
  都按模态补全。这样同一份 NC 在机床仿真与材料去除仿真中走同一条刀尖路径
  （与既有三轴案例一致）；G43.4/G49 只记录 RTCP 开关状态，坐标解释一致。
- **模态与初始化**（NC 解析器只产块，模态工作坐标的解释在轨迹构建器里完成）：
  - 轨迹构建维护两套模态量：当前机床轴值 `axes`（初始取各轴 `InitValue`）和
    当前工件坐标刀尖 `tip_wp`、转轴模态 `rotaryModal`。
  - 首次进入工件坐标块时：用当前 `axes` 做正解得到物理刀尖，再变换到当前
    工件坐标系，作为 `tip_wp` 的初值；`rotaryModal` 取当前轴值。只含转轴词
    的块（如 `A90 C45` 或 `G43.4 A90 C45`）保持刀尖在工件坐标原位不动、由
    线性轴补偿。
  - 每个工件坐标块按插值后的 `(tip_wp, rotary)` 用通用线性解算器
    `solveLinearForTip` 求 X/Y/Z 轴（支持 Xyz/XyzC/XyzAC/XyzBC）；求解时一并
    检查限位并给出警告。
  - `G53` 块始终按机床轴坐标解释：X/Y/Z（及转轴词）直接作为机床轴目标值，
    不按工件刀尖解释，也不更新 `tip_wp` / `rotaryModal`；之后非 G53 块回到
    原工件坐标模态。
- 圆弧：G17 平面内 I/J 相对起点（I/J 可缺省，缺省按 0；两者都缺省视为不支持）、
  G2 顺时针/G3 逆时针；起终点半径不一致按
  现有 `flattenArc` 的线性半径过渡处理（复用其逻辑或提出公共函数）；圆弧块
  是否带转轴同时运动按线性插值处理（五轴联动以直线块为主）。
- 缺参、无效块计入 skipped；G18/G19 圆弧、G41/42 等不影响解析，按非运动/忽略。

### 6.6 刀路位姿流入口

```cpp
struct ToolpathPoseSample {
    ToolPose pose;            // 工件坐标刀尖 + 刀轴(+Z 从刀尖指向刀柄,同 ToolPose)
    bool hasAxisHint = false;
    AxisValues axisHint;      // 可选:显式转轴(如 C 或 A/C),用于 XYZ-C/奇异点
};
```

- 约定沿用 `Sim/NC/tool_pose.h`：`ToolPose.tipPosition` 为工件坐标刀尖，
  `toolAxis` 为单位刀轴方向（ToolLocal +Z，从刀尖指向刀柄，竖直加工为
  `(0,0,1)`）。它与机床主轴链求得的 `a_tool_machine = +Z(spindle)` 是同一个
  物理方向，可直接代入 6.4 的方程，不需要取反；IK 内部只用 `toolLength` 把
  基准点与刀尖分开（`toolTip = toolFrame·(0,0,-L)`）。
- 轨迹构建时相邻位姿之间：刀尖位置线性插值，刀轴 `Quat::slerp`，再逐采样点
  调用 `solveWorkpiecePose`；若样本带 `axisHint`，优先用其转轴值并把刀轴一致性
  作为校验（不一致仅警告/或使用提示值）。
- 对 `XyzC`：位姿流必须提供 C 的 `axisHint`（或轨迹外部单独给 C 序列）；无
  hint 时保留上一 C 并在首个样本后给一次警告。

### 6.7 轨迹构建与采样（`machine_trajectory.h`）

```cpp
struct MachineTrajectoryOptions {
    double maxLinearStepMm = 2.0;      // 位置采样步长
    double maxAngularStepDeg = 1.0;    // 转轴采样步长
    ArcFlattenOptions arc;             // 圆弧离散(默认同现有)
    double toolLength = 0.0;
    Vec3 workpieceOffset{0,0,0};
    bool checkLimits = true;
};

struct MachineTrajectorySample {
    AxisValues axes;
    std::uint32_t sourceBlock = 0; // 来源块/位姿段下标,供状态显示
    double segmentProgress = 0.0;  // 0..1,块内进度
    // 可选缓存:工件坐标刀尖与刀轴(供显示刀尖轨迹/调试)
};

struct MachineTrajectory {
    bool ok=false;
    std::string error;
    MachineTopology topology = MachineTopology::Unsupported;
    std::vector<MachineTrajectorySample> samples;
    std::vector<std::string> warnings; // 超行程/奇异,附块行号
};

MachineTrajectory buildTrajectoryFromNc(const MachineDefinition&,
                                        const MachineNcProgram&,
                                        const MachineTrajectoryOptions&);
MachineTrajectory buildTrajectoryFromPoses(const MachineDefinition&,
                                           const std::vector<ToolpathPoseSample>&,
                                           const MachineTrajectoryOptions&);
```

- 块类型与处理：
  - 工件坐标块（非 G53）：起点/终点为工件坐标刀尖 + 模态转轴角度；在工件坐标
    下对刀尖线性插值（G17 圆弧先离散成折线）、转轴角度线性插值，逐采样点用
    `solveLinearForTip` 求线性轴；采样数由刀尖位移与转轴角度变化决定
    （G0/G1 同理）。
  - G53 块：按机床轴坐标在轴空间线性插值/圆弧离散，直接得到各轴值。
  - 位姿流：见 6.6，每段按位置/角度变化采样并 `solveWorkpiecePose`。
- 首样本为起始姿态（不产生运动也可以生成 1 个样本，保证进度条与初始画面）。
- 求解失败：整体失败返回 `ok=false, error`（含首错块行号）；超行程/奇异只记
  warnings 并在轨迹中继续（轴值取求解值）。
- 车床等 `Unsupported` 拓扑：`buildTrajectory*` 返回明确错误，GUI 仍可加载显示。

### 6.8 GUI

**视口（`GraphicsViewport`）**

新增（由 GUI 线程调用；跨线程经 `m_input` 待处理字段，与现有仿真字段同模式）：

```cpp
struct MachinePartDisplay { int id; std::string name; TriMesh mesh; // 局部网格
                             float r,g,b; double transparency; bool visible; };
void machineSetParts(const std::vector<MachinePartDisplay>& parts); // 清旧建新,AIS_Shape
void machineSetPartTransforms(const std::vector<Mat4>& worlds);     // 逐部件 gp_Trsf
void machineSetVisibility(const std::vector<bool>& visible);        // 外壳/门开关
void machineSetToolMesh(const TriMesh& mesh);                       // 简化刀具(按 D/L)
void machineSetToolPose(const Mat4& spindleWorld);                  // 刀具随主轴
void machineSetToolVisible(bool on);
void machineClear();
void machineFitAll(); // 按当前可见部件包围盒 FitAll
```

- 每个部件用 `Mayo::shapeFromTriMesh` 建 `AIS_Shape`，颜色用 `Appearance`，
  `Draw="translucent"` 的部件调用 `SetTransparency(0.65)`；部件名挂在对象上
  便于调试。部件集合独立于 `m_currentObjects` 与现有仿真毛坯/刀具对象，
  `machineClear()` 只清理机床对象（不动导入模型；启动机床仿真时可顺便清理
  现有仿真毛坯/刀具显示，避免混在一起）。
- 每帧变换：把列主序 `Mat4` 转为 `gp_Trsf`，`m_scene->setObjectTransformation`，
  最后 `m_view->Invalidate()`。面板/外壳/门的可见性由控制器传入每部件的
  `visible` 向量，切换时只 Add/Erase 对应对象（保留位姿）。
- 「隐藏外壳/门」(`showEnclosure=false`)：控制器把 `MachineComponentType::Enclosure`
  或 `Door` 的部件及其所有后代子树置为不可见，其余部件可见。（DMU80P 的
  `Enclosure` 及三个门部件由 6.2 规则归类，可隐藏；Hermle42 的 `.qmch` 未引用
  外壳/门模型，暂无此类部件。）
- 刀具：独立显示对象表示当前刀具（切削部分 + 非切削刀杆 + 刀柄，由
  `Sim/Tool/tool_display_mesh` 生成；主轴基准系内刀尖在 `(0,0,-L)`，刀杆与切削
  部分同径、刀杆长 50 mm，刀柄直径 45 mm、长 60 mm，顶端位于主轴坐标 `z=0`
  并向下延伸、不伸入主轴；机床运动学的 L = 刀柄 60 + 刀杆 50 + 切削部分长度），每帧直接由
  `KinematicsState.toolFrame` 变换；开关同现有
  `showTool`。普通仿真的刀具显示同样使用该完整刀具网格；**刀杆与刀柄仅用于
  显示，不参与扫掠体/材料去除**（扫掠体仍只用切削部分 profile/网格）。

**控制器（`MachineSimulationController`，QObject，QML 注册 `CAMX.Simulation`）**

- Q_PROPERTY：`viewport`, `busy/running`, `status`, `progress`, `displayStep`,
  `totalSteps`, `scrubEnabled`, `timelinePlaying`, `playbackSpeed`,
  `elapsedSeconds`/`remainingSeconds`（可选），`machineName`, `machineInfo`
  （拓扑/部件数/警告摘要）, `showEnclosure`（控制 Enclosure/Door 部件显隐）,
  `showTool`, `loaded`。
- Q_INVOKABLE：
  - `loadMachine(const QUrl& qmchUrl)`（也提供 `loadMachinePreset(name)` 可对齐
    预设拓扑，用于无文件的演示/测试）；
  - `startNc(const QUrl& ncUrl, double toolLength, double offsetX, double offsetY,
    double offsetZ)`；`startDemoPoses()`（内置 5 轴示例位姿流，验证第二入口）；
  - `play()/pause()/togglePlayback()/seek(int step)/reset()/fitView()`。
- 线程模型：STL 读取 + qmch 解析 + NC 解析 + 轨迹构建在 worker 线程执行（参考
  `SimulationController` 的 generation/cancel/queued invoke 模式），完成后把
  部件网格/颜色/可见性与轨迹交回 GUI 线程；播放/seek 在 GUI 线程按步进定时器
  推进（速度由 `playbackSpeed` 控制），每步用 `evaluateKinematics` 算部件世界
  矩阵并调用视口 `machineSetPartTransforms`。进度条总步数 = 轨迹采样数；
  `seek` 直接跳到指定样本并同步视口。
- 加载时把当前机床全部部件网格（已按 `ModelMatrix` 预变换）一次性上传，之后
  只更新矩阵；重置清空机床显示与轨迹。

**仿真模式与工具栏（QML）**

- Ribbon「仿真」页最左侧新增「模式」组：下拉「普通仿真 / 机床仿真 / 同框对比」，
  默认普通仿真。三种视图共享同一份毛坯、刀具与回放时间轴状态：
  - 普通仿真：只显示毛坯/刀具（按工件坐标系），隐藏机床但保留机床状态；
  - 机床仿真：显示整机，毛坯/刀具按机床装夹世界矩阵与运动学摆放；
  - 同框对比：同一窗口左右双 3D 视口，左侧机床视图、右侧普通仿真视图，
    两者共享同一仿真状态与播放控制（右侧副视口只应用单位装夹矩阵与普通刀具）。
  - 模式切换不重置任何仿真状态：普通→机床只是显示出机床并把毛坯/刀具落到
    机床上（若时间轴来自普通仿真，则按当前刀具位姿逆解机床轴值跟随）；
    机床→普通只是隐藏机床并把毛坯/刀具放回工件坐标系显示。
- 机床仿真模式下显示「机床」组：下拉列出机床库 `.qmch`，默认选中并自动加载
  `Mill_5Axis_AC_Hermle42`；切换下拉选项即重新加载所选机床。
- 工具栏布局：三轴切削与球头下刀合并为 3 列 × 2 行按钮网格；模型与精度上下两行
  合并为一组；结果/毛坯/扫掠/刀具显示开关按 2 × 2 两行一组；控制按钮与动画速度
  上下两行合并为一组；普通仿真与机床仿真的右侧按钮完全相同（模式与机床选择器
  始终显示在最左侧）。
- 仿真页动作按当前模式分发：
  - 普通仿真：三轴切削/S 件/下刀/NC 文件仿真等走既有材料去除 `SimulationController`；
  - 机床仿真/同框对比：三轴切削（综合/双刀/圆/方/三角）、五轴 S 件、球头下刀按钮
    调用 `MachineSimulationController` 的相同演示刀路（`startBuiltinDemo(kind, …)`），
    并显示对应毛坯盒；普通与机床视图共享 `SimulationController` 的分页毛坯、
    刀具与回放时间轴，控制（暂停/重置）、速度、刀具显隐、底部进度条统一绑定
    共享仿真状态。
- 「机床」组内提供「机床门 / 开门（关门）」按钮：Hermle 双开门为左右平移门（左门向 -X、右门向 +X 各平移约 90% 门宽，0.45 s 平滑动画），门把手随门运动；无门铰链条件的机床按钮仅切换状态不影响运动。
- 首次进入机床/同框视图时按需加载所选机床（默认 `Mill_5Axis_AC_Hermle42`），
  切换视图不重新加载/不清空机床与仿真状态；按模式切换只更新视口布局与
  机床显隐，并按视图范围重新适配相机。
- 「机床仿真…」对话框保留，用于 NC 程序 / 毛坯 STL / 内置示例的详细启动。

**对话框与入口（QML）**

- `Ribbon.qml`「仿真」页新增按钮「机床仿真…」→
  `CamxWindow.openMachineSimulationDialog()`。
- `MachineSimulationDialog.qml`（仿 `NcSimulationDialog.qml` 样式）：
  - 机床：下拉列出扫描到的 `library/machine/*/*.qmch` + 「浏览…」手选；
    显示选中机床的拓扑与部件概况（加载后可显示警告数）；
  - 输入源：单选「NC 程序」/「内置五轴刀路示例」/「内置三轴综合刀路示例」
    （复用既有三轴综合测试刀路，便于对照验证）；NC 程序选择文件；机床模式
    下「实测案例 → NC 文件仿真…」也打开此对话框的 NC 页；
  - 参数：刀具直径 D(mm，默认 12)、切削部分长度 L(mm，默认 50)、底部圆角
    R(mm，默认 0；R=0 平底刀，R=D/2 球头刀，中间为圆角刀)；NC 实测案例使用
    该 D/L/R 同时生成切削母线（与普通 NC 仿真一致）与视口刀具；工件偏置
    X/Y/Z(mm，默认 0/0/0)；
  - 毛坯：内置示例自动带与既有案例一致的毛坯盒（三轴综合 150×80×20、五轴
    200×80×40）；NC 模式选择毛坯 STL（按工件坐标显示并参与切削）；「显示
    毛坯」开关。毛坯在工件坐标系内生成/加载，随工件装夹/转台世界矩阵逐帧
    变换，并参与材料去除（见 §6.9）；
  - 按钮：加载机床 / 开始仿真 / 取消；错误通过现有 toast 提示。
- 主窗口底部仿真控制栏：始终绑定共享 `SimulationController` 的进度/播放/状态
  （`displayStep/totalSteps`、`scrubEnabled`、`timelinePlaying`、`playbackSpeed`、
  `status`）；机床加载状态在共享仿真无状态时作为状态文本回退显示。
- 启动新的机床轨迹时会建立新的共享仿真时间轴（旧状态被本次仿真替换属正常）；
  仅切换视图模式不会清空共享毛坯/刀具/时间轴。退出/重置时清空共享仿真状态并
  清除机床显示。

### 6.9 机床上的材料去除切削

- 原理与普通仿真一致：`Sim/Machine/machine_cutting.{h,cpp}` 提供 Qt-free 的
  `runMachineCuttingJob`，输入工件坐标系闭合毛坯网格 + 刀具位姿段序列
  （机床轨迹采样经 `evaluateKinematics` 与 `worldToWorkpiece` 变换到工件坐标系）
  + 每段刀具规格（直径/切削长度/圆角半径：0=平底刀，D/2=球头刀），复用
  `ZMapModel` + `ZMapSweepProcessor`（三轴/刀轴恒竖直 +Z 且选择 Z-MAP）与
  `TriDexelModel` + `MotionSegmentProcessor`（含倾斜/旋转刀轴或选择 Tri-Dexel），
  ChunkManager + ChunkPageBuilder 输出分页显示增量。
- 机床控制器 `MachineSimulationController` 在轨迹就绪后计算：
  - 各采样在工件坐标系下的 `ToolPose`（`evaluateKinematics` + `worldToWorkpiece`）与
    对应完整显示刀具网格（刀尖在原点、+Z 指向主轴，含刀杆/刀柄）；
  - 工件坐标系切削段（跳过工序间空行程，按演示工序切换平底/球头刀具规格）；
  - 未知/无毛坯情况仍传入采样位姿与刀具网格，由 `SimulationController` 建立
    仅刀具运动的时间轴（不做材料去除）。
  调用 `SimulationController::startMachineCutting(...)`（经 `cuttingController`
  绑定同一窗口的 `SimulationController` 实例），复用其分页显示、时间轴回放、
  暂停/进度/导出流程。时间轴帧携带真实 `ToolPose` 与刀具显示网格，因此切回
  普通模式或同框右侧视口时，同一份毛坯与刀具状态可直接按普通仿真方式显示/
  回放/拖动。
- 工序间空行程不参与切削（内置多工序演示按各工序起始位姿跳过工序切换段，
  与普通仿真各工序独立扫掠一致）；Z-MAP/Tri-Dexel 选择来自工具栏「模型」，
  非竖直刀轴自动回退 Tri-Dexel；精度来自工具栏「精度」；「结果（只显示最终
  结果）」生效时中间帧仅推进刀具/机床动画。
- 显示：切削后的毛坯继续使用分页显示对象（毛坯面青蓝/切削面紫色）。主视口
  （单视图或同框左侧机床视口）在机床可见时通过
  `GraphicsViewport::simulationSetStockPose(workpieceWorld)` 设置工件装夹/转台
  世界矩阵，该矩阵同时作用于分页毛坯与仿真刀具位姿；隐藏机床时恢复单位矩阵
  （普通视图）。同框右侧副视口始终按单位装夹矩阵显示同一分页毛坯与仿真刀具；
  `SimulationController` 将所有毛坯页/刀具/扫掠体更新广播到主视口与副视口。
- 同步：`SimulationController::displayStepChanged` 驱动 `MachineSimulationController`：
  - 当前时间轴为机床切削/轨迹时按采样下标 `applyDisplayStep` 应用各轴位姿；
  - 当前时间轴来自普通仿真时，由 `SimulationController` 当前刀具 `ToolPose`
    经 `solveWorkpiecePose` 逆解机床轴值（主轴到刀尖长度取当前刀具显示网格总高），
    使整机与普通仿真视口同屏同步。
  鼠标拖动进度条、播放/暂停、播放速度、状态与进度统一作用于共享时间轴。

### 6.10 构建与测试接入

- `src/Sim/CMakeLists.txt` 加入 `Machine/*.h/.cpp`。
- `tests/sim/CMakeLists.txt` 加入 4 个新测试可执行文件（沿用现有
  `test_runner.h` 风格），使用 `library/machine` 真实 `.qmch` 时以源码目录路径
  传入，保证在构建目录运行也能找到；若文件缺失则跳过该用例并说明。
- `src/Gui/CMakeLists.txt` 在 `CAMX_WITH_OCCT` 打开时加入
  `MachineSimulationController.{h,cpp}`，`qml.qrc` 加入对话框。
- `src/Main/main.cpp` 注册 `qmlRegisterType<MachineSimulationController>`，
  QML 实例放在 `CamxWindow.qml`（与 `SimulationController` 并列）。

## 7. 行为约定与边界情况

- **轴值与单位**：线性 mm，旋转度；`G20` 英寸只缩放 X/Y/Z。轴值始终以机床轴
  坐标（`AxisValues`）表示；工件的 `Position/Rotation` 与 `workpieceOffset`
  决定 G-code 工件坐标到机床的映射。
- **初始姿态**：无 NC 或加载机床后，各轴取 `InitValue` 正解出各部件位姿并发送给
  视口（含静态车床），再执行 FitAll；不等到轨迹启动才摆放部件。
- **工件坐标块（非 G53）**：X/Y/Z 为工件坐标刀尖（`workpieceOffset` 即工件
  坐标系相对装夹部件的偏置），A/B/C 为转轴指令角度；与材料去除仿真保持同一
  刀尖路径。未配置的轴出现命令词时记警告（不失败）。G54–G59 不改变坐标
  （偏置来自对话框参数）。G43.4/G49 只记录 RTCP 开关。G53 按机床轴坐标直接
  驱动，不改变工件坐标模态。
- **刀轴方向**：全程与现有 `ToolPose.toolAxis` 一致（从刀尖指向刀柄，竖直为
  `(0,0,1)`）；`KinematicsState.toolAxis` 与 `WorkpiecePose.toolAxis` 同义。
- **超行程**：记录警告（含行号、轴名、值、限位），不截断不中止；轴坐标模式轨迹
  在每块终点同样按 `checkLimits` 检查限位；工件坐标块由求解器检查全部轴。
- **奇异/无解**：位姿流或 RTCP 求解失败返回错误；奇异用上一姿态分支并警告。
- **圆弧**：支持 G17；`I/J` 相对起点；整圆（起终点重合）与现有
  `flattenArc` 一致；半径不一致按现有线性过渡策略。
- **空程序/无运动**：加载成功但轨迹为空 → 状态提示，不崩溃。
- **STL 缺失**：记录警告并跳过该 STL，其余部件照常；全部缺失则加载失败。
- **大文件**：轨迹采样数量在轨迹构建时一次性生成；用户取消/重置后 worker 结果
  按 generation 丢弃（沿用现有控制器做法）。

## 8. 测试与验收

**单元测试（Qt-free，CTest）**

1. `test_qmch_importer`：
   - 解析 Hermle42：部件数、`Attach` 树、轴寄存器 A/C 与限位、STL 文件数与
     网格非空、颜色/`Draw` 映射、`Attachment` 部件类型为 `Attach`；
   - 解析 DMU80P（B 旋转初始 45°、Spindle 子部件抵消；`Enclosure` 及三个门
     部件归类为 `Enclosure`/`Door`）、Mikron（XYZ）；
   - 解析车床 `.qmch`（含 `Composite_StarSR20` 的 `-Z`/`-Y` 有符号轴与重复
     `Register`、中文 STL 文件名路径）：无 error、warning 含重复寄存器；
   - 坏 XML/缺 STL/循环 Attach 的错误路径。
2. `test_machine_kinematics`：
   - 正解：Hermle 初始姿态刀尖 ≈ (340,370,220 - L)（按主轴原点约定，允许链上
     常量偏移）、刀轴 = `(0,0,1)`（与 `ToolPose` 一致）、C 转台中心位置符合
     STL；
   - 每个拓扑：随机/网格采样 `axes` → `evaluateKinematics` 得到工件坐标位姿
     → `solveWorkpiecePose` → 再 `evaluateKinematics`，误差 < 1e-6 mm / 1e-9
     （XYZ、XYZ-C、XYZ-AC、XYZ-BC，含 A/C 限位边界与多个象限）；
   - RTCP 块求解：给定 A/C 与工件坐标刀尖，解出线性轴后正解刀尖 = 输入；
   - 限位超程产生 warning；XYZ-C 倾斜刀轴报错；奇异点（如 XYZ-AC A=0、
     XYZ-BC B=0）分支稳定并给 warning；
   - 不支持拓扑（车床）`classifyTopology` 返回 `Unsupported`。
3. `test_machine_nc`：
   - A/B/C 模态与增量（G91）、G43.4/G43.5（或 G49）切换、G53 块不更新工件
     坐标、G54–G59 识别、G17 圆弧、首块定位、注释/行号；
   - 现有 `parseNcText` 行为回归不变量（可复用现有 test_nc_parser 覆盖）。
4. `test_machine_trajectory`：
   - 三轴合成 NC（方框/圆）→ 轨迹样本数、起终点轴值与模态；
   - XYZ-AC RTCP 五轴联动合成 NC（X/Y/Z 直线 + A/C 同步变化）→ 采样后刀尖在
     工件坐标下沿直线/圆弧、刀轴符合 A/C 指令；
   - RTCP 模式切换：程序首块 `G43.4 A90 C45`（无 X/Y/Z）从 `InitValue` 正解
     刀尖作为初始工件坐标刀尖，切换前后物理刀尖连续；G53 块按机床轴坐标移动
     后回到 RTCP 模态；G43.5 后 X/Y/Z 按轴坐标解释；
   - 位姿流示例（倾斜刀轴直线 + 旋转）在 XYZ-AC 与 XYZ-BC 上逆解后正解误差；
   - 取消/错误路径、lathe 拓扑报错。
5. 性能/规模（手动或宽松用例）：55k 块 NC 的解析与轨迹构建不检查耗时上限，
   只验证小规模不退化；不把全量真实 NC 放进 CTest。

**手动验收（GUI）**

- 运行 `build/run_camx.bat`（或相应 release 批处理），「仿真 → 机床仿真…」：
  - 分别加载 Hermle42、DMU80P、Mikron 与一台车床：整机 STL 正确装配、颜色/
    透明外壳正确、车床能显示不崩溃；
  - Hermle42 跑一段 XYZ-AC RTCP 五轴联动 NC（含 G43.4、A/C 变化）：主轴沿
    X/Y/Z 移动、A/C 转台/工作台旋转，刀尖相对工件坐标保持指令轨迹；播放/
    暂停/拖动进度/重置正常；
  - DMU80P 的外壳/门可隐藏观察内部（Hermle42 的 qmch 未含外壳/门条目，不做
    此项要求）；
  - 内置五轴示例位姿流：整机各轴联动正确；
  - 内置三轴综合刀路示例（或在 NC 模式加载由既有三轴案例生成的 G 代码）：
    刀尖在工件坐标系下的轨迹与材料去除三轴案例一致（Hermle42/DMU80P/Mikron
    均验证），刀轴保持竖直；
  - 错误提示：缺 STL、坏 qmch、车床跑轨迹、超行程与奇异提示在状态栏/toast 可见。

## 9. 实施顺序（建议）

1. `MachineDefinition` + `xml_lite` + `qmch_importer` + `stl_reader` 路径重载 +
   `test_qmch_importer`。
2. 正运动学 `kinematics` + 拓扑识别 + 逆解 `machine_ik` + 往返单测。
3. `machine_nc` 解析 + `machine_trajectory`（NC/位姿流）+ 单测。
4. `GraphicsViewport` 机床显示 API + `MachineSimulationController` + QML 对话框/
   入口/播放条绑定 + 手动验证。
5. 用真实 Hermle42/DMU80P 数据跑 RTCP 合成 NC 验收，补文档与截图（如需要）。

## 10. 留给实现者

- `Rotation I,J,K` 多轴组合顺序与正负号：按装配一致性核对并用测试固定（当前
  数据多为单轴角，影响有限）。
- 闭式逆解的具体公式与分支选择细节（以往返测试和限位/连续性为准）。
- `xml_lite` 支持的 XML 子集边界（以 `library/machine` 全部 `.qmch` 可解析为
  准，遇到超出子集的输入报清晰错误）。
- 播放速度与采样密度映射（每 tick 前进样本数）的具体参数，保证 55k 块样例可
  流畅拖动；避免一次 seek 做过重计算。
- 机床库目录扫描的路径策略细节（向上查找 `library/machine`、环境变量覆盖、
  用户手选兜底）。
- Hermle 主轴双变体 STL 的默认显示策略（先全显，必要时提供关闭入口）。
