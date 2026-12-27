# 机床仿真（Machine Simulation）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 新增 Qt-free 的机床模型/导入/正逆运动学/RTCP/NC 扩展/轨迹构建模块，并在 3D 视口实现整机随 NC 或刀路位姿流运动的动画（含 XYZ-AC 五轴联动）。

**Architecture:** `src/Sim/Machine/` 承载机床数据结构、极简 XML、`.qmch` 导入、正运动学、拓扑识别 + 闭式逆解、机床 NC 解析与轨迹采样；`src/Gui/` 新增视口部件显示 API、`MachineSimulationController` 与 QML 对话框/播放条，复用 OCCT AIS 与现有 `GraphicsScene::setObjectTransformation`。所有逆解均以「IK → FK = 目标位姿」往返测试验证。

**Tech Stack:** C++17、MSVC 2022、CMake（VS 17 2022 生成器，`build` 目录）、Qt 6.8.3 Quick/QML、OCCT 7.8 AIS（仅 GUI）。

**Spec:** `docs/superpowers/specs/2026-12-22-machine-simulation-design.md`

## Global Constraints

- `src/Sim`（含新增 `src/Sim/Machine`）必须 Qt-free / OCCT-free / 无第三方 XML-JSON 依赖；头文件以 `src/` 为根 include（如 `"Sim/Machine/machine_definition.h"`）。
- 全部新 `.cpp` 为 UTF-8 中文注释，MSVC 靠 `camx_sim`/测试的 `/utf-8`；新测试目标必须加入 `tests/sim/CMakeLists.txt` 的 `/utf-8` foreach 列表。
- 刀轴方向与现有 `Sim/NC/tool_pose.h` 一致：`toolAxis` 从刀尖指向主轴/刀柄，竖直加工为 `(0,0,1)`；刀尖 = `toolFrame * (0,0,-toolLength)`。
- 部件矩阵约定：`W = W(parent) · T(Position) · R(Rotation I,J,K) · M_axis(q)`，`R = Rz(K)·Ry(J)·Rx(I)`（度）；线性轴沿 `axisDir*q` 平移，旋转轴绕 `axisDir` 转 `q` 度；STL 先乘 `ModelMatrix` 再随部件变换；`InitValue` 为初始轴值。
- 工件装夹系 = `attach` 部件世界矩阵 · `T(workpieceOffset)`（默认偏置 0）；无 `attach` 时取转台链末端或根。
- `.qmch` 中的 `Link Axis` 允许带负号（`-Z`/`-Y`）；车床重复 `Register` 仅为 warning，不阻止导入；铣削拓扑要求相关链寄存器唯一。
- RTCP 仅对 `XyzAC` / `XyzBC` 有效；超行程与奇异只记 warning 不截断不中止；无解/不支持拓扑返回 `ok=false` 与非空 `error`。
- 不修改现有 `parseNcText` / `parseNcFile` 的行为与现有仿真场景；不提交 `build/`、临时文件；每个任务结束提交一次。
- 构建命令（`build` 已配置 Release/Debug 与 `CAMX_BUILD_TESTS=ON`）：`cmake --build build --config Release --target <target>`；测试：`ctest --test-dir build -C Release -R <name> --output-on-failure`。若 `build` 未配置：运行 `build_release.bat` 或 `cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_PREFIX_PATH="D:/Qt/6.8.3/msvc2022_64" -DCAMX_WITH_OCCT=ON -DCAMX_BUILD_TESTS=ON`。
- 测试文件通过编译宏 `CAMX_SOURCE_DIR` 访问真实 `library/machine`：`std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) / ...`。

## Review Focus

1. **中文路径 / 缺失 STL**：`library/machine/Composite_StarSR20/主轴.stl` 等 UTF-8 中文文件名必须用 `std::filesystem::path` 打开；缺 STL 记 warning 跳过，全部缺失才失败。→ Task 1 的 `filesystemStlPath`、Task 2 的 `missingStl` / `starSr20` 测试。
2. **畸形 qmch**：循环 Attach、多根、重复 Register、带符号 Axis、未知 Type 必须返回结构化 error/warning（车床仍成功导入），不得越界崩溃。→ Task 1 的 `validate*`、Task 2 的 `badXml` / `cycleAttach` / `starSr20`。
3. **刀轴符号与 RTCP 模态切换**：竖直加工 `ToolPose.toolAxis=(0,0,1)`；首块仅 `G43.4 A/C` 时用当前 FK 刀尖作工件坐标模态初值不跳刀；G53 按机床轴坐标；G49/G43.5 切回轴坐标。→ Task 4 往返测试、Task 6 的 `rtcpModeSwitch` / `g53Block`。
4. **奇异位形与超行程**：XYZ-AC 的 A≈0（刀轴与 C 转台轴近平行）、XYZ-BC 的 B≈0 时 C 不稳定，应沿用 `previous`/hint 并警告；超行程不截断只警告；结果不得出现 NaN。→ Task 4 的 `singularXyzAc` / `singularXyzBc` / `limitsWarning`。
5. **空/仅转轴/圆弧 NC 与不支持拓扑**：只有旋转词的块应原地转动；空程序不崩溃；圆弧终点精确；车床等 Unsupported 拓扑返回明确错误。→ Task 5/6 的 `rotaryOnlyBlock`、`arcG17`、`unsupportedTopology`、Task 7 的 `emptyPoses`。

## File Structure

新增：

- `src/Sim/Machine/machine_definition.h/.cpp` — 数据类型、AxisLink 解析、校验、拓扑预设
- `src/Sim/Machine/xml_lite.h/.cpp` — 极简 XML DOM 解析
- `src/Sim/Machine/qmch_importer.h/.cpp` — `.qmch` + STL → `MachineDefinition` + 部件显示网格
- `src/Sim/Machine/kinematics.h/.cpp` — `AxisValues`、正运动学、拓扑识别
- `src/Sim/Machine/machine_ik.h/.cpp` — RTCP 与位姿流闭式逆解
- `src/Sim/Machine/machine_nc.h/.cpp` — 机床 NC 解析
- `src/Sim/NC/nc_words.h` — 从 `nc_program.cpp` 提取的公共分词
- `src/Sim/Machine/machine_trajectory.h/.cpp` — NC/位姿流 → 采样轨迹、内置示例位姿
- `src/Gui/MachineSimulationController.h/.cpp` — QObject 控制器（加载/轨迹/播放/视口同步）
- `src/Gui/qml/MachineSimulationDialog.qml` — 机床/NC/参数对话框
- `tests/sim/test_qmch_importer.cpp`、`test_machine_kinematics.cpp`、`test_machine_nc.cpp`、`test_machine_trajectory.cpp`

修改：

- `src/Sim/Stock/stl_reader.h/.cpp` — 新增 `std::filesystem::path` 重载
- `src/Sim/NC/nc_program.cpp` — 改用 `nc_words.h`
- `src/Sim/CMakeLists.txt` — 加入 `Machine/*` 源文件
- `tests/sim/CMakeLists.txt` — 4 个新测试目标、`CAMX_SOURCE_DIR`、`/utf-8` 列表、`add_test`
- `src/Gui/GraphicsViewport.h/.cpp` — 机床部件/刀具显示 API 与渲染线程处理
- `src/Gui/CMakeLists.txt` — 加入 `MachineSimulationController`
- `src/Main/main.cpp` — 注册 `MachineSimulationController` QML 类型
- `src/Gui/qml/Ribbon.qml`、`CamxWindow.qml`、`qml.qrc` — 入口按钮、对话框、播放条适配

---

### Task 1: `MachineDefinition` + `xml_lite` + STL 路径重载

**Files:**
- Create: `src/Sim/Machine/machine_definition.h`, `src/Sim/Machine/machine_definition.cpp`
- Create: `src/Sim/Machine/xml_lite.h`, `src/Sim/Machine/xml_lite.cpp`
- Modify: `src/Sim/Stock/stl_reader.h`, `src/Sim/Stock/stl_reader.cpp`
- Modify: `src/Sim/CMakeLists.txt`（`add_library(camx_sim STATIC ...)` 中加入 `Machine/machine_definition.h`、`Machine/machine_definition.cpp`、`Machine/xml_lite.h`、`Machine/xml_lite.cpp`）
- Test: `tests/sim/test_qmch_importer.cpp`
- Modify: `tests/sim/CMakeLists.txt`

**Interfaces:**
- Produces（后续任务逐字依赖）：

```cpp
// Sim/Machine/machine_definition.h  (namespace camx::sim)
enum class MachineComponentType { Base, Linear, Rotary, Spindle, Tool, Workpiece,
                                  Attach, GangToolPost, Enclosure, Door, Other };
enum class AxisRegister { None, X, Y, Z, A, B, C };
enum class DrawStyle { Shaded, Translucent };
struct MachineColor { float r = 0.7f, g = 0.7f, b = 0.7f; };
struct AxisLink {
    char axisLetter = 0;          // 'X'/'Y'/'Z'（去符号）
    int axisSign = 1;
    Vec3 axisDir{0, 0, 1};        // 单位方向 = 基向量 * axisSign
    AxisRegister reg = AxisRegister::None;
    double minValue = -1e7, maxValue = 1e7;
    double initValue = 0.0, maxVelocity = 0.0;
    bool finiteLimits() const;    // |min| 或 |max| 不是 1e7 级哨兵值
};
struct MachineMesh { std::string relativePath; Mat4 modelMatrix; bool visible = true; TriMesh mesh; };
struct MachineComponent {
    std::string name, subsystem;
    MachineComponentType type = MachineComponentType::Other;
    int parent = -1;
    Vec3 position{0,0,0}, rotationDeg{0,0,0};
    DrawStyle draw = DrawStyle::Shaded;
    AxisLink link;
    MachineColor appearance;
    std::vector<MachineMesh> meshes;
};
struct MachineIssue { bool isError = false; std::string message; };
struct MachineValidation {
    std::vector<MachineIssue> issues;
    bool ok() const;        // 无 error
    bool hasErrors() const;
};
struct MachineDefinition {
    std::string name, machineType, sourcePath;
    std::vector<MachineComponent> components;
    int findByRegister(AxisRegister r) const;   // 未找到 -1，多个取首个
    int findWorkpieceAttach() const;            // attach 类型部件；否则转台链末端；否则根
    static MachineDefinition presetXyz();
    static MachineDefinition presetXyzC();
    static MachineDefinition presetXyzAC();
    static MachineDefinition presetXyzBC();
};
MachineValidation validateMachine(const MachineDefinition& def);
AxisRegister parseAxisRegister(const std::string& s); // "X".."C"，空/未知→None
std::string axisRegisterName(AxisRegister r);
bool isRotaryRegister(AxisRegister r);
bool parseAxisLink(const std::string& axis, const std::string& registerName,
                   AxisLink& out, std::string* error = nullptr);
MachineComponentType parseComponentType(const std::string& qmchType); // "base/linear/..."→枚举,未知→Other

// Sim/Machine/xml_lite.h  (namespace camx::sim::xml)
struct Node { std::string name; std::vector<std::pair<std::string,std::string>> attributes;
              std::vector<Node> children; std::string text; };
struct ParseResult { bool ok = false; std::string error; Node root; };
ParseResult parseXml(const std::string& text);
const std::string* attribute(const Node& node, const std::string& name); // nullptr 若没有
```

- 预设拓扑（无网格，供单测/GUI 内置演示；所有 `Link` 的 `Position` 用下列值，部件名可固定为 `"Base","X","Y","Z","A","B","C","Spindle","Tool","Workpiece"`）：
  - `presetXyz`：`Base`；`X(linear reg X axisDir +X, parent Base)` → `Y(reg Y +Y)` → `Z(reg Z +Z)` → `Spindle(spindle, parent Z, position {0,0,100})` → `Tool(tool)`；`Workpiece(attach, parent Base)`。
  - `presetXyzC`：同 XYZ，另 `C(rotary reg C axisDir +Z, parent Base)`，`Workpiece` 父改为 `C`。
  - `presetXyzAC`：同 XYZ，另 `A(rotary reg A axisDir +X, parent Base)` → `C(rotary reg C axisDir +Z, parent A)`，`Workpiece` 父 `C`。
  - `presetXyzBC`：同 XYZ，`Z` 下改挂 `B(rotary reg B axisDir +Y, parent Z)` → `Spindle(position {0,0,100}, parent B)` → `Tool`；工件侧 `C(rotary reg C axisDir +Z, parent Base)` → `Workpiece(attach, parent C)`。
- `validateMachine`：error = 无组件、根数≠1、parent 非法/成环、`parseComponentType` 得到 Unknown?（未知类型仅 warning，不算 error）、线性轴 register 非 `X/Y/Z/None`、旋转轴 register 非 `A/B/C/None`；warning = 重复 Register、无 Attach、未知类型。
- `parseAxisLink`：`axis` 必须为可选 `+/-` 后接 `X/Y/Z`；`registerName` 空或 `"Spindle"` 等非轴名 → `None`；非法 `axis` 返回 false 并填 `*error`。
- `stl_reader.h` 增加 `StlReadResult readStlFile(const std::filesystem::path& path);`（实际实现用 `std::ifstream file(path, std::ios::binary)`）；现有 `std::string` 重载改为委托 `readStlFile(std::filesystem::path(path))`，保持现有测试行为。
- `xml_lite` 支持：标签、属性（单/双引号）、自闭合、文本、`<!-- -->`、`<?xml ...?>`、实体 `&amp; &lt; &gt; &quot; &apos;`；标签不匹配/未闭合返回 `ok=false` 与非空 `error`。

- [ ] **Step 1: 写失败测试**

在 `tests/sim/test_qmch_importer.cpp` 写（`#include "tests/sim/test_runner.h"` 不可用，按现有测试方式 `#include "test_runner.h"`；`#include "Sim/Machine/machine_definition.h"`、`"Sim/Machine/xml_lite.h"`、`"Sim/Stock/stl_reader.h"`）：

```cpp
static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}
int main() {
    using namespace camx::sim;
    // xml_lite
    {
        auto r = xml::parseXml("<a x=\"1\"><b/>hello &amp; bye</a>");
        CHECK(r.ok); CHECK(r.root.name == "a");
        const std::string* x = xml::attribute(r.root, "x");
        CHECK(x && *x == "1");
        CHECK(r.root.children.size() == 1 && r.root.children[0].name == "b");
        CHECK(xml::attribute(r.root.children[0], "y") == nullptr);
        CHECK(!xml::parseXml("<a><b></a>").ok);
        CHECK(!xml::parseXml("not xml").ok);
    }
    // AxisLink 解析
    {
        AxisLink l;
        CHECK(parseAxisLink("-Z", "Z", l));
        CHECK(l.axisLetter == 'Z' && l.axisSign == -1 && l.axisDir.z == -1.0);
        CHECK(l.reg == AxisRegister::Z);
        CHECK(parseAxisLink("Y", "B", l));
        CHECK(l.axisLetter == 'Y' && l.axisSign == 1 && l.axisDir.y == 1.0);
        CHECK(l.reg == AxisRegister::B);
        CHECK(parseAxisLink("X", "Spindle", l) && l.reg == AxisRegister::None);
        CHECK(!parseAxisLink("Q", "X", l));
    }
    // 预设与校验
    {
        for (MachineDefinition d : {MachineDefinition::presetXyz(), MachineDefinition::presetXyzC(),
                                    MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()}) {
            CHECK(validateMachine(d).ok());
            CHECK(d.findWorkpieceAttach() >= 0);
        }
        MachineDefinition d = MachineDefinition::presetXyz();
        CHECK(d.findByRegister(AxisRegister::X) >= 0);
        CHECK(d.findByRegister(AxisRegister::A) < 0);
        // 重复寄存器只是 warning
        MachineComponent dup = d.components[d.findByRegister(AxisRegister::X)];
        dup.name = "X2"; dup.parent = 0; d.components.push_back(dup);
        MachineValidation v = validateMachine(d);
        CHECK(v.ok());
        bool dupWarn = false; for (auto& i : v.issues) dupWarn |= (!i.isError && !i.message.empty());
        CHECK(dupWarn);
        // 环是 error
        MachineDefinition cyc = MachineDefinition::presetXyz();
        int i0 = cyc.findByRegister(AxisRegister::X);
        cyc.components[i0].parent = cyc.findByRegister(AxisRegister::Z);
        CHECK(validateMachine(cyc).hasErrors());
    }
    // 中文文件名 STL 用 filesystem::path 重载
    {
        StlReadResult r = readStlFile(sourcePath("library/machine/Composite_StarSR20/主轴.stl"));
        CHECK(r.ok);
        CHECK(!r.mesh.triangles.empty());
    }
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `cmake --build build --config Release --target test_sim_qmch_importer`
Expected: 编译失败（头文件/符号不存在）。若目标未注册，先完成 CMake 修改再运行。

- [ ] **Step 3: 实现 Task 1 接口**

实现 `xml_lite`（递归下降扫描标签/属性/文本，跳过注释与声明，栈检查闭合）；实现 `machine_definition` 的类型映射、`parseAxisLink`、`validateMachine` 与四个预设（`presetXyzC` 等可在 `presetXyz` 基础上深拷贝后调整 `Workpiece` 的父部件）；`machine_definition.cpp` 需要 `#include "Sim/Machine/machine_definition.h"` 与 `<algorithm>/<cmath>/<filesystem>`；`Material` 无额外依赖。`stl_reader` 增加 path 重载。

- [ ] **Step 4: 注册测试并验证通过**

在 `tests/sim/CMakeLists.txt`：
```cmake
add_executable(test_sim_qmch_importer test_qmch_importer.cpp)
target_link_libraries(test_sim_qmch_importer PRIVATE camx_sim)
target_compile_definitions(test_sim_qmch_importer PRIVATE CAMX_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
```
把 `test_sim_qmch_importer` 加入 `/utf-8` foreach 列表，并加 `add_test(NAME sim.qmch_importer COMMAND test_sim_qmch_importer)`。

Run: `cmake --build build --config Release --target test_sim_qmch_importer` → 成功；`ctest --test-dir build -C Release -R sim.qmch_importer --output-on-failure` → PASS；另跑 `cmake --build build --config Release --target test_sim_stl_reader` 与 `ctest ... -R sim.stl_reader` → PASS（回归）。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/machine_definition.* src/Sim/Machine/xml_lite.* src/Sim/Stock/stl_reader.* src/Sim/CMakeLists.txt tests/sim/test_qmch_importer.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): machine definition model, xml_lite and filesystem STL path overload"
```

---

### Task 2: `.qmch` 导入器

**Files:**
- Create: `src/Sim/Machine/qmch_importer.h`, `src/Sim/Machine/qmch_importer.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入 `Machine/qmch_importer.h/.cpp`）
- Test: `tests/sim/test_qmch_importer.cpp`（追加用例）

**Interfaces:**
- Consumes: Task 1 的 `MachineDefinition`/`validateMachine`/`parseAxisLink`/`xml::parseXml`/`readStlFile(path)`。
- Produces:

```cpp
// Sim/Machine/qmch_importer.h (namespace camx::sim)
struct QmchImportResult {
    bool ok = false;
    std::string error;
    MachineDefinition definition;
    std::vector<TriMesh> componentMeshes; // 与 components 同序；无网格为空 TriMesh
    std::vector<std::string> warnings;
};
QmchImportResult importQmch(const std::filesystem::path& qmchPath);
```

导入规则（spec §6.2）：读 UTF-8 文件（用 `std::ifstream(std::filesystem::path)` + `std::filesystem::u8path` 处理路径）；解析 `<QJMachine Name MachineType>` 与 `<Component Name Type Subsystem Draw>`；`Attach` 文本 → 父部件名（找不到父名 → error）；`Position X/Y/Z`（缺省 0）；`Rotation I/J/K`（缺省 0）；`Appearance` RGB 0..255 → 0..1；`Link`：`parseAxisLink(Axis, Register, ...)` 失败 → warning 并视为 `None`（若非法 Axis 也算 error？→ 采用 warning 以保证鲁棒，但测试只覆盖合法/缺失情形）；`<STL><File>…</File><ModelMatrix>`：`File` 相对 qmch 目录（`std::filesystem::u8path`），`ModelMatrix` 列向量 `MatrixXAxis/MatrixYAxis/MatrixZAxis` 与 `MatrixOrigin` 组成 `Mat4`（列主序：`m[0..2]` = X 轴，`m[4..6]` = Y 轴，`m[8..10]` = Z 轴，`m[12..14]` = origin）；调用 `readStlFile(path)` 后把每个顶点按 `modelMatrix.transformPoint` 变换，合并进该部件 `componentMeshes[i]`。`Type` 映射（两遍处理）：第一遍 `parseComponentType`，`other` 名称含 `Enclosure`/`外壳` → `Enclosure`、名称含 `Door`/`门` → `Door`；第二遍再把父链中已有 `Enclosure`/`Door` 且 `reg==None` 的部件归为 `Door`（覆盖原 linear 类型，保留 link）。`Draw=="translucent"` → `DrawStyle::Translucent`。缺失 STL 文件：warning 跳过；若定义中存在 STL 条目但全部读取失败 → `ok=false, error` 非空。解析后调用 `validateMachine`：有 error → `ok=false`，error 取首条 error message；warning 合并进 `warnings`（去重不必）。`.qmch` 打开失败/XML 失败 → `ok=false`。

- [ ] **Step 1: 追加失败测试**

在 `test_qmch_importer.cpp` 的 `main` 中加入（辅助函数在文件顶部）：
```cpp
static std::filesystem::path writeTempFile(const std::string& name, const std::string& text) {
    auto dir = std::filesystem::temp_directory_path() / "camx_machine_test";
    std::filesystem::create_directories(dir);
    auto p = dir / name;
    std::ofstream(p, std::ios::binary) << text;
    return p;
}
```
测试用例：
```cpp
    // 真实 Hermle42
    {
        auto r = importQmch(sourcePath("library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch"));
        CHECK(r.ok); CHECK(r.error.empty());
        CHECK(r.definition.name == "Mill_5Axis_AC_Hermle42");
        CHECK(r.definition.machineType == "Mill");
        CHECK(r.definition.components.size() == 10);
        CHECK(r.componentMeshes.size() == r.definition.components.size());
        int ia = r.definition.findByRegister(AxisRegister::A);
        int ic = r.definition.findByRegister(AxisRegister::C);
        CHECK(ia >= 0 && ic >= 0);
        CHECK(r.definition.components[ia].link.axisDir.x == 1.0);
        CHECK(r.definition.components[ia].link.axisLetter == 'X');
        CHECK(r.definition.components[ia].link.finiteLimits());
        CHECK(r.definition.components[ia].link.minValue == -90.0);
        CHECK(r.definition.components[ia].link.maxValue == 90.0);
        CHECK(r.definition.components[ic].parent == ia);
        CHECK(r.definition.components[ic].link.axisDir.z == 1.0);
        int iatt = r.definition.findWorkpieceAttach();
        CHECK(r.definition.components[iatt].type == MachineComponentType::Attach);
        CHECK(r.definition.components[iatt].parent == ic);
        int ibase = 0;
        CHECK(!r.componentMeshes[ibase].triangles.empty());
        // 基座含 base + a_cover 两个 STL：三角形数 2540 + 3926
        CHECK(r.componentMeshes[ibase].triangles.size() == 2540u + 3926u);
    }
    // 真实 DMU80P（B 旋转 45° 与 Spindle -45°、门归类）
    {
        auto r = importQmch(sourcePath("library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch"));
        CHECK(r.ok);
        CHECK(r.definition.components.size() == 14);
        bool sawEnclosure = false;
        int doorN = 0;
        for (auto& c : r.definition.components) {
            if (c.type == MachineComponentType::Enclosure) sawEnclosure = true;
            if (c.type == MachineComponentType::Door) ++doorN;
            if (c.name == "B") { CHECK_NEAR(c.rotationDeg.x, 45.0, 1e-9); CHECK(c.link.reg == AxisRegister::B); }
            if (c.name == "Spindle") { CHECK_NEAR(c.rotationDeg.x, -45.0, 1e-9); }
        }
        CHECK(sawEnclosure); CHECK(doorN == 3); // Tool Changer Door / Side Door / Front Door
    }
    // Mikron 三轴
    {
        auto r = importQmch(sourcePath("library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch"));
        CHECK(r.ok);
        CHECK(r.definition.findByRegister(AxisRegister::X) >= 0);
        CHECK(r.definition.findByRegister(AxisRegister::Y) >= 0);
        CHECK(r.definition.findByRegister(AxisRegister::Z) >= 0);
    }
    // 车床：中文 STL、-Z/-Y 有符号轴、重复 Register 仅 warning
    {
        auto r = importQmch(sourcePath("library/machine/Composite_StarSR20/Composite_StarSR20.qmch"));
        CHECK(r.ok);
        CHECK(!r.warnings.empty());
        bool sawNegZ = false;
        for (auto& c : r.definition.components)
            if (c.link.reg == AxisRegister::Z && c.link.axisSign == -1) sawNegZ = true;
        CHECK(sawNegZ);
        bool hasChineseMesh = false;
        for (auto& m : r.componentMeshes) hasChineseMesh |= !m.triangles.empty();
        CHECK(hasChineseMesh);
    }
    // 错误路径
    {
        CHECK(!importQmch(sourcePath("library/machine/no_such.qmch")).ok);
        CHECK(!importQmch(writeTempFile("bad.qmch", "<QJMachine><Component"))
                   .ok);
        auto cyc = writeTempFile("cycle.qmch",
            "<QJMachine Name=\"c\" MachineType=\"Mill\">"
            "<Component Name=\"A\" Type=\"base\"><Attach>B</Attach></Component>"
            "<Component Name=\"B\" Type=\"base\"><Attach>A</Attach></Component>"
            "</QJMachine>");
        CHECK(!importQmch(cyc).ok);
        // 单个缺失 STL（且全部 STL 缺失）→ 失败
        auto miss = writeTempFile("miss.qmch",
            "<QJMachine Name=\"m\" MachineType=\"Mill\">"
            "<Component Name=\"Base\" Type=\"base\"><Attach/>"
            "<STL><File>missing.stl</File></STL></Component></QJMachine>");
        CHECK(!importQmch(miss).ok);
    }
```
（测试文件需 `#include <fstream>`。）

- [ ] **Step 2: 运行测试确认失败**

Run: `cmake --build build --config Release --target test_sim_qmch_importer`
Expected: 编译失败（`importQmch` 不存在）。

- [ ] **Step 3: 实现 `importQmch`**

按 Interfaces 中规则的顺序实现：读文件 → `xml::parseXml` → 遍历 `Component` 建立名字→下标映射 → 解析属性/子节点/STL（加载失败记 warning 并继续）→ `validateMachine` → 返回结果。注意 `MatrixXAxis` 等缺失时按单位矩阵默认值处理；`<Attach></Attach>`（空）为根。

- [ ] **Step 4: 运行测试确认通过**

Run: `cmake --build build --config Release --target test_sim_qmch_importer` → 成功；`ctest --test-dir build -C Release -R sim.qmch_importer --output-on-failure` → PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/qmch_importer.* src/Sim/CMakeLists.txt tests/sim/test_qmch_importer.cpp
git commit -m "feat(sim): qmch importer with STL loading and enclosure/door classification"
```

---

### Task 3: 正运动学与拓扑识别

**Files:**
- Create: `src/Sim/Machine/kinematics.h`, `src/Sim/Machine/kinematics.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入 `Machine/kinematics.h/.cpp`）
- Create: `tests/sim/test_machine_kinematics.cpp`
- Modify: `tests/sim/CMakeLists.txt`（新目标 `test_sim_machine_kinematics` + `CAMX_SOURCE_DIR` + `/utf-8` + `add_test(NAME sim.machine_kinematics ...)`）

**Interfaces:**
- Consumes: Task 1/2 的 `MachineDefinition`、`importQmch`。
- Produces（后续任务依赖）：

```cpp
// Sim/Machine/kinematics.h (namespace camx::sim)
enum class MachineTopology { Xyz, XyzC, XyzAC, XyzBC, Unsupported };
struct AxisValues {
    double x = 0, y = 0, z = 0, a = 0, b = 0, c = 0;
    double& operator[](AxisRegister r);
    double operator[](AxisRegister r) const;
};
AxisValues initialAxisValues(const MachineDefinition& def); // 各 Register 取其部件 InitValue
Mat4 rotationFromIJK(const Vec3& deg); // 度；R = Rz(K)*Ry(J)*Rx(I)
struct KinematicsOptions { double toolLength = 0.0; Vec3 workpieceOffset{0,0,0}; };
struct KinematicsState {
    std::vector<Mat4> componentWorld; // 与 components 同序
    Mat4 toolFrame;                   // W(spindle) 或回退
    Vec3 toolTip;                     // toolFrame*(0,0,-toolLength)
    Vec3 toolAxis;                    // +Z(toolFrame) 单位向量
    Mat4 workpieceWorld;              // W(attach)*T(offset)
    Mat4 worldToWorkpiece() const;    // workpieceWorld.inverseRigid()
};
KinematicsState evaluateKinematics(const MachineDefinition& def, const AxisValues& axes,
                                   const KinematicsOptions& opts = {});
MachineTopology classifyTopology(const MachineDefinition& def);
std::string toString(MachineTopology t); // "Xyz"/"XyzC"/"XyzAC"/"XyzBC"/"Unsupported"
```

实现要点：
- `rotationFromIJK` 用 `Quat::fromAxisAngle`（X 轴 I 度、Y 轴 J 度、Z 轴 K 度）按 `Rz*Ry*Rx` 组合（弧度换算 `kPi/180`）。
- 部件世界矩阵逐部件按 parent 依赖顺序计算（`components` 文档序可能父在子前，但用递归/记忆化按 parent 求，兼容任意顺序）：`W = W(parent) * T(position) * rotationFromIJK(rotationDeg) * axisMatrix`；`axisMatrix`：`reg==None` 时单位阵；线性轴 `T(axisDir * q)`；旋转轴 `rotation(axisDir, q*pi/180)`，其中 `q = (reg==None ? 0 : axes[reg])`。
- `toolFrame`：取类型 `Spindle` 的部件（多个取根链最深/首个）世界矩阵；无 Spindle 取类型 `Tool`；再无取最后一个组件。
- `classifyTopology`：先校验 `validateMachine(def).ok()`；`machineType=="Lathe"` → `Unsupported`（预设 `machineType="Mill"`）。按 register 所在链收集：工具侧链（根→Spindle/Tool 各部件及其祖先路径）与工件侧链（根→attach 及其祖先路径）分别收集寄存器，所有已配置寄存器合起来要求唯一、线性轴集合恰好为 `{X,Y,Z}`（线性轴可分布在任一侧，如 DMU80P 的 Y 在工件侧、Mikron 的 Z 挂在 Base）：
  - 只有 X/Y/Z → `Xyz`；
  - 工件侧单个 C（旋转轴方向≈Z，位于线性链外）→ `XyzC`；
  - 工件侧 A（轴方向≈X）且其下有 C → `XyzAC`；
  - 工具侧 B（轴方向≈Y）且工件侧 C → `XyzBC`；
  - 其余 `Unsupported`。
  （判断 axisDir 方向时允许 ±1 容差 1e-6。）

- [ ] **Step 1: 写失败测试**

创建 `tests/sim/test_machine_kinematics.cpp`：
```cpp
#include "test_runner.h"
#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/qmch_importer.h"
#include <cmath>
#include <filesystem>
static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}
int main() {
    using namespace camx::sim;
    // 旋转组合约定 R = Rz(K)*Ry(J)*Rx(I)
    {
        Vec3 v = rotationFromIJK({90, 0, 0}).transformDirection({0, 1, 0});
        CHECK_NEAR(v.x, 0.0, 1e-9); CHECK_NEAR(v.y, 0.0, 1e-9); CHECK_NEAR(v.z, 1.0, 1e-9);
        Vec3 w = rotationFromIJK({90, 0, 90}).transformDirection({0, 1, 0});
        CHECK_NEAR(w.x, 0.0, 1e-9); CHECK_NEAR(w.y, 0.0, 1e-9); CHECK_NEAR(w.z, 1.0, 1e-9);
    }
    // 预设拓扑分类
    CHECK(classifyTopology(MachineDefinition::presetXyz()) == MachineTopology::Xyz);
    CHECK(classifyTopology(MachineDefinition::presetXyzC()) == MachineTopology::XyzC);
    CHECK(classifyTopology(MachineDefinition::presetXyzAC()) == MachineTopology::XyzAC);
    CHECK(classifyTopology(MachineDefinition::presetXyzBC()) == MachineTopology::XyzBC);
    // 真实机床拓扑
    auto herme = importQmch(sourcePath("library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch"));
    auto dmu = importQmch(sourcePath("library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch"));
    auto mikron = importQmch(sourcePath("library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch"));
    auto lathe = importQmch(sourcePath("library/machine/Lathe_3Axis_M08SY/Lathe_3Axis_M08SY.qmch"));
    CHECK(herme.ok && dmu.ok && mikron.ok && lathe.ok);
    CHECK(classifyTopology(herme.definition) == MachineTopology::XyzAC);
    CHECK(classifyTopology(dmu.definition) == MachineTopology::XyzBC);
    CHECK(classifyTopology(mikron.definition) == MachineTopology::Xyz);
    CHECK(classifyTopology(lathe.definition) == MachineTopology::Unsupported);
    // Hermle 初始姿态: X=340, Y=370, Z=220, 主轴原点 (340,370,220), 刀轴 +Z
    {
        AxisValues ax = initialAxisValues(herme.definition);
        CHECK_NEAR(ax.x, 340.0, 1e-9); CHECK_NEAR(ax.y, 370.0, 1e-9); CHECK_NEAR(ax.z, 220.0, 1e-9);
        KinematicsOptions o; o.toolLength = 100.0;
        KinematicsState s = evaluateKinematics(herme.definition, ax, o);
        CHECK_NEAR(s.toolAxis.x, 0.0, 1e-9); CHECK_NEAR(s.toolAxis.y, 0.0, 1e-9); CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
        CHECK_NEAR(s.toolTip.x, 340.0, 1e-6); CHECK_NEAR(s.toolTip.y, 370.0, 1e-6); CHECK_NEAR(s.toolTip.z, 120.0, 1e-6);
        int ic = herme.definition.findByRegister(AxisRegister::C);
        Vec3 cOrigin{s.componentWorld[ic].m[12], s.componentWorld[ic].m[13], s.componentWorld[ic].m[14]};
        CHECK_NEAR(cOrigin.x, 400.0, 1e-6); CHECK_NEAR(cOrigin.y, 420.0, 1e-6); CHECK_NEAR(cOrigin.z, -150.0, 1e-6);
        KinematicsOptions off = o; off.workpieceOffset = {10, 20, 30};
        KinematicsState so = evaluateKinematics(herme.definition, ax, off);
        Vec3 wp = so.worldToWorkpiece().transformPoint(so.toolTip);
        CHECK_NEAR(wp.x, 340.0 - 400.0 - 10.0, 1e-6);
        CHECK_NEAR(wp.y, 370.0 - 420.0 - 20.0, 1e-6);
        CHECK_NEAR(wp.z, 120.0 + 150.0 - 30.0, 1e-6);
    }
    // DMU 初始: 刀轴仍竖直 +Z（B 的 +45 与 Spindle -45 抵消），刀尖高度约 597.3
    {
        AxisValues ax = initialAxisValues(dmu.definition);
        KinematicsOptions o; o.toolLength = 100.0;
        KinematicsState s = evaluateKinematics(dmu.definition, ax, o);
        CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
        CHECK_NEAR(s.toolTip.x, 0.0, 1e-6);
        CHECK_NEAR(s.toolTip.z, 497.3, 0.5); // 主轴原点约 z=597.3，减刀长 100
    }
    // 旋转轴改变部件矩阵（Hermle A=90 时 C 转台位置/朝向变化、刀轴不变）
    {
        AxisValues ax = initialAxisValues(herme.definition);
        int ic = herme.definition.findByRegister(AxisRegister::C);
        KinematicsOptions o;
        Vec3 before{evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[12],
                    evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[13],
                    evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[14]};
        ax.a = 90.0;
        KinematicsState s = evaluateKinematics(herme.definition, ax, o);
        Vec3 after{s.componentWorld[ic].m[12], s.componentWorld[ic].m[13], s.componentWorld[ic].m[14]};
        CHECK((after - before).length() > 1.0);
        CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
    }
    return camx::test::reportAndExit();
}
```

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_machine_kinematics`
Expected: 编译失败。先加入 CMake 目标（同 Task 1 写法，`CAMX_SOURCE_DIR`），再运行。

- [ ] **Step 3: 实现 `kinematics.h/.cpp`**

按 Interfaces 与实现要点实现。旋转矩阵可直接用 `Quat::fromAxisAngle(...).toMat4()` 乘；世界矩阵乘法注意 `Mat4::operator*` 语义为 `this * o`（列主序 `v' = M*v`，先应用右矩阵）。

- [ ] **Step 4: 运行测试通过**

Run: `cmake --build build --config Release --target test_sim_machine_kinematics` → 成功；`ctest --test-dir build -C Release -R sim.machine_kinematics --output-on-failure` → PASS。若 DMU 初始高度或 Hermle C 原点与数据约定有细微偏差，按 spec §3「从数据核对出的约定」核对 STL/链后修正实现（不要改约定）。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/kinematics.* src/Sim/CMakeLists.txt tests/sim/test_machine_kinematics.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): machine forward kinematics and topology classification"
```

---

### Task 4: 逆运动学 / RTCP 闭式求解

**Files:**
- Create: `src/Sim/Machine/machine_ik.h`, `src/Sim/Machine/machine_ik.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入 `Machine/machine_ik.h/.cpp`）
- Test: `tests/sim/test_machine_kinematics.cpp`（追加 IK 用例）

**Interfaces:**
- Consumes: Task 3 的 `AxisValues`、`evaluateKinematics`、`classifyTopology`、`initialAxisValues`。
- Produces:

```cpp
// Sim/Machine/machine_ik.h (namespace camx::sim)
struct WorkpiecePose {
    Vec3 tip;                          // 工件坐标刀尖
    Vec3 toolAxis{0, 0, 1};            // 工件坐标单位刀轴(从刀尖指向刀柄,同 ToolPose)
    bool hasHint = false;
    AxisValues rotationHint;           // 可选:显式转轴提示(如 C)
};
struct SolveOptions {
    double toolLength = 0.0;
    Vec3 workpieceOffset{0, 0, 0};
    AxisValues previous;               // 分支选择/奇异保持
    bool checkLimits = true;
};
struct SolveResult {
    bool ok = false;
    std::string error;
    std::vector<std::string> warnings;
    AxisValues axes;
};
SolveResult solveRtcpBlock(const MachineDefinition& def, const AxisValues& commandedRotary,
                           const Vec3& targetTipWp, const SolveOptions& opts);
SolveResult solveWorkpiecePose(const MachineDefinition& def, const WorkpiecePose& pose,
                               const SolveOptions& opts);
```

实现要点：
- 通用：`classifyTopology == Unsupported` → `!ok, error="不支持的机床拓扑"`。所有输出轴值必须是有限数（拒绝 NaN）。
- 线性轴求解（两种入口共用，注意线性轴可能在刀具链，也可能在工件链——DMU80P 的 Y 轴就挂在工件侧转台链上，因此不能简单用 `targetTip - baseTip` 投影）：定义残差 `F(axes) = workpieceWorld(axes) * targetTipWp - toolTip(axes)`（两者均取世界坐标，直接调用 `evaluateKinematics`）。在旋转轴已定的情况下 F 对三个线性轴仿射：取全部线性轴为 0 得 `F0`；对每个配置的线性寄存器分别单独置 1（其余线性轴 0）得 `d_r = F(e_r) - F0`；解 3×3 线性方程 `Σ q_r d_r = -F0` 得三个线性轴值（数值差分对纯平移精确；若某线性寄存器未配置则相应 q 保持 0）。
- 限位检查：对结果中每个已配置旋转/线性轴检查其部件 `link.finiteLimits()` 与 min/max；超程向 `warnings` 追加一条含轴名（用 `axisRegisterName`）与数值的字符串；不截断，`ok` 仍为 true。
- `solveRtcpBlock`：仅 `XyzAC` / `XyzBC` 支持（其余 `!ok, error="拓扑不支持 RTCP: <toString>"`）；把 `commandedRotary` 中存在的旋转寄存器写入结果；再解线性轴。
- `solveWorkpiecePose`：
  - `Xyz` / `XyzC`：要求 `pose.toolAxis` 与 `(0,0,1)` 点积 ≥ 1-1e-9，否则 `!ok, error="该拓扑无法实现倾斜刀轴"`；`XyzC` 时 `axes.c = pose.hasHint ? pose.rotationHint.c : opts.previous.c`，`Xyz` 无旋转轴；解线性轴。
  - `XyzAC`：求 A（绕 X）与 C（绕 Z）满足 `R_wp(A,C) · pose.toolAxis = a_tool_machine`，其中 `a_tool_machine` = 零旋转轴时 `evaluateKinematics` 的 `toolAxis`（对标准机床为 (0,0,1)）。按标准约定 `W_wp = T_A·R_x(A)·T_C·R_z(C)·T_offset` 直接解分量方程（`R_x(A)·R_z(C)·toolAxis_wp = a_tool_machine`）；候选解需验证 FK 后 `toolAxis_wp` 误差 < 1e-7；有多个候选时选「满足限位 + 与 `previous.a/c` 角度差平方和最小」；当 A≈0（刀轴与 C 转台轴近平行，C 无法由刀轴确定）时用 `pose.hint` 或 `previous` 的 C 并追加奇异 warning（含 "奇异" 与轴名）。解完旋转轴后同法解线性轴。
  - `XyzBC`：刀轴在机床中的方向由 B（绕 Y）决定：`a_tool_machine(B) = R_B(B) * a_tool_base`（用零轴 FK 得到基准）；再经 C 转台逆旋到工件坐标：`pose.toolAxis = R_wp(C)^T * a_tool_machine(B)`。解 B、C（同样多解选满足限位且接近 previous 的分支；刀轴近竖直 B≈0 时 C 用 hint/previous 并加奇异 warning）；随后解线性轴。
  - 所有候选解统一用 `evaluateKinematics` 正向验证 `tipWp`（误差 < 1e-5 mm）与 `toolAxisWp`（误差 < 1e-7）；找不到有效解 → `!ok, error="逆解失败：目标位姿不可达"`。
- 线性轴求解后同样做限位检查。

- [ ] **Step 1: 追加失败测试**

在 `test_machine_kinematics.cpp` 追加（`#include "Sim/Machine/machine_ik.h"`，并定义辅助）：
```cpp
static Vec3 toWpTip(const MachineDefinition& def, const AxisValues& ax, const KinematicsOptions& o, const Vec3& worldTip) {
    return evaluateKinematics(def, ax, o).worldToWorkpiece().transformPoint(worldTip);
}
static Vec3 toWpAxis(const MachineDefinition& def, const AxisValues& ax, const KinematicsOptions& o, const Vec3& worldAxis) {
    return evaluateKinematics(def, ax, o).worldToWorkpiece().transformDirection(worldAxis);
}
```
测试块：
```cpp
    // 各拓扑位姿往返：FK → 工件坐标位姿 → IK → FK 一致
    {
        const MachineDefinition defs[4] = {MachineDefinition::presetXyz(), MachineDefinition::presetXyzC(),
                                           MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()};
        const AxisValues cases[3][4] = {
            { {10,20,30,0,0,0}, {5,15,25,0,0,35}, {10,20,30,15,0,40}, {10,20,30,0,20,40} },
            { {0,0,0,0,0,0},    {0,0,0,0,0,-90},   {0,0,0,30,0,10},   {0,0,0,0,30,0} },
            { {-50,40,10,0,0,0},{20,-30,-10,0,0,170},{15,-25,35,10,0,-60},{15,-25,35,0,15,-60}}
        };
        for (int di = 0; di < 4; ++di) {
            KinematicsOptions o; o.toolLength = 50.0; o.workpieceOffset = {5, -2, 10};
            for (int ci = 0; ci < 3; ++ci) {
                const AxisValues& ax = cases[ci][di];
                KinematicsState s = evaluateKinematics(defs[di], ax, o);
                WorkpiecePose p;
                p.tip = toWpTip(defs[di], ax, o, s.toolTip);
                p.toolAxis = toWpAxis(defs[di], ax, o, s.toolAxis).normalized();
                p.hasHint = true; p.rotationHint = ax;
                SolveOptions so; so.toolLength = o.toolLength; so.workpieceOffset = o.workpieceOffset;
                so.previous = ax;
                SolveResult r = solveWorkpiecePose(defs[di], p, so);
                CHECK(r.ok);
                if (!r.ok) continue;
                KinematicsState s2 = evaluateKinematics(defs[di], r.axes, o);
                Vec3 tip2 = toWpTip(defs[di], r.axes, o, s2.toolTip);
                Vec3 axis2 = toWpAxis(defs[di], r.axes, o, s2.toolAxis).normalized();
                CHECK_NEAR((tip2 - p.tip).length(), 0.0, 1e-5);
                CHECK_NEAR((axis2 - p.toolAxis).length(), 0.0, 1e-7);
            }
        }
    }
    // RTCP：Hermle(XYZ-AC) 与 DMU(XYZ-BC)
    {
        SolveOptions o; o.toolLength = 100.0;
        AxisValues rot; rot.a = 20; rot.c = 30;
        Vec3 target{10, 20, 30};
        auto r = solveRtcpBlock(herme.definition, rot, target, o);
        CHECK(r.ok); CHECK_NEAR(r.axes.a, 20.0, 1e-9); CHECK_NEAR(r.axes.c, 30.0, 1e-9);
        KinematicsState s = evaluateKinematics(herme.definition, r.axes, o);
        Vec3 tipWp = s.worldToWorkpiece().transformPoint(s.toolTip);
        CHECK_NEAR((tipWp - target).length(), 0.0, 1e-5);
        AxisValues rot2; rot2.b = 15; rot2.c = 20;
        auto r2 = solveRtcpBlock(dmu.definition, rot2, {5, -5, 20}, o);
        CHECK(r2.ok);
        KinematicsState s2 = evaluateKinematics(dmu.definition, r2.axes, o);
        Vec3 tip2 = s2.worldToWorkpiece().transformPoint(s2.toolTip);
        CHECK_NEAR((tip2 - Vec3{5, -5, 20}).length(), 0.0, 1e-5);
        // 不支持 RTCP 的拓扑
        CHECK(!solveRtcpBlock(MachineDefinition::presetXyz(), {}, {0,0,0}, o).ok);
        CHECK(!solveRtcpBlock(MachineDefinition::presetXyzC(), {}, {0,0,0}, o).ok);
    }
    // 奇异与限位警告 + 倾斜刀轴拒绝
    {
        // XYZ-AC 的 A=0 奇异（刀轴与 C 轴平行，C 不可由刀轴确定）：给 previous C=35，应保留并给 warning
        MachineDefinition d = MachineDefinition::presetXyzAC();
        KinematicsOptions ko; ko.toolLength = 50.0;
        AxisValues ax; ax.a = 0; ax.c = 35;
        KinematicsState s = evaluateKinematics(d, ax, ko);
        WorkpiecePose p; p.tip = s.worldToWorkpiece().transformPoint(s.toolTip);
        p.toolAxis = s.worldToWorkpiece().transformDirection(s.toolAxis).normalized();
        SolveOptions so; so.toolLength = 50.0; so.previous = ax;
        auto r = solveWorkpiecePose(d, p, so);
        CHECK(r.ok);
        CHECK_NEAR(r.axes.c, 35.0, 1e-6);
        bool warn = false; for (auto& w : r.warnings) warn |= w.find("奇异") != std::string::npos;
        CHECK(warn);
        CHECK(std::isfinite(r.axes.a) && std::isfinite(r.axes.c) && std::isfinite(r.axes.x));
        // XYZ-BC B=0 奇异：C 用 previous=25
        MachineDefinition db = MachineDefinition::presetXyzBC();
        AxisValues axb; axb.b = 0; axb.c = 25;
        KinematicsState sb = evaluateKinematics(db, axb, ko);
        WorkpiecePose pb; pb.tip = sb.worldToWorkpiece().transformPoint(sb.toolTip);
        pb.toolAxis = sb.worldToWorkpiece().transformDirection(sb.toolAxis).normalized();
        SolveOptions sob; sob.toolLength = 50.0; sob.previous = axb;
        auto rb = solveWorkpiecePose(db, pb, sob);
        CHECK(rb.ok); CHECK_NEAR(rb.axes.c, 25.0, 1e-6);
        bool warnB = false; for (auto& w : rb.warnings) warnB |= w.find("奇异") != std::string::npos;
        CHECK(warnB);
        // 限位超程 warning：把 A 限位收紧到 ±20，期望 A≈30 时仍有 ok + warning "A"
        MachineDefinition dl = MachineDefinition::presetXyzAC();
        dl.components[dl.findByRegister(AxisRegister::A)].link.minValue = -20;
        dl.components[dl.findByRegister(AxisRegister::A)].link.maxValue = 20;
        AxisValues axl; axl.a = 30; axl.c = 10;
        KinematicsState sl = evaluateKinematics(dl, axl, ko);
        WorkpiecePose pl; pl.tip = sl.worldToWorkpiece().transformPoint(sl.toolTip);
        pl.toolAxis = sl.worldToWorkpiece().transformDirection(sl.toolAxis).normalized();
        SolveOptions sol; sol.toolLength = 50.0; sol.previous = axl; sol.checkLimits = true;
        auto rl = solveWorkpiecePose(dl, pl, sol);
        CHECK(rl.ok);
        bool warnL = false; for (auto& w : rl.warnings) warnL |= w.find("A") != std::string::npos;
        CHECK(warnL);
        // 倾斜刀轴在 XYZ / XYZ-C 上拒绝
        WorkpiecePose tilted; tilted.tip = {0,0,10}; tilted.toolAxis = Vec3{0.2,0,0.98}.normalized();
        CHECK(!solveWorkpiecePose(MachineDefinition::presetXyz(), tilted, {}).ok);
        CHECK(!solveWorkpiecePose(MachineDefinition::presetXyzC(), tilted, {}).ok);
    }
```

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_machine_kinematics`
Expected: 编译失败（`solveRtcpBlock` / `solveWorkpiecePose` 未定义）。

- [ ] **Step 3: 实现 `machine_ik.cpp`**

按实现要点实现。建议结构：`solveLinearAxes(def, axesWithRotaries, targetTipWp, opts, out, warnings)` 用残差 `F` 的仿射差分求解（供两个入口复用）；`solveAcAngles` / `solveBcAngles` 返回候选列表（`std::vector<std::pair<double,double>>`），候选验证用 `evaluateKinematics`。注意 `AxisValues` 与部件寄存器一一映射：先查各轴部件下标，再写入对应字段。

- [ ] **Step 4: 运行测试通过**

Run: `cmake --build build --config Release --target test_sim_machine_kinematics` → 成功；`ctest --test-dir build -C Release -R sim.machine_kinematics --output-on-failure` → PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/machine_ik.* src/Sim/CMakeLists.txt tests/sim/test_machine_kinematics.cpp
git commit -m "feat(sim): closed-form inverse kinematics and RTCP solving"
```

---

### Task 5: 机床 NC 解析（`machine_nc`）+ 公共分词提取

**Files:**
- Create: `src/Sim/NC/nc_words.h`（从 `nc_program.cpp` 的匿名命名空间提取 `Word`、`tokenize`）
- Modify: `src/Sim/NC/nc_program.cpp`（改为 `#include "Sim/NC/nc_words.h"`，使用 `nc::Word`/`nc::tokenize`，不改变任何现有行为）
- Create: `src/Sim/Machine/machine_nc.h`, `src/Sim/Machine/machine_nc.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入 `Machine/machine_nc.h/.cpp`）
- Test: `tests/sim/test_machine_nc.cpp`
- Modify: `tests/sim/CMakeLists.txt`（新目标 `test_sim_machine_nc` + `/utf-8` + `add_test(NAME sim.machine_nc ...)`）

**Interfaces:**
- Consumes: `nc_words.h`。
- Produces：

```cpp
// Sim/NC/nc_words.h (namespace camx::sim::nc)
struct Word { char letter = 0; double value = 0.0; bool hasValue = false; };
std::vector<Word> tokenizeLine(const std::string& line); // 现有 tokenize 逻辑原样

// Sim/Machine/machine_nc.h (namespace camx::sim)
enum class MachineMoveKind { Rapid, Linear, Arc };
enum class MachinePlane { XY, XZ, YZ };
struct MachineNcBlock {
    MachineMoveKind kind = MachineMoveKind::Rapid;
    MachinePlane plane = MachinePlane::XY;
    std::uint32_t line = 0;
    bool hasWord[6] = {false,false,false,false,false,false}; // X,Y,Z,A,B,C 顺序
    double word[6] = {0,0,0,0,0,0};  // 原始数值(已按 inch 缩放 X/Y/Z; 角度不缩放)
    bool hasI = false, hasJ = false, hasK = false;
    double i = 0, j = 0, k = 0;
    bool clockwise = false;     // G2=true, G3=false（仅 Arc 有效）
    bool incremental = false;   // G91
    bool rtcp = false;          // G43.4 生效中(本块)
    bool machineCoords = false; // 本块带 G53
    int workOffset = 0;         // 最近的 G54..G59 -> 54..59; 0=无
    int tool = 1;
    double feed = 0.0;
};
struct MachineNcProgram {
    bool ok = false;
    std::string error;
    std::vector<MachineNcBlock> blocks;
    std::uint32_t skipped = 0, unsupported = 0;
};
MachineNcProgram parseMachineNcText(const std::string& text, std::size_t maxLines = 0);
MachineNcProgram parseMachineNcFile(const std::string& path, std::size_t maxLines = 0);
```

解析行为：
- 复用 `nc_words.h` 分词（支持括号注释、`;`/`%` 行注释、小数点与正负号）。
- G 码（非整数 G43.4 用 `std::fabs(g-43.4)<1e-6`）：`G0/G1/G2/G3` 设置模态运动（`-1` 未定）；`G17/G18/G19` 平面；`G20/G21` 单位；`G43.4` → 模态 `rtcp=true`；`G43.5` 或 `G49` → 模态 `rtcp=false`；`G53` → 本块 `machineCoords=true`；`G54..G59` → 模态 `workOffset`；`G90/G91` → 模态 `incremental`。
- 轴词 X,Y,Z,A,B,C（仅 `hasValue`）与 I,J,K 记录；行有至少一个轴词（X/Y/Z/A/B/C）时：
  - `machineCoords` 为真：直接生成 `kind=Rapid`? 使用当前模态运动（无则 Rapid）；按 `MachineMoveKind` 当前模态。行内 G53 常配 G0；若模态未定用 Rapid。
  - 若 `modalMotion < 0` 且非 machineCoords：`skipped++` 不生成块；
  - 平面/圆弧：`G2/G3` 若 `plane != XY` 或 I、J 两者都缺省（缺省的单个坐标按 0；起终点坐标由轨迹推导）→ `unsupported++` 不生成块（对机器仿真首期）；否则生成 `Arc` 块（`i/j` 已缩放，缺省字段为 0）。
  - 直线/快速：生成块；仅旋转词也生成（`hasWord[A/B/C]`，X/Y/Z 均 false）。
  - 空行/只有 G 或 F/S/T/M 的行不生成块，若整行无法识别且无注释计入 `skipped`? → 为简单与测试稳定：无任何轴词的行（包括纯 G 行）不生成块、不增加 `skipped`；只有「有轴词但运动模态未定且非 G53」计入 `skipped`。
- `T` 记录模态 `pendingTool`，`M06` 生效到 `activeTool`（同现有 nc_program）；`F` 记录模态 `feed`。
- 文件打开失败 → `ok=false, error` 非空；文本解析成功 `ok=true`。

- [ ] **Step 1: 写失败测试**

`tests/sim/test_machine_nc.cpp`：
```cpp
#include "test_runner.h"
#include "Sim/Machine/machine_nc.h"
int main() {
    using namespace camx::sim;
    // 基本块 + 模态 + G43.4/G49 + 行号
    {
        auto p = parseMachineNcText(
            "(comment)\n"
            "G90 G21\n"
            "G0 X10 Y20 Z5\n"
            "G1 Z-1 F100\n"
            "G43.4\n"
            "A90 C45\n"
            "G1 X15 Y25 Z-2 A60 C90\n"
            "G49\n"
            "X100 Y200 Z300\n");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 5);
        if (p.blocks.size() == 5) {
            CHECK(p.blocks[0].kind == MachineMoveKind::Rapid && p.blocks[0].line == 3);
            CHECK(p.blocks[0].hasWord[0] && p.blocks[0].hasWord[1] && p.blocks[0].hasWord[2]);
            CHECK(p.blocks[0].word[0] == 10.0 && p.blocks[0].word[1] == 20.0 && p.blocks[0].word[2] == 5.0);
            CHECK(!p.blocks[0].rtcp && !p.blocks[0].incremental);
            CHECK(p.blocks[1].kind == MachineMoveKind::Linear && p.blocks[1].line == 4);
            CHECK(p.blocks[1].hasWord[2] && !p.blocks[1].hasWord[0] && p.blocks[1].feed == 100.0);
            CHECK(p.blocks[2].rtcp && p.blocks[2].hasWord[3] && p.blocks[2].hasWord[5]);
            CHECK(p.blocks[2].word[3] == 90.0 && p.blocks[2].word[5] == 45.0);
            CHECK(p.blocks[3].rtcp && p.blocks[3].word[0] == 15.0 && p.blocks[3].word[4] == 60.0);
            CHECK(!p.blocks[4].rtcp && p.blocks[4].word[0] == 100.0 && p.blocks[4].word[5] == 0.0);
            CHECK(p.blocks[4].line == 9);
        }
    }
    // G91 增量标志、G20 英寸缩放、G53、G54..G59、G17 圆弧、G18 圆弧不支持
    {
        auto p = parseMachineNcText(
            "G90 G21 G1 X1\n"
            "G91 Z-2\n"
            "G20 G1 X1\n"
            "G53 G0 X0 Y0 Z500\n"
            "G54 G1 X10\n"
            "G2 X10 Y0 I-5 J0\n"
            "G18 G2 X10 Z0 I0 K5\n");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 5); // 前 5 行；G18 圆弧计入 unsupported
        if (p.blocks.size() == 5) {
            CHECK(!p.blocks[1].incremental); // 第一块 G90
            CHECK(p.blocks[1].incremental);
            CHECK(p.blocks[2].incremental && p.blocks[2].word[0] == 25.4);
            CHECK(p.blocks[3].machineCoords && p.blocks[3].kind == MachineMoveKind::Rapid);
            CHECK(p.blocks[3].word[2] == 500.0);
            CHECK(p.blocks[4].workOffset == 54 && p.blocks[4].word[0] == 10.0);
        }
        CHECK(p.unsupported == 1);
        auto q = parseMachineNcText("G90 G17 G2 X10 Y0 I-5 J0\n");
        CHECK(q.blocks.size() == 1);
        CHECK(q.blocks[0].kind == MachineMoveKind::Arc && q.blocks[0].hasI && q.blocks[0].hasJ);
        CHECK(q.blocks[0].i == -5.0 && q.blocks[0].j == 0.0);
    }
    // 仅旋转词在有模态运动时生成块
    {
        auto p = parseMachineNcText("G1\nA90\n");
        CHECK(p.blocks.size() == 1 && p.blocks[0].hasWord[3] && !p.blocks[0].hasWord[0]);
        CHECK(p.blocks[0].word[3] == 90.0);
    }
    // 文件错误
    {
        CHECK(!parseMachineNcFile("no_such_nc_file.nc").ok);
    }
    return camx::test::reportAndExit();
}
```
注意 `G90 G21 G1 X1` 有 X 词 → 块 0；`G1\nA90` 第一行无轴词不生成块，第二行模态 G1 生效生成块。

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_machine_nc`
Expected: 编译失败。先加入 CMake 目标（`/utf-8`、`add_test(NAME sim.machine_nc ...)`）。

- [ ] **Step 3: 实现 `nc_words.h` + `machine_nc.cpp`**

先把 `nc_program.cpp` 中的 `Word`/`tokenize` 原样移到 `Sim/NC/nc_words.h`（`inline` 函数，命名空间 `camx::sim::nc`），`nc_program.cpp` 改调用之。然后实现 `parseMachineNcText/File`：逐行用 `tokenizeLine`，先扫描 G 码更新本行标志与模态（注意同一行 G43.4 模态变化对**本块**生效；`G53` 只对本块生效），再收集轴词；生成块时 `rtcp` 取当前模态、`incremental`/`plane`/`workOffset` 取当前模态，`machineCoords` 取本行 G53；inch 缩放只乘 X/Y/Z/I/J/K；`word` 存原始值。

- [ ] **Step 4: 运行测试通过（含旧 parser 回归）**

Run: `cmake --build build --config Release --target test_sim_machine_nc test_sim_nc_parser`
Run: `ctest --test-dir build -C Release -R "sim.machine_nc|sim.nc_parser" --output-on-failure`
Expected: 均 PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/NC/nc_words.h src/Sim/NC/nc_program.cpp src/Sim/Machine/machine_nc.* src/Sim/CMakeLists.txt tests/sim/test_machine_nc.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): machine NC parser with rotary words and RTCP modes"
```

---

### Task 6: 轨迹构建（NC 模式：轴坐标 / RTCP / 模态切换 / 圆弧）

**Files:**
- Create: `src/Sim/Machine/machine_trajectory.h`, `src/Sim/Machine/machine_trajectory.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加入 `Machine/machine_trajectory.h/.cpp`）
- Create: `tests/sim/test_machine_trajectory.cpp`
- Modify: `tests/sim/CMakeLists.txt`（新目标 `test_sim_machine_trajectory` + `CAMX_SOURCE_DIR` + `/utf-8` + `add_test(NAME sim.machine_trajectory ...)`）

**Interfaces:**
- Consumes: `MachineNcProgram`、`MachineDefinition`、`AxisValues`、`evaluateKinematics`、`solveRtcpBlock`、`classifyTopology`、`flattenArc`。
- Produces:

```cpp
// Sim/Machine/machine_trajectory.h (namespace camx::sim)
struct MachineTrajectoryOptions {
    double maxLinearStepMm = 2.0;
    double maxAngularStepDeg = 1.0;
    ArcFlattenOptions arc;          // 来自 Sim/NC/nc_program.h
    double toolLength = 0.0;
    Vec3 workpieceOffset{0, 0, 0};
    bool checkLimits = true;
};
struct MachineTrajectorySample {
    AxisValues axes;
    std::uint32_t sourceBlock = 0;   // 1-based 块序号(0=初始样本)
    double segmentProgress = 0.0;    // 块内 1.0 表示块终点
};
struct MachineTrajectory {
    bool ok = false;
    std::string error;
    MachineTopology topology = MachineTopology::Unsupported;
    std::vector<MachineTrajectorySample> samples;
    std::vector<std::string> warnings;
};
MachineTrajectory buildTrajectoryFromNc(const MachineDefinition& def,
                                        const MachineNcProgram& program,
                                        const MachineTrajectoryOptions& opts);
```

实现要点：
- 入口校验：`def` 拓扑 `Unsupported` → `!ok, error="不支持的机床拓扑（首期仅支持铣削）"`；`!program.ok` 透传 error；空 `blocks` → `ok=true, samples` 含 1 个初始样本（`initialAxisValues(def)`），warnings 可空。
- 模态状态：`AxisValues axes = initialAxisValues(def)`；`AxisValues rotaryModal = axes`（转轴模态）；`Vec3 tipModalWp`（RTCP 工件坐标刀尖模态）；bool `inRtcp=false`；`Vec3 tipModalAxes` 不需要（轴坐标模态即 `axes`）。
- 每个块去重（默认同一块取当前模式：`block.machineCoords` 或 `!block.rtcp` 为轴坐标模式，`block.rtcp && !block.machineCoords` 为 RTCP 模式）：
  - 轴坐标模式：目标轴值 `next = axes`（模态）；对 `hasWord[i]` 的 X/Y/Z/A/B/C，`v = block.word[i]`，若 `block.incremental` 且该轴有寄存器/模态（增量基准：`axes` 当前对应寄存器的值）则 `next = cur + v`，否则 `next = v`；未出现的轴保持 `axes`。若块中某轴词未在机床配置（`findByRegister` 不存在）→ warning 一次（去重可选）；忽略。圆弧（G17）在轴坐标模式下：将 X/Y/Z 中出现的终点与 `axes` 当前线性轴、圆心 = 起点 + I/J 构造 `NcMove` 调 `flattenArc`，对折线点逐段线性插值；转轴随进度线性插值。若本块为 RTCP 开启/关闭切换（由 parser 已置块级 `rtcp`，比较上一块模式）：进入 RTCP 时，用当前 `axes` 做 FK 得物理刀尖 → `tipModalWp = workpieceToWorld^-1 * toolTip`（用 `evaluateKinematics(def, axes, {opts.toolLength, opts.workpieceOffset})` 求 `worldToWorkpiece().transformPoint(toolTip)`）；`rotaryModal = axes`（取当前旋转轴值）。切回轴坐标时无需额外动作（`axes` 已是当前值）。注意：`G43.4` 本身行可能不生成块（纯 G 行），切换在下一带轴词块发生，但影响的是同一含义：当 `block.rtcp` 为真而上一模式为轴坐标时执行初始化。`G49` 纯 G 行不生成块，下一块 `rtcp=false`。测试程序保证块级切换即可满足。
  - RTCP 模式：`rotaryModal` 按 `hasWord[A/B/C]` 更新（增量同理，基于 `rotaryModal`）；`tipModalWp` 中 X/Y/Z 词按 `hasWord[0/1/2]` 更新（增量加当前 `tipModalWp`）；该块运动终点 = (`tipModalWp`, `rotaryModal`)。起点 = 上一模态（RTCP 模式内上一块的终点；刚进入时为当前 `axes` 的姿态）。采样：若 `Arc` 则用 `NcMove` 在 G17 工件坐标平面离散 `flattenArc` 得折线点；否则 2 点直线。对每一小段：`steps = max(ceil(|Δtip|/maxLinearStepMm), ceil(max|Δrot|/maxAngularStepDeg), 1)`；对 k=1..steps：`t=k/steps`；插值 tip（折线段内线性 + 沿总折线也可先按每段处理，直接逐小段线性）、转轴（线性）；调用 `solveRtcpBlock(def, interpRotary, interpTip, solveOpts)`；失败 → 整体 `!ok`，error 含块行号/序号；成功追加样本 `{axes=solved, sourceBlock=bi+1, segmentProgress=(segIdx+frac)/segCount}`，warnings 合并（去重可选）。块结束把 `axes = solved`。
  - 轴坐标模式采样：运动量为轴值差（对圆弧用离散折线逐段）；`steps = max(ceil(maxLinearDelta/maxLinearStepMm), ceil(maxRotaryDelta/maxAngularStepDeg), 1)`（线性量按 |Δ| 最大分量或欧氏长度？为确定性定义：线性轴取 `sqrt(Δx²+Δy²+Δz²)`，旋转轴取 `max(|Δa|,|Δb|,|Δc|)`）；对 k=1..steps 生成 `cur + Δ*(k/steps)` 样本；块结束 `axes = next`。仅旋转词块也有样本；若块无任何实际变化（全零）仍可追加 1 个样本或跳过（定义：`steps>=1` 追加 1 个，`segmentProgress=1`，不重复也行；测试不覆盖零位移块）。
- `samples[0]` = 初始样本 `{initialAxisValues(def), 0, 0.0}` 始终存在。
- `warnings` 汇总求解器的超行程/奇异 warning，前缀可加块号（测试只检查子串）。轴坐标模式每块终点同样调用限位检查（`opts.checkLimits`），超程追加含轴名的 warning，不截断。若 `program.skipped`/`program.unsupported` 非零，追加一条汇总 warning。
- G17 圆弧 I/J 可缺省（缺省按 0），`hasI || hasJ` 即视为圆弧；两者都缺省由解析器计入 unsupported。
- 注意：`NcMove` 的 `start/end/arcCenter` 对轴坐标模式圆弧：线性轴值在轴坐标系下即机床轴坐标，把 X/Y/Z 当前轴值作为 3D 起点终点，圆心 = (start.x + i, start.y + j, start.z)。

- [ ] **Step 1: 写失败测试**

`tests/sim/test_machine_trajectory.cpp`：
```cpp
#include "test_runner.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/Machine/qmch_importer.h"
#include "Sim/Machine/kinematics.h"
#include <filesystem>
int main() {
    using namespace camx::sim;
    // 三轴：样本数确定性 + 端点
    {
        auto nc = parseMachineNcText("G90 G21\nG0 X0 Y0 Z10\nG1 X10 Y0 Z10\nG1 X10 Y10 Z10\n");
        MachineTrajectoryOptions o; o.maxLinearStepMm = 5.0;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), nc, o);
        CHECK(tr.ok);
        CHECK(tr.topology == MachineTopology::Xyz);
        // 初始 (0,0,0) + 每段 10mm/5mm=2 步 → 1+6=7
        CHECK(tr.samples.size() == 7);
        if (tr.samples.size() == 7) {
            CHECK_NEAR(tr.samples[0].axes.z, 0.0, 1e-9);
            CHECK_NEAR(tr.samples[1].axes.z, 5.0, 1e-9);
            CHECK_NEAR(tr.samples[2].axes.z, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[4].axes.x, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.x, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.y, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.z, 10.0, 1e-9);
            CHECK(tr.samples[6].sourceBlock == 3);
            CHECK_NEAR(tr.samples[6].segmentProgress, 1.0, 1e-12);
        }
    }
    // XYZ-C：轴坐标模式直接映射 C；倾斜不支持由 IK 路径覆盖
    {
        auto nc = parseMachineNcText("G90 G1 X10 Y0 Z0 C90\n");
        MachineTrajectoryOptions o;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyzC(), nc, o);
        CHECK(tr.ok);
        CHECK_NEAR(tr.samples.back().axes.x, 10.0, 1e-9);
        CHECK_NEAR(tr.samples.back().axes.c, 90.0, 1e-9);
    }
    // XYZ-AC RTCP 五轴联动：首块 G43.4 A/C 不跳刀；刀尖在工件坐标沿直线
    {
        auto nc = parseMachineNcText(
            "G90 G21\n"
            "G43.4 G1 A20 C30\n"
            "G1 X10 Y0 Z0 A20 C30\n"
            "G1 X10 Y10 Z0 A40 C60\n");
        MachineTrajectoryOptions o; o.toolLength = 100.0; o.maxLinearStepMm = 2.0; o.maxAngularStepDeg = 5.0;
        const MachineDefinition def = MachineDefinition::presetXyzAC();
        auto tr = buildTrajectoryFromNc(def, nc, o);
        CHECK(tr.ok);
        CHECK(tr.topology == MachineTopology::XyzAC);
        CHECK(!tr.samples.empty());
        KinematicsOptions ko; ko.toolLength = 100.0;
        auto wpPose = [&](const MachineTrajectorySample& s) {
            auto k = evaluateKinematics(def, s.axes, ko);
            return std::pair<Vec3,Vec3>{k.worldToWorkpiece().transformPoint(k.toolTip),
                                        k.worldToWorkpiece().transformDirection(k.toolAxis).normalized()};
        };
        // 首块（仅旋转词）后仍保持初始工件台面刀尖 (0,0,0)（prest 主轴 z=100, L=100）
        for (const auto& s : tr.samples) {
            if (s.sourceBlock != 1) continue;
            auto [tip, axis] = wpPose(s);
            CHECK_NEAR((tip - Vec3{0,0,0}).length(), 0.0, 1e-5);
        }
        // 第二个块终点 tipWp = (10,0,0), A=20,C=30
        const MachineTrajectorySample* end2 = nullptr;
        for (const auto& s : tr.samples) if (s.sourceBlock == 2 && s.segmentProgress >= 1.0 - 1e-12) end2 = &s;
        CHECK(end2 != nullptr);
        if (end2) {
            CHECK_NEAR(end2->axes.a, 20.0, 1e-9); CHECK_NEAR(end2->axes.c, 30.0, 1e-9);
            auto [tip, axis] = wpPose(*end2);
            CHECK_NEAR((tip - Vec3{10,0,0}).length(), 0.0, 1e-5);
            // 刀轴在工件坐标下 = R_wp^T * (0,0,1)
            auto k = evaluateKinematics(def, end2->axes, ko);
            Vec3 expected = k.worldToWorkpiece().transformDirection({0,0,1});
            CHECK_NEAR((axis - expected).length(), 0.0, 1e-6);
        }
        // 最后一个块终点 tipWp = (10,10,0), A=40,C=60
        {
            const auto& last = tr.samples.back();
            CHECK_NEAR(last.axes.a, 40.0, 1e-9); CHECK_NEAR(last.axes.c, 60.0, 1e-9);
            auto [tip, axis] = wpPose(last);
            CHECK_NEAR((tip - Vec3{10,10,0}).length(), 0.0, 1e-5);
        }
    }
    // 模式切换：轴坐标 → G43.4 → G49 轴坐标；G53 按机床轴坐标
    {
        auto nc = parseMachineNcText(
            "G90 G21\n"
            "G0 X10 Y0 Z0\n"
            "G43.4 G1 A30 C45\n"
            "G49 G1 X20 Y0 Z0 A30 C45\n"
            "G53 G0 X100 Y0 Z50\n"
            "G1 X5 Y0 Z0 A0 C0\n");
        MachineTrajectoryOptions o; o.toolLength = 100.0;
        const MachineDefinition def = MachineDefinition::presetXyzAC();
        auto tr = buildTrajectoryFromNc(def, nc, o);
        CHECK(tr.ok);
        KinematicsOptions ko; ko.toolLength = 100.0;
        // 找到 G43.4 块终点：物理刀尖在工件坐标应为进入 RTCP 时的 (10,0,0)（A/C=0 时工件台面）
        const MachineTrajectorySample* endRtcp = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 2 && s.segmentProgress >= 1.0 - 1e-12) endRtcp = &s;
        CHECK(endRtcp != nullptr);
        if (endRtcp) {
            auto k = evaluateKinematics(def, endRtcp->axes, ko);
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{10,0,0}).length(), 0.0, 1e-5);
        }
        // G49 后轴坐标块直接到达 X20,Y0,Z0,A30,C45
        const MachineTrajectorySample* endAxis = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 3 && s.segmentProgress >= 1.0 - 1e-12) endAxis = &s;
        CHECK(endAxis != nullptr);
        if (endAxis) {
            CHECK_NEAR(endAxis->axes.x, 20.0, 1e-9); CHECK_NEAR(endAxis->axes.a, 30.0, 1e-9);
            CHECK_NEAR(endAxis->axes.c, 45.0, 1e-9);
        }
        // G53 块到达机床轴坐标 X100,Z50
        const MachineTrajectorySample* endG53 = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 4 && s.segmentProgress >= 1.0 - 1e-12) endG53 = &s;
        CHECK(endG53 != nullptr);
        if (endG53) {
            CHECK_NEAR(endG53->axes.x, 100.0, 1e-9); CHECK_NEAR(endG53->axes.z, 50.0, 1e-9);
        }
    }
    // 圆弧 G17
    {
        auto nc = parseMachineNcText("G90 G21\nG1 X10 Y0 Z0\nG3 X0 Y10 Z0 I-10 J0\n");
        MachineTrajectoryOptions o; o.maxLinearStepMm = 2.0;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), nc, o);
        CHECK(tr.ok);
        const auto& last = tr.samples.back();
        CHECK_NEAR(last.axes.x, 0.0, 1e-9); CHECK_NEAR(last.axes.y, 10.0, 1e-9); CHECK_NEAR(last.axes.z, 0.0, 1e-9);
        bool nearDiag = false;
        for (const auto& s : tr.samples)
            if (std::hypot(s.axes.x - 7.071, s.axes.y - 7.071) < 0.3) nearDiag = true;
        CHECK(nearDiag);
        CHECK(tr.samples.size() > 4);
    }
    // 空程序 / 不支持拓扑
    {
        MachineTrajectoryOptions o;
        auto emptyNc = parseMachineNcText("G90 G21\n");
        auto tr0 = buildTrajectoryFromNc(MachineDefinition::presetXyz(), emptyNc, o);
        CHECK(tr0.ok); CHECK(tr0.samples.size() == 1);
        MachineDefinition bad = MachineDefinition::presetXyz();
        for (auto& c : bad.components) if (c.link.reg == AxisRegister::Z) { c.link.reg = AxisRegister::None; }
        auto nc = parseMachineNcText("G1 X1\n");
        auto tr1 = buildTrajectoryFromNc(bad, nc, o);
        CHECK(!tr1.ok); CHECK(!tr1.error.empty());
    }
    return camx::test::reportAndExit();
}
```
（`#include <cmath>`、`<utility>` 需要时加上。）

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_machine_trajectory`
Expected: 编译失败。先加 CMake 目标。

- [ ] **Step 3: 实现 `machine_trajectory.h/.cpp`**

按实现要点实现；`sourceBlock` 约定为块在 `program.blocks` 中的 1-based 序号（`bi+1`），与 `MachineNcBlock.line` 不同——测试按块序号。注意初始样本 `sourceBlock=0`。模式切换判定基于「上一处理的块是否为 RTCP 模式」：当块为 RTCP 且 `!inRtcp` 时先初始化 `tipModalWp`/`rotaryModal`（从当前 `axes` 正解得到工件坐标刀尖）；设置 `inRtcp=true`。当块为轴坐标（非 G53、非 RTCP）且 `inRtcp` 时：`inRtcp=false`；`axes` 保持上一模态结果作为轴坐标模态。G53 块按轴坐标直接执行且不改变 `inRtcp` 标志与 `tipModalWp`（但会改变 `axes`；若之后回到 RTCP 块且 `inRtcp` 仍 true 则保持原 `tipModalWp` 模态——符合 spec「回到原模式模态」）。如果 G53 与 RTCP 标志同行则 machineCoords 优先。

- [ ] **Step 4: 运行测试通过**

Run: `cmake --build build --config Release --target test_sim_machine_trajectory` → 成功；`ctest --test-dir build -C Release -R sim.machine_trajectory --output-on-failure` → PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/machine_trajectory.* src/Sim/CMakeLists.txt tests/sim/test_machine_trajectory.cpp tests/sim/CMakeLists.txt
git commit -m "feat(sim): machine trajectory builder with RTCP interpolation and mode switching"
```

---

### Task 7: 位姿流入口与内置示例刀路

**Files:**
- Modify: `src/Sim/Machine/machine_trajectory.h`, `src/Sim/Machine/machine_trajectory.cpp`
- Test: `tests/sim/test_machine_trajectory.cpp`（追加用例）

**Interfaces:**
- Consumes: Task 4 的 `solveWorkpiecePose`、`WorkpiecePose`、`SolveOptions`；`ToolPose`/`makeToolPose`（`Sim/NC/tool_pose.h`）。
- Produces:

```cpp
// Sim/Machine/machine_trajectory.h (namespace camx::sim) 追加
struct ToolpathPoseSample {
    ToolPose pose;                 // 工件坐标刀尖 + 刀轴
    bool hasAxisHint = false;
    AxisValues axisHint;           // 可选:显式转轴值(如 XYZ-C 的 C / 奇异点)
};
MachineTrajectory buildTrajectoryFromPoses(const MachineDefinition& def,
                                           const std::vector<ToolpathPoseSample>& poses,
                                           const MachineTrajectoryOptions& opts);
std::vector<ToolpathPoseSample> makeDemoToolpathPoses(int segments = 60);
```

- `buildTrajectoryFromPoses`：
  - 拓扑 `Unsupported` → `!ok, error`；`poses.empty()` → `!ok, error="没有刀路位姿"`。
  - 首样本直接取第一个位姿解出的轴值：`samples[0]` 用 `solveWorkpiecePose(def, poses[0].pose, so0)`（`previous = initialAxisValues(def)`，若 `poses[0].hasAxisHint` 则带 hint），`sourceBlock=1, segmentProgress=0.0`；首样本 IK 失败则 `!ok`。
  - 每段（段 i：`poses[i-1] -> poses[i]`，i=1..n-1）：`Δtip = pose[i].tip - pose[i-1].tip`；刀轴用 `Quat::fromTwoVectors(axisPrev, axisCur)` 增量再按 t 作用插值；`steps = max(ceil(|Δtip|/maxLinearStepMm), ceil(angularDeltaDeg/maxAngularStepDeg), 1)`，其中 `angularDeltaDeg = acos(clamp(dot(axisPrev,axisCur))) * 180/pi`；对 k=1..steps：`t=k/steps`；`tip = lerp`，`toolAxis = slerp(identity, deltaQuat, t).rotate(axisPrev)` 归一化；若 `poses[i].hasAxisHint`，则 `p.hasHint=true` 且 `p.rotationHint` 的各转轴值从上一解出的转轴值线性插值到 `poses[i].axisHint` 的转轴值（`hint_axis(t) = prev_axis + t*(target_hint - prev_axis)`）；否则 `p.hasHint=false`。`SolveOptions so`：`toolLength/workpieceOffset/checkLimits` 来自 `opts`，`previous = 上一解出的 axes`（初始为 `initialAxisValues`）；调用 `solveWorkpiecePose`；失败 → `!ok, error` 含段号；成功追加 `{axes, sourceBlock=i+1, segmentProgress=k/steps}`，合并 warnings。若拓扑为 `XyzC` 且整个位姿流无任何 `hasAxisHint`，在 warnings 追加一次含 `"XYZ-C"`/`"C"` 的提示（保持上一 C）。`samples` 数量含初始样本。
  - `makeDemoToolpathPoses(segments)`：返回 `segments+1` 个样本（`segments>0`），刀尖沿 X 从 20 到 180，Y 做一个小正弦（±15），Z=35；刀轴相对 +Z 倾斜 `tilt = 25° * sin(2π t)`，方位角 `az = 2π t`，即 `toolAxis = (sin(tilt)cos(az), sin(tilt)sin(az), cos(tilt))`（单位向量；t=i/segments），使用 `makeToolPose({x,y,z}, toolAxis)`；`hasAxisHint=false`。该位姿在任何 A∈[0,25°]、C 0..360° 范围内可实现，适配 XYZ-AC 与 XYZ-BC。

- [ ] **Step 1: 追加失败测试**

在 `test_machine_trajectory.cpp` 追加：
```cpp
    // 位姿流：预设 XYZ-AC 与 XYZ-BC 上按关键点往返验证
    {
        auto poses = makeDemoToolpathPoses(30);
        CHECK(poses.size() == 31u);
        for (auto& p : poses) {
            CHECK_NEAR(p.pose.toolAxis.length(), 1.0, 1e-9);
            CHECK(std::fabs(p.pose.tipPosition.x - 20.0) <= 160.0 + 1e-9);
        }
        for (MachineDefinition def : {MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()}) {
            MachineTrajectoryOptions o; o.toolLength = 50.0; o.maxLinearStepMm = 2.0; o.maxAngularStepDeg = 2.0;
            auto tr = buildTrajectoryFromPoses(def, poses, o);
            CHECK(tr.ok);
            CHECK(!tr.samples.empty());
            if (tr.samples.empty()) continue;
            const auto& first = tr.samples.front();
            CHECK(first.sourceBlock == 1);
            auto k0 = evaluateKinematics(def, first.axes, {50.0, {0,0,0}});
            Vec3 tip0 = k0.worldToWorkpiece().transformPoint(k0.toolTip);
            Vec3 ax0 = k0.worldToWorkpiece().transformDirection(k0.toolAxis).normalized();
            CHECK_NEAR((tip0 - poses[0].pose.tipPosition).length(), 0.0, 1e-5);
            CHECK_NEAR((ax0 - poses[0].pose.toolAxis).length(), 0.0, 1e-6);
            const auto& last = tr.samples.back();
            auto k1 = evaluateKinematics(def, last.axes, {50.0, {0,0,0}});
            Vec3 tip1 = k1.worldToWorkpiece().transformPoint(k1.toolTip);
            Vec3 ax1 = k1.worldToWorkpiece().transformDirection(k1.toolAxis).normalized();
            CHECK_NEAR((tip1 - poses.back().pose.tipPosition).length(), 0.0, 1e-5);
            CHECK_NEAR((ax1 - poses.back().pose.toolAxis).length(), 0.0, 1e-6);
            // 每段终点都对应该段输入位姿
            for (const auto& s : tr.samples) {
                if (s.sourceBlock < 1 || s.sourceBlock > poses.size()) continue;
                if (s.segmentProgress < 1.0 - 1e-12) continue;
                const auto& target = poses[s.sourceBlock - 1].pose;
                auto ks = evaluateKinematics(def, s.axes, {50.0, {0,0,0}});
                Vec3 tp = ks.worldToWorkpiece().transformPoint(ks.toolTip);
                Vec3 axp = ks.worldToWorkpiece().transformDirection(ks.toolAxis).normalized();
                CHECK_NEAR((tp - target.tipPosition).length(), 0.0, 1e-5);
                CHECK_NEAR((axp - target.toolAxis).length(), 0.0, 1e-6);
                CHECK(std::isfinite(s.axes.a) && std::isfinite(s.axes.c));
            }
        }
    }
    // XYZ-C：自带 C hint；无 hint 时保持 previous 并警告一次；倾斜刀轴失败
    {
        std::vector<ToolpathPoseSample> ps(3);
        for (int i = 0; i < 3; ++i) {
            ps[i].pose = makeToolPose({10.0 * i, 0, 0}, {0, 0, 1});
            ps[i].hasAxisHint = true;
            ps[i].axisHint.c = 45.0 + 15.0 * i;
        }
        MachineTrajectoryOptions o;
        auto tr = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), ps, o);
        CHECK(tr.ok);
        CHECK_NEAR(tr.samples.back().axes.c, 75.0, 1e-9);
        {
            auto k = evaluateKinematics(MachineDefinition::presetXyzC(),
                                        tr.samples.back().axes, {0.0, {0,0,0}});
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{20.0, 0.0, 0.0}).length(), 0.0, 1e-5);
        }
        for (auto& p : ps) p.hasAxisHint = false;
        auto trNoHint = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), ps, o);
        CHECK(trNoHint.ok);
        CHECK_NEAR(trNoHint.samples.back().axes.c, 0.0, 1e-9);
        {
            auto k = evaluateKinematics(MachineDefinition::presetXyzC(),
                                        trNoHint.samples.back().axes, {0.0, {0,0,0}});
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{20.0, 0.0, 0.0}).length(), 0.0, 1e-5);
        }
        std::vector<ToolpathPoseSample> bad(2);
        bad[0].pose = makeToolPose({0,0,0}, {0.2, 0, 0.98});
        bad[1] = bad[0];
        auto trBad = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), bad, o);
        CHECK(!trBad.ok);
        auto trEmpty = buildTrajectoryFromPoses(MachineDefinition::presetXyzAC(), {}, o);
        CHECK(!trEmpty.ok && !trEmpty.error.empty());
    }
```

- [ ] **Step 2: 运行确认失败**

Run: `cmake --build build --config Release --target test_sim_machine_trajectory`
Expected: 编译失败（新函数未定义）。

- [ ] **Step 3: 实现**

按 Interfaces 与实现要点实现 `buildTrajectoryFromPoses` 与 `makeDemoToolpathPoses`（注意 `Quat::normalized()`/`fromAxisAngle`/`rotate` 已在 `Sim/Common/mat4.h`；`Quat` 增量 = `fromTwoVectors(prevAxis, curAxis)`，旋转插值 `Quat::slerp(Quat::identity(), delta, t).rotate(prevAxis)` 归一化）。

- [ ] **Step 4: 运行测试通过**

Run: `cmake --build build --config Release --target test_sim_machine_trajectory` → 成功；`ctest --test-dir build -C Release -R sim.machine_trajectory --output-on-failure` → PASS。

- [ ] **Step 5: Commit**

```bash
git add src/Sim/Machine/machine_trajectory.* tests/sim/test_machine_trajectory.cpp
git commit -m "feat(sim): toolpath pose-stream trajectory and built-in five-axis demo poses"
```

---

### Task 8: 视口机床部件/刀具显示 API（`GraphicsViewport`）

**Files:**
- Modify: `src/Gui/GraphicsViewport.h`
- Modify: `src/Gui/GraphicsViewport.cpp`

**Interfaces:**
- Consumes: `Sim/Common/mat4.h`（`Mat4`）、`Sim/Common/sim_types.h`（`TriMesh`）、现有 `Mayo::shapeFromTriMesh`、`Mayo::createDisplayObject`、`AIS_Shape`、`m_scene->setObjectTransformation/addObject/eraseObject`。
- Produces（GUI 线程调用；`MachineSimulationController` 依赖）：

```cpp
// Gui/GraphicsViewport.h
struct MachinePartMesh {
    int id = 0;                      // 部件/组件下标
    camx::sim::TriMesh mesh;         // 部件局部网格（已烘焙 STL ModelMatrix）
    float r = 0.7f, g = 0.7f, b = 0.7f;
    double transparency = 0.0;       // >0 时 SetTransparency
    bool visible = true;
};
void machineSetParts(std::vector<MachinePartMesh> parts); // 清旧建新
void machineSetPartTransforms(const std::vector<camx::sim::Mat4>& worlds); // 与 parts 同序
void machineSetVisibility(const std::vector<bool>& visible);              // 与 parts 同序
void machineSetToolMesh(const camx::sim::TriMesh& mesh);   // 主轴基准系内网格
void machineSetToolPose(const camx::sim::Mat4& spindleWorld);
void machineSetToolVisible(bool on);
void machineClear();
void machineFitAll();
```

实现约定：
- `GraphicsViewport::Input` 新增待处理字段（GUI 写、渲染线程 `synchronize()` 拷贝到 `m_input` 后清空源字段，照现有 `pendingSim*` 模式）：
  `std::shared_ptr<std::vector<MachinePartMesh>> pendingMachineParts; std::shared_ptr<std::vector<camx::sim::Mat4>> pendingMachineTransforms; std::shared_ptr<std::vector<bool>> pendingMachineVisibility; std::shared_ptr<camx::sim::TriMesh> pendingMachineToolMesh; std::shared_ptr<camx::sim::Mat4> pendingMachineToolPose; int pendingMachineToolVisible = -1; bool pendingMachineClear = false; bool pendingMachineFit = false;`
- `synchronize()` 中在现有 pendingSim 清理后把新增字段源侧 reset/clear/置 -1/false。
- Renderer 成员：
```cpp
struct MachinePartEntry { int id = 0; Mayo::GraphicsObjectPtr object; bool visible = true; };
std::vector<MachinePartEntry> m_machineParts;
Mayo::GraphicsObjectPtr m_machineTool;
bool m_machineToolVisible = true;
```
- `render()` 在现有仿真 pending 处理之后、`applyNavigation()` 之前处理：`pendingMachineClear` → `clearMachine()`；`pendingMachineParts` → `applyMachineParts(*parts)`（erase 旧对象、`Mayo::shapeFromTriMesh` 建 `AIS_Shape`，`SetColor(Quantity_Color(r,g,b,Quantity_TOC_RGB))`，`SetDisplayMode(AIS_Shaded)`，`transparency>1e-9` 时 `SetTransparency(transparency)`；按 `visible` 决定是否 `m_scene->addObject`；空 mesh 跳过但保留占位? 为保持 parts/transforms 与组件下标映射由控制器过滤：控制器只传有网格的部件，worlds 与 parts 顺序一致；本 API 仍按传入顺序存 entries，空 mesh 对象为 null 占位）；`pendingMachineTransforms` → 与 `m_machineParts` 等长遍历，非空对象时转 `gp_Trsf` 并 `m_scene->setObjectTransformation`；`pendingMachineVisibility` → 遍历，变化时 add/erase；`pendingMachineToolMesh` → 重建独立 `m_machineTool` AIS_Shape（颜色 `Quantity_Color(0.95f,0.55f,0.12f,Quantity_TOC_RGB)`，按 `m_machineToolVisible` 决定 add）；`pendingMachineToolPose` → 对 `m_machineTool` 设 `gp_Trsf`；`pendingMachineToolVisible` → add/erase；`pendingMachineFit` → `m_view->FitAll(0.1, false); m_view->ZFitAll();`。所有改动后 `m_view->Invalidate()`。
- `gp_Trsf` 转换（列主序 `Mat4`，`m[row + col*4]`）：`trsf.SetValues(m[0],m[4],m[8], m[1],m[5],m[9], m[2],m[6],m[10], m[12],m[13],m[14])`（`SetValues` 参数为行主序 a11,a12,a13,a21...; 核对 OCCT 签名 `SetValues(a11,a12,a13,a21,a22,a23,a31,a32,a33,a11?...)` — 使用 `gp_Trsf::SetValues(a11,a12,a13,a21,a22,a23,a31,a32,a33,tx,ty,tz)`）。
- `clearMachine()`：遍历 `m_scene->eraseObject` 全部部件与刀具，清空向量/指针。`machineSetParts` 等公开方法在 GUI 线程写 pending（共享指针/复制），然后 `update()`。
- `machineSetParts` 传入前由控制器保证 `visible` 初值与 `showEnclosure` 一致；本 API 仅落实 `visible`。

- [ ] **Step 1: 实现头文件与 cpp**

按上述接口和约定修改 `GraphicsViewport.h/.cpp`（`GraphicsViewport.h` 顶部 `#include "Sim/Common/mat4.h"`；`GraphicsViewport.cu` 无需；`GraphicsViewport.cpp` 现有 `gp_Trsf.hxx`/`AIS_Shape.hxx`/`MeshVS` 已包含，补充 `<cmath>` 如需要）。在匿名命名空间添加 `gp_Trsf gpTrsfFromMat4(const camx::sim::Mat4& m)` 与 renderer 方法。

- [ ] **Step 2: 编译通过**

Run: `cmake --build build --config Release --target CAMX`
Expected: 编译成功、无新警告错误。

- [ ] **Step 3: 提交**

```bash
git add src/Gui/GraphicsViewport.h src/Gui/GraphicsViewport.cpp
git commit -m "feat(gui): machine part meshes and per-frame transforms in viewport"
```

---

### Task 9: `MachineSimulationController` 与 QML 类型注册

**Files:**
- Create: `src/Gui/MachineSimulationController.h`, `src/Gui/MachineSimulationController.cpp`
- Modify: `src/Gui/CMakeLists.txt`（`CAMX_WITH_OCCT` 分支 `GUI_HEADERS`/`GUI_SOURCES` 加入 `MachineSimulationController.h/.cpp`）
- Modify: `src/Main/main.cpp`（`#include "Gui/MachineSimulationController.h"`，在 `#ifdef CAMX_HAS_OCCT` 注册 `qmlRegisterType<MachineSimulationController>("CAMX.Simulation", 1, 0, "MachineSimulationController");`）

**Interfaces:**
- Consumes: `importQmch`、`MachineDefinition`/`kinematics`/`machine_ik`/`machine_nc`/`machine_trajectory`、`GraphicsViewport` 的 `machine*` API、`simulationClear()`。
- Produces：

```cpp
// Gui/MachineSimulationController.h
class MachineSimulationController : public QObject {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)
    Q_PROPERTY(QString machineName READ machineName NOTIFY machineNameChanged)
    Q_PROPERTY(QString machineInfo READ machineInfo NOTIFY machineInfoChanged)
    Q_PROPERTY(bool busy READ busy NOTIFY busyChanged)
    Q_PROPERTY(int displayStep READ displayStep NOTIFY displayStepChanged)
    Q_PROPERTY(int totalSteps READ totalSteps NOTIFY totalStepsChanged)
    Q_PROPERTY(bool scrubEnabled READ scrubEnabled NOTIFY scrubEnabledChanged)
    Q_PROPERTY(bool timelinePlaying READ timelinePlaying NOTIFY timelinePlayingChanged)
    Q_PROPERTY(qreal playbackSpeed READ playbackSpeed WRITE setPlaybackSpeed NOTIFY playbackSpeedChanged)
    Q_PROPERTY(bool showEnclosure READ showEnclosure WRITE setShowEnclosure NOTIFY showEnclosureChanged)
    Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)
public:
    explicit MachineSimulationController(QObject* parent = nullptr);
    ~MachineSimulationController() override;
    GraphicsViewport* viewport() const; void setViewport(GraphicsViewport*);
    // getters 对应各属性
    Q_INVOKABLE QStringList discoverMachineFiles() const;
    Q_INVOKABLE void loadMachine(const QUrl& qmchUrl);
    Q_INVOKABLE void startNc(const QUrl& ncUrl, double toolLength, double toolDiameter,
                             double offsetX, double offsetY, double offsetZ);
    Q_INVOKABLE void startDemoPoses(double toolLength, double toolDiameter,
                                    double offsetX, double offsetY, double offsetZ);
    Q_INVOKABLE void play();
    Q_INVOKABLE void pause();
    Q_INVOKABLE void togglePlayback();
    Q_INVOKABLE void seek(int step);
    Q_INVOKABLE void reset();
    Q_INVOKABLE void fitView();
signals:
    void viewportChanged(); void statusChanged(); void machineNameChanged(); void machineInfoChanged();
    void busyChanged(); void displayStepChanged(); void totalStepsChanged(); void scrubEnabledChanged();
    void timelinePlayingChanged(); void playbackSpeedChanged(); void showEnclosureChanged(); void showToolChanged();
    void machineLoaded(); void trajectoryReady(); void errorOccurred(const QString& message);
};
```

行为细化：
- 状态成员：`std::shared_ptr<const QmchImportResult>`（或值缓存 `definition`、`componentMeshes`、`partComponentIndex`、`partVisibleBase`）；`std::vector<MachineTrajectorySample> m_samples`；`MachineTopology m_topology`；`double m_toolLength=0, m_toolDiameter=12`；`Vec3 m_workpieceOffset`；`int m_displayStep=0`；`bool m_timelinePlaying=false`；`qreal m_playbackSpeed=1.0`；`bool m_showEnclosure=true`（默认显示完整外壳；隐藏后可见内部）、`m_showTool=true`；`bool m_busy=false`；`std::thread m_thread`；`std::atomic<bool> m_cancel{false}; std::atomic<std::uint64_t> m_generation{0};`；`QTimer* m_timer`（16 ms）。
- `discoverMachineFiles()`：环境变量 `CAMX_MACHINE_LIBRARY` 若指向含 `.qmch` 的目录则扫描其 `*/*.qmch` 与直接 `*.qmch`；否则从 `QCoreApplication::applicationDirPath()` 与 `QDir::currentPath()` 向上最多 6 级查找 `library/machine`，用 `QDir::entryInfoList({"*/*.qmch"}, QDir::Files)` 或遍历子目录收集；返回去重排序的绝对本地路径（QDir::toNativeSeparators 可选；QML 显示用）。
- 路径参数助手：`localPathFromUrl(const QUrl& url)`——`url.isLocalFile()` 时返回 `url.toLocalFile()`，否则若 `url.toString()` 是绝对路径（含 Windows 盘符，如 QML 直接传 `"E:/..."` 字符串被转成 QUrl）则按原字符串/`QDir::fromNativeSeparators` 处理；`loadMachine`、`startNc` 都用它，避免 QML 传裸路径时解析失败。
- `loadMachine(QUrl)`：本地路径为空或 `m_busy` → emit errorOccurred/status；`gen=++m_generation`；join 旧 worker（若 joinable）；启动 `std::thread` 调用 `importQmch(std::filesystem::path(path.toStdWString()))`（Unicode 安全），完成后 `QMetaObject::invokeMethod(this, [this, gen, res](){...}, Qt::QueuedConnection)`；在 GUI 线程：若 `gen != m_generation.load()` 丢弃；失败 → status/errorOccurred + busy=false；成功 → 保存定义与网格；建立 `MachinePartMesh` 列表（对每个组件 i 且 `componentMeshes[i]` 非空：`id=i`, color=appearance, `transparency = (draw==Translucent ? 0.65 : 0.0)`, `visible = false` 初值（由 `applyVisibilityToViewport` 统一设置））；`viewport->machineClear()`；`viewport->machineSetParts(parts)`；用 `initialAxisValues(def)` 正解并通过 `applyAxes(...)` 发送初始部件变换与刀具位姿（含静态车床，不能等轨迹启动才摆放）；调用 `applyEnclosureVisibility()`；`viewport->machineFitAll()`；保存 `partComponentIndex`；`machineName` = definition.name；`machineInfo` = `QString("%1 · %2 · %3 部件").arg(topologyStr).arg(machineType).arg(components.size())` 加上 warnings 数（如有）；清空旧轨迹（stop timer、totalSteps=0、displayStep=0、samples.clear()）；`m_busy=false`；status="机床已加载：<name>"；emit machineLoaded。
- `startNc(...)`：要求已加载机床（否则 errorOccurred "请先加载机床"）；验证 toolLength>0、toolDiameter>0、offset 有限；`gen=++m_generation`；`m_busy=true`; 停止 timer、清轨迹；`viewport->simulationClear()`（清材料去除显示）；启动 worker：先用 `QFile` 以字节读取 NC 文件为 `std::string` 文本再 `parseMachineNcText(text)`（避免 Windows 中文路径下 `std::ifstream(std::string)` 失败）→ `buildTrajectoryFromNc(def, nc, opts)`（`opts.toolLength`, `workpieceOffset`, 默认步长，`checkLimits=true`）；`loadMachine` 传给 worker 的 `.qmch` 路径用 `std::filesystem::path(qmchUrl.toLocalFile().toStdWString())`（Unicode 安全）；回 GUI 线程同模式应用：失败 → status="机床仿真失败：..."; emit errorOccurred, busy=false；成功 → 存 samples、`m_topology`、toolLength/diameter/offset；`totalSteps=samples.size()`；`displayStep=0`；创建简化圆柱刀具网格（主轴基准系：z 从 `-L` 到 `0`，半径 `D/2`，24 段侧壁 + 上下端面三角）并 `viewport->machineSetToolMesh(mesh)`、`viewport->machineSetToolVisible(m_showTool)`；`applySample(0)`；status 摘要（拓扑、步数、warnings 数/首条 warning）；`emit trajectoryReady()`；`m_busy=false`；自动开始 `play()`。
- `startDemoPoses(...)`：同 `startNc` 但 worker 调 `buildTrajectoryFromPoses(def, makeDemoToolpathPoses(60), opts)`；不读 NC 文件。
- `applySample(int i)`：`KinematicsState st = evaluateKinematics(def, m_samples[i].axes, {m_toolLength, m_workpieceOffset})`；按 `m_partComponentIndex` 顺序取 `st.componentWorld[ci]` 组成 `worlds`；`viewport->machineSetPartTransforms(worlds)`；`viewport->machineSetToolPose(st.toolFrame)`。
- 播放：`m_timer` 间隔 16ms，timeout 时 `stepsPerTick = std::max(1, (int)std::lround((double)m_samples.size() * m_playbackSpeed / 600.0))`；`next = min(last, displayStep + stepsPerTick)`；`applySample(next)`；到末尾停止 timer、timelinePlaying=false。`seek(step)` 先 pause，clamp 到 `[0, samples.size()-1]`，设置 displayStep 并 applySample；`play()` 若 samples 空忽略；`pause()` 停 timer；`togglePlayback()`；`reset()`：`++m_generation`；timer 停；join worker；清 samples/displayStep/totalSteps；`viewport->machineClear()`（保留已加载的机床定义吗？⇒ 保留定义但需重新上传部件；简单起见 reset 不仅清轨迹还清机床显示并清空加载状态（`definition` 置空、machineName/machineInfo 清空、machineLoaded 状态 false），用户可重新加载。同时 status 清空。）；`fitView()` → `viewport->machineFitAll()`。
- `setShowEnclosure(bool)`：更新属性并 `applyEnclosureVisibility()`：计算每个组件是否属于 Enclosure/Door 或其子树（沿 parent 向上查找，遇到 Enclosure/Door 即 true）；`visible = m_showEnclosure || !hiddenByEnclosure`；发送 `viewport->machineSetVisibility(visibleVec)`（与 parts 同序）。
- `setShowTool(bool)`：`viewport->machineSetToolVisible(on)`。
- `setPlaybackSpeed(qreal)` clamp 0.02..1.0（若 <=0 则 0.02），emit。
- 生命周期：析构 `m_cancel=true; ++m_generation; stop timer; join thread;` 避免悬空。
- 线程安全：worker 只读共享 `definition` 副本（传值/`std::shared_ptr<const MachineDefinition>` 给线程），不访问 Qt 对象；`QMetaObject::invokeMethod(this, lambda, Qt::QueuedConnection)`。若析构发生在 queued lambda 执行前，用 `QPointer` 或由 QObject 上下文安全处理：lambda 捕获 `this` 由 Qt 在对象销毁时自动丢弃（`invokeMethod` 以 this 为 context 且 QueuedConnection 时 Qt 会丢弃已销毁对象的事件——但 lambda 捕获 this 仍安全因为投递到 this 的事件队列）。遵循现有 `SimulationController` 模式。

- [ ] **Step 1: 实现控制器**

实现 `MachineSimulationController.h/.cpp`（include：`Gui/MachineSimulationController.h`、`Gui/GraphicsViewport.h`、`Sim/Machine/...`、Qt `QCoreApplication`/`QDir`/`QDirIterator`/`QFileInfo`/`QTimer`、`<thread>`、`<atomic>`、`<filesystem>`、`<cmath>`）。圆柱网格 helper 在 `cpp` 匿名命名空间实现 `makeToolCylinderMesh(double diameter, double length, int seg=24)`（主轴基准系、Z 轴，z∈[-L,0]，两端封口）。

- [ ] **Step 2: 编译通过**

Run: `cmake --build build --config Release --target CAMX`
Expected: 编译成功。

- [ ] **Step 3: 提交**

```bash
git add src/Gui/MachineSimulationController.h src/Gui/MachineSimulationController.cpp src/Gui/CMakeLists.txt src/Main/main.cpp
git commit -m "feat(gui): machine simulation controller with loading, trajectory and playback"
```

---

### Task 10: QML 对话框、Ribbon 入口与主窗口播放条适配

**Files:**
- Create: `src/Gui/qml/MachineSimulationDialog.qml`
- Modify: `src/Gui/qml.qrc`（加入 `qml/MachineSimulationDialog.qml`）
- Modify: `src/Gui/qml/Ribbon.qml`（仿真 tab「实测案例」组 `actions: ["NC 文件仿真…", "机床仿真…"]`；`iconForAction` 加 `case "机床仿真…": return "play"`；`triggerAction` 加分支调用 `ribbon.target.openMachineSimulationDialog()`）
- Modify: `src/Gui/qml/CamxWindow.qml`

**Interfaces:**
- Consumes: `MachineSimulationController` QML 类型（Task 9）、`GraphicsViewport`（`mainViewport.gfxViewport`）、现有 `DialogButton`/`FormRow`/`Theme` 组件风格（参考 `NcSimulationDialog.qml`）。
- Produces: QML 入口与交互。

QML 实现细节：
- `CamxWindow.qml`：
  - 实例化：
    ```qml
    MachineSimulationController {
        id: machineSim
        viewport: mainViewport.gfxViewport
    }
    MachineSimulationDialog {
        id: machineSimulationDialog
        ownerWindow: root
    }
    ```
  - `property bool machineMode: false`
  - 供对话框绑定显示的状态镜像：`property string machineLoadText: machineSim.status`、`property string machineInfoText: machineSim.machineInfo`、`property string machineNameText: machineSim.machineName`
  - 转发函数（供对话框/Ribbon 调用）：
    ```qml
    function localFileUrl(p) {
        if (!p) return ""
        var s = p.toString()
        if (s.indexOf("file:") === 0) return s
        return "file:///" + s.replace(/\\/g, "/").replace(/^\/+/, "")
    }
    function openMachineSimulationDialog() { machineSimulationDialog.open() }
    function machineFiles() { return machineSim.discoverMachineFiles() }
    function loadMachineFile(path) { machineSim.loadMachine(localFileUrl(path)) }
    function startMachineNc(ncUrl, toolLength, toolDiameter, ox, oy, oz) {
        machineMode = true
        machineSim.startNc(localFileUrl(ncUrl), toolLength, toolDiameter, ox, oy, oz)
    }
    function startMachineDemo(toolLength, toolDiameter, ox, oy, oz) {
        machineMode = true
        machineSim.startDemoPoses(toolLength, toolDiameter, ox, oy, oz)
    }
    function setMachineShowEnclosure(on) { machineSim.showEnclosure = on }
    function setMachineShowTool(on) { machineSim.showTool = on }
    ```
  - `pauseSimulation()` / `resetSimulation()`：若 `machineMode` 则分别 `machineSim.pause()` / 先 `machineSim.reset()` 再 `machineMode = false` 并 `simulation.reset()`? 仅 `machineSim.reset(); machineMode=false`（不要重置用户原有仿真状态）；否则原逻辑。
  - 底部仿真状态浮层（`simOverlay` 与内部绑定）：用 `active*` 辅助属性统一：
    ```qml
    readonly property var activeSim: root.machineMode ? machineSim : simulation
    ```
    QML 中 `simulation.status` → `root.machineMode ? machineSim.status : simulation.status`（或在 root 定义 `readonly property string activeStatus: ...` 等）；进度条 `frac`、`totalSteps`、`displayStep`、`scrubEnabled`、`timelinePlaying`、`running` 的显示逻辑改用分支；`seek` 调用分支：
    ```qml
    function scrubSeek(step) { if (machineMode) machineSim.seek(step); else simulation.seek(step) }
    function toggleActivePlayback() { if (machineMode) machineSim.togglePlayback(); else simulation.toggleTimelinePlayback() }
    ```
    `simOverlay.visible: root.machineMode ? (machineSim.status !== "" || machineSim.totalSteps > 0) : (simulation.running || simulation.status !== "")`；进度条 `enabled: root.machineMode ? machineSim.scrubEnabled : simulation.scrubEnabled`；播放按钮调用 `root.toggleActivePlayback()`，`enabled` 同理；状态文字显示 `machineSim.status` / 步数显示 `machineSim.displayStep + " / " + machineSim.totalSteps + " 步"`（不显示 dexelStep/耗时）；其余 `simulation.*` 文本保留。保持 `machineMode == false` 时行为与原来一致。
  - toast：
    ```qml
    Connections {
        target: machineSim
        function onErrorOccurred(message) { toastLayer.push("error", "机床仿真失败", message) }
    }
    ```
  - `MachineSimulationDialog` 实例位置同 `NcSimulationDialog`。
- `MachineSimulationDialog.qml`（参考 `NcSimulationDialog.qml` 结构：`Window` 模态，`ownerWindow` 属性，`open()` 居中显示）：
  - 机床下拉：`ComboBox` 绑定 `model` 为 `onOpened/open()` 时刷新的 `ownerWindow.machineFiles()`（存本地 `property var machineList` 与 `property int currentIndex`）；显示 `fileBasename`（JS 取路径最后两级或文件名）；「浏览…」`FileDialog`（`nameFilters: ["qmch 机床 (*.qmch)"]`）选中后设置 `qmchUrl`。
  - 「加载机床」按钮：`ownerWindow.loadMachineFile(chosenPath)`；对话框显示 `ownerWindow.machineLoadText`（状态）与 `ownerWindow.machineInfoText`（拓扑/部件/警告摘要），「开始仿真」按钮要求 `ownerWindow.machineNameText !== ""`。
  - 输入源：`RadioButton`/简单 `Row` 两个可选「NC 程序」「内置五轴刀路示例」；NC 模式显示 NC 文件选择按钮 + `FileDialog`（`nameFilters: ["NC 程序 (*.nc *.NC *.tap *.txt)", "所有文件 (*)"]`）。
  - 参数输入 `TextField`：刀具长度 L（默认 "50"）、刀具直径 D（默认 "12"）、工件偏置 X/Y/Z（默认 "0"）。校验 parseFloat 有效且 L>0、D>0。
  - 显示开关：`CheckBox`「显示外壳/门」（默认勾选）绑定 `ownerWindow.setMachineShowEnclosure(checked)`；`CheckBox`「显示刀具」（默认勾选）绑定 `ownerWindow.setMachineShowTool(checked)`（加载/运行时实时生效，隐藏外壳即 `showEnclosure=false`）。
  - 按钮「开始仿真」：NC 模式要求 ncUrl 非空且已加载机床（machineName 非空），调用 `ownerWindow.startMachineNc(ncUrl, L, D, ox, oy, oz)` 并关闭/最小化对话框（保持可见或关闭：`close()` 让视口可见）；示例模式要求已加载机床，调用 `ownerWindow.startMachineDemo(...)` 并 `close()`。
  - 关闭按钮。
- `Ribbon.qml` 入口：`tabs` 中「仿真」页「实测案例」组改为 `actions: ["NC 文件仿真…", "机床仿真…"]`；`triggerAction` 处理；`iconForAction` 返回 `"play"`。

- [ ] **Step 1: 编写 QML 与改动**

按上述实现 `MachineSimulationDialog.qml`（可用 `FormRow`/`DialogButton`，若无强制样式则用基础控件保持与 `NcSimulationDialog.qml` 一致配色），更新 `qml.qrc`、`Ribbon.qml`、`CamxWindow.qml`。注意 QML 中字符串包含中文「…」与省略号；不要在 QML 中引用不存在的属性。

- [ ] **Step 2: 编译通过**

Run: `cmake --build build --config Release --target CAMX`
Expected: 编译成功、qrc 打包成功。

- [ ] **Step 3: 运行冒烟验证**

Run（后台/短时启动，确认 QML 无加载错误）：`cmd /c run_release.bat`（或按 CLAUDE.md 的 `build/run_camx.bat`）；若有控制台输出，确认无 `qrc:/qml/MachineSimulationDialog.qml` / 组件类型错误。手动路径（可由使用者执行，或代理用截图/日志确认）：
1. 打开「仿真 → 机床仿真…」，下拉能列出 `library/machine` 下所有 `.qmch`；
2. 选 Hermle42 → 「加载机床」：视口出现整机 STL；选「内置五轴刀路示例」→「开始仿真」：主轴/转台联动、进度条与播放/暂停/拖动/重置正常；
3. 选 DMU80P → 加载后取消勾选「显示外壳/门」可隐藏外壳与门观察内部；内置示例运动正常；
4. 选一台车床 → 加载显示不崩溃；开始仿真给出明确不支持拓扑错误；
5. 任意非法/缺失 NC → 状态/ toast 错误提示不崩溃。

- [ ] **Step 4: 提交**

```bash
git add src/Gui/qml/MachineSimulationDialog.qml src/Gui/qml.qrc src/Gui/qml/Ribbon.qml src/Gui/qml/CamxWindow.qml
git commit -m "feat(gui): machine simulation dialog, ribbon entry and playback overlay"
```

---

### Task 11: 全量回归与验收

**Files:** 无新增（仅修复发现的问题）。

- [ ] **Step 1: 构建全部目标**

Run: `cmake --build build --config Release --parallel`
Expected: 成功。

- [ ] **Step 2: 运行新增与相关测试**

Run: `ctest --test-dir build -C Release -R "sim\.(qmch_importer|machine_kinematics|machine_nc|machine_trajectory|nc_parser|stl_reader)" --output-on-failure`
Expected: 全部 PASS（6 个测试）。

- [ ] **Step 3: 全量仿真测试回归（按需）**

Run: `ctest --test-dir build -C Release -R "^sim\." --output-on-failure`
Expected: 无新增失败（若个别 GPU/环境相关旧测试原本失败，记录基线对比，不与本功能混淆）。

- [ ] **Step 4: 手动 GUI 验收**

按 Task 10 Step 3 清单逐项核对（Hermle42 XYZ-AC RTCP 五轴联动与位姿流示例、DMU80P XYZ-BC 加载与门/外壳显示、Mikron 加载、车床导入显示、错误提示）；发现问题则修复并 commit。

- [ ] **Step 5: Commit（如有修复）**

```bash
git add -A
git commit -m "fix(sim): machine simulation acceptance fixes"
```
