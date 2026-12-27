# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

CAMX is a CAM (computer-aided manufacturing) application: C++17 + Qt 6 (Quick/QML) + OpenCASCADE (OCCT), with an MCP server for driving it from Claude/Codex. `PLAN.md` is the authoritative design document (v0.1); `README.md` is a short summary. The CAM module follows `docs/CAM_软件总体技术方案_仅CAM部分.md`.

**Current stage: M0 "foundation" + CAM P1 (3-axis).** A Fusion-360-style QML UI skeleton plus a working OCCT AIS 3D viewport (Mayo-derived `Graphics` module). `src/Cam` (CAM kernel, see below), `src/Sim` (Tri-Dexel simulation kernel) and `src/ToolLib` are implemented. The `Base/`, `Core/`, `App/`, `Prb/`, `Post/`, `Mcp/` directories under `src/` are still empty placeholders (`.gitkeep`) — do not assume their APIs exist yet.

> The UI is **Qt Quick/QML**, not Widgets. `CLAUDE.md` historically said "Widgets"; that was wrong and has been corrected here. The active UI code uses `QGuiApplication` + `QQmlApplicationEngine` (see `src/Main/main.cpp`).

## Build

Windows + MSVC only (no MinGW setup is present). Requires: CMake ≥ 3.21, Qt 6.x (Quick, QuickControls2, QuickLayouts, OpenGL), MSVC 2019/2022+, C++17, OCCT 7.8 (installed at `D:/OCCT/OCCT-install-release`).

Toolchain locations on this machine:
- Qt 6.8.2 (MSVC 2022 64-bit): `D:/Qt/6.8.2/msvc2022_64`
- Visual Studio 2026 Community: `D:/Program Files/Microsoft Visual Studio/18/Community`
- CMake / Ninja (bundled with Qt): `D:/Qt/Tools/CMake_64/bin/cmake.exe`, `D:/Qt/Tools/Ninja/ninja.exe`
- OCCT 7.8.0: `D:/OCCT/OCCT-install-release` (libs `win64/vc14/lib`, DLLs `win64/vc14/bin`, headers `inc`)

Ninja requires the MSVC developer environment on PATH (run `vcvars64.bat` first):

```bash
# from a VS developer prompt, or after `call ".../VC/Auxiliary/Build/vcvars64.bat"`
cmake -S . -B build -G Ninja \
      -DCMAKE_BUILD_TYPE=Debug \
      -DCMAKE_MAKE_PROGRAM=D:/Qt/Tools/Ninja/ninja.exe \
      -DCMAKE_PREFIX_PATH=D:/Qt/6.8.2/msvc2022_64 \
      -DCAMX_WITH_OCCT=ON
cmake --build build
```

Or with the Visual Studio generator (no vcvars needed):

```bash
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 \
      -DCMAKE_PREFIX_PATH=D:/Qt/6.8.2/msvc2022_64 \
      -DCAMX_WITH_OCCT=ON
cmake --build build --config Release
```

The executable lands at `<build-dir>/src/Main/CAMX.exe` (the target is defined in `src/Main/CMakeLists.txt` and no `RUNTIME_OUTPUT_DIRECTORY` is set — `README.md`'s `./build/CAMX.exe` is wrong).

**`CAMX_WITH_OCCT` is `ON` by default now** (it was historically `OFF`). If you have an existing build directory configured with it `OFF`, the old cache value persists — pass `-DCAMX_WITH_OCCT=ON` explicitly (or delete the cache) to enable OCCT.

### Running

`CAMX.exe` needs Qt + OCCT DLLs on `PATH` and the Qt platform plugin. Ready-made scripts in the repo root: `build_release.bat` / `build_debug.bat` (Ninja builds in `build\Release` / `build\Debug`, calling VS 2026 `vcvars64.bat` and Qt 6.8.2) and `run_release.bat` / `run_debug.bat` (set `PATH` to Qt bin + OCCT `win64/vc14/bin`, `QT_PLUGIN_PATH`, then start `build\<CONFIG>\src\Main\CAMX.exe`). Equivalent manual setup:

```bash
export PATH="/d/Qt/6.8.2/msvc2022_64/bin:/d/OCCT/OCCT-install-release/win64/vc14/bin:$PATH"
export QT_PLUGIN_PATH="D:/Qt/6.8.2/msvc2022_64/plugins"
```

OCCT DLLs (including `TKernel.dll`, `TKOpenGl.dll`, `freetype.dll`) live in `D:/OCCT/OCCT-install-release/win64/vc14/bin`.

There is **no lint command**. Tests are lightweight assertion executables (no framework): configure with `-DCAMX_BUILD_TESTS=ON` and run `ctest --test-dir <build>` or the executables directly. `tests/cam` holds `test_cam_core` (Qt/OCCT-free) and `test_cam_geometry` (OCCT, only when `CAMX_WITH_OCCT=ON`); `tests/sim` holds the simulation tests. `CAMX_BUILD_TESTS` defaults to `OFF`.

VSCode: `.vscode/` is configured for CMake Tools + C/C++ extensions (kit `MSVC 2026 x64 + Ninja`, build dir `build/${buildType}`). `.gitignore` ignores `.vscode/`, so that config is local-only.

## Architecture

Strictly layered, with kernel/UI separation modeled on FreeCAD's App/Gui split:

```
Gui      (Qt Quick/QML + OCCT AIS viewport)      ← presentation only
Graphics (OCCT AIS rendering, Qt-free)           ← reusable by GUI / MCP / headless
App      (Document / FeatureTree / UndoRedo / Command / Workbench)
Core (OCCT geometry services) / Cam (toolpath) / Mcp / Sim / Prb / Post / ToolLib
Base (Math(Eigen) / Log(spdlog) / units / serialization)
```

- The CAM kernel, geometry services, `Graphics` module, and MCP server must have **no Qt/GUI dependency**, so the same kernel is reused by the GUI, the MCP server, and headless/batch modes. `Graphics` is Qt-free by design (it only links OCCT + Qt-free deps).
- **CLData (ISO 3592/APT)** is the central intermediate representation. AICAM toolpaths, SIM-verified results, PRB measurement programs, and post-processor G-code all flow through it; post-processing only translates CLData → G-code. Data model: `Part/Job → Stock, Tool, Setup, Operation → Toolpath → Machine`.
- Modules are independent static/dynamic libraries, buildable and testable separately; workbench plugins may later be dynamically loaded from `modules/`.
- Single viewport: one `QQuickFramebufferObject` + `V3d_View` + `AIS_InteractiveContext`. Switching Modeling/Toolpath/Simulate/Result modes toggles AIS display collections (Display/Erase), not widgets.
- Project file `.ccpj` is planned as a ZIP container (geometry as OCCT binary BRep, parameters/toolpaths as JSON). **Current CAM implementation** writes a plain JSON document (`format: "CAMX-CAM"`, `dataVersion`) and stores only model *paths*; the GUI re-imports geometry from `sourceFile` when opening a project. If a source file is missing, generation fails with an explicit error (it does not silently drop the operation).

## Current implementation (M0 + CAM P1)

Real code lives in `src/Graphics`, `src/Gui`, `src/Main`, `src/Sim`, `src/ToolLib`, and `src/Cam`.

### `src/Graphics` — OCCT AIS rendering module (Qt-free)

Code vendored from [Mayo](https://github.com/fougue/mayo) `src/graphics` (BSD-2-Clause), plus a pruned `base/` dependency closure and vendored `3rdparty/` headers (Microsoft GSL, fmt, KDAB KDBindings). It builds a static lib `camx_graphics` (see `src/Graphics/CMakeLists.txt`) exposing `Mayo::GraphicsScene`, object drivers, and the graphics driver factory.

**Important OCCT linkage quirk:** OCCT's exported CMake targets are namespace-less (`TKernel`, `TKV3d`, …) and their `INTERFACE_LINK_LIBRARIES` hardcode paths that don't exist on this machine (`D:/OCCT/Components/.../freetype.lib`). Linking them by bare name (`target_link_libraries(... TKernel)`) still resolves to the imported target and reintroduces the broken path. `src/Graphics/CMakeLists.txt` therefore links each OCCT lib by **absolute `.lib` path** (`${OCCT_PREFIX}/win64/vc14/lib/TKernel.lib`), deriving the prefix from `OpenCASCADE_DIR`.

### `src/Gui` — QML UI + OCCT viewport

- `src/Gui/qml/*.qml` — the whole UI (window chrome, ribbon, browser/properties panels, status bar), compiled into `qml.qrc`.
- `WindowController.{h,cpp}`, `SystemTheme.{h,cpp}` — C++ bridge objects exposed to QML.
- `GraphicsViewport.{h,cpp}` — `QQuickFramebufferObject` hosting the OCCT AIS view (`V3d_View` + `GraphicsScene`), with the GL-state handoff (`initializeGlFramebufferObject` / `resetGlStateBeforeOcct` / `resetGlStateAfterOcct`) and mouse rotation/pan/zoom. OCCT types are hidden behind the `.cpp` (the header is OCCT-free). Registered to QML as `CAMX.Graphics.GraphicsViewport`.
- `qtopengl_utils.{h,cpp}` — Mayo's Qt GL helpers (`platformSetup`, `initializeGlFramebufferObject`, …).
- `src/Gui/qml/Viewport.qml` loads either `OccViewport.qml` (native OCCT viewport) or a `Canvas` placeholder, chosen by the `occAvailable` context property (set in `main.cpp`).
- **多模型导入 + 左侧树（模型/操作两页）**：`GraphicsViewport` 现在把每个导入文件当作一个独立模型累加显示（不再 `clearCurrentObjects` 替换）。渲染线程持权威 `std::vector<ModelEntry>`（每项 id/name/TopoDS_Shape/XCAF 文档/AIS 对象/visible），`rebuildFlatState()` 汇总可见模型对象（选中模型对象排最前，供显示/拾取回显）；导入请求走 `Input.importPaths` + 渲染线程 `std::deque<QString> m_importQueue` 逐文件后台读取（完成后经 QueuedConnection 的 `update()` 续下一个）。GUI 线程持 `QVariantList m_models` 镜像（`{id,name,visible,selected}`）经 `models`/`selectedModelId` 属性暴露给 QML。`ProjectPanel.qml` 分「模型」（动态列出模型、眼睛开关显示/隐藏、点击选中）与「操作」（工序/设置/结果占位树）两页。**顺序坑**：`addImportedModel` 必须先 `reportModelAdded` 再 `selectModelInternal`，否则 GUI 端会先收到「选中」事件而条目尚未登记，新模型在树里不高亮。

`src/Gui/CMakeLists.txt` builds static lib `camx_gui`; the OCCT files are added only when `CAMX_WITH_OCCT` is ON, and that block also defines `CAMX_HAS_OCCT` (used by `main.cpp` to conditionally register the viewport).

### `src/Main` — entry point

`main.cpp` calls `Mayo::QtOpenGlUtils::platformSetup(argc, argv)` (forces desktop OpenGL + shared GL contexts, before `QGuiApplication`), registers the `Theme` singleton and (when OCCT is on) the `GraphicsViewport` type, sets the `occAvailable` context property, and loads `qrc:/qml/Main.qml`.

### `src/ToolLib` — tool library kernel (Qt-free) + persistence

- Pure-C++ static lib `camx_toollib`: `Assembly` / `ToolParams` / `HolderParams` / `HolderSection` model, default-param factories (`defaultToolParams`, `defaultHolderParams`, `defaultSeeded`), assembly ops (`makeToolAssembly`, `attachHolder`), `normalize()`, and a self-contained JSON codec (`toJson` / `fromJson`).
- `src/Gui/ToolLibraryController.{h,cpp}` (Qt bridge) converts QML `QVariantList` ⇄ `ToolLibrary` and can persist a **global** tool library to `%APPDATA%/CAMX/CAMX/tool_library.json` via atomic `QSaveFile`; exposed to QML as `ToolLib`. The dialog's assembly list does **not** use that global store (see next bullet).
- QML `ToolLibraryDialog.qml`: the **assembly list is project data**, held by `CamxWindow.projectToolLibrary` (a per-window property; `.ccpj` save/open is not implemented in M0, so a new window = new empty project and closing the dialog within the same window keeps the data). `loadLibrary()` starts from that property (empty for a new window, no seeded demo data and no AppData load); `persist()` writes `equipNodes`/`equipSeq` back to it after structural changes/param commits, on hide, and on **确定**. Persistence is gated by `libraryLoaded`: the `visible: false` binding fires `onVisibleChanged` **during construction**, which would otherwise write an empty list before the load runs. `loadLibrary()` **and** the default-param factories (`defaultToolParams`/`defaultHolderParams`) deep-copy C++-produced values with `JSON.parse(JSON.stringify(...))`: nested QVariant maps/lists are read-only wrappers, so in-place edits (`holderParams.sections`, `toolParams.D`) would silently not stick (sections reverted to defaults after switching nodes or closing/reopening).
- Parameter panels write back **before** assigning their local model (`HolderParamsPanel.syncToParams(arr)` then `root.sections = arr`), because `onSectionsChanged` handlers refresh 3D and persist synchronously during the assignment.
- Drag & drop: each assembly node in the list has its own `DropArea` (`keys: ["application/x-camx-tool"]`) so dropping a tool/holder onto a node assembles it into **that** node (`dropOnNode`: tool→tool slot, holder→holder slot, replace if occupied, select node, refresh 3D, persist). Dropping on blank list space falls through to the outer `DropArea` (`addEquipNode` / `addHolder`). **Never mutate the Repeater model synchronously inside `onDropped`** — it re-enters drop delivery and corrupts sibling nodes; call `drop.accept(Qt.CopyAction)` first, then `Qt.callLater(...)`.
- 3D preview follows the selected node type: root row → `showAssembly` (tool + holder), tool child → tool only, holder child → holder only (`showToolModel`). Every selection path (tree click / drop / palette click) calls these explicitly — do **not** rely on `selectedKind`'s `onChanged` (same kind on different params would not fire and leave a stale model). `displayToolShape` also handles `holder_*` kinds.
- 3D preview OCCT lifecycle: hiding the dialog invalidates its GL context / FBO — reusing the old viewport after reopening leaves a frozen last frame (no rotation, no updates on selection/param change). Therefore the embedded `Loader` uses `active: dlg.visible`: closing the dialog destroys the native viewport, reopening rebuilds it, and `onLoaded` calls `refreshPreview()` to re-display the model for the current node.
- `HolderParamsPanel`'s two 2D drawings (white 剖切示意图 + dark blue profile view) are driven by `sections` (`buildGeometry`/`traceHalf`/`paintSchematic`/`paintProfile`): each section is a frustum (bottom Ø = D−B, top Ø = D, height L) with a fillet of radius R on the bottom circular edge, drawn with `arcTo`; they repaint automatically on any `sections` change.
- `ToolParamsPanel.qml` right column order: **刀具总长** (standalone `LT`, before it) → **刃部参数** (`D`/`LC`/`B`/`flutes`) → **非刃部参数** → **转速/进给** (`feed`/`speed`). 非刃部参数 is a 3-way radio driven by `ToolParams.mode` (**0=笔直** shows `DB` 刀杆直径; **1=台阶** shows `D1` 直径1/`L1` 长度1/`D2` 直径2/`L2` 长度2; **2=坐标化** shows a "暂未开发" placeholder box). `ToolParams` carries the stepped-shank fields `D1`/`L1`/`D2`/`L2`/`DB`/`LT`/`feed`/`speed`/`flutes`/`mode` through the whole pipeline (struct → JSON codec → `ToolLibraryController::toVariant`/`readToolParams` → QML). The left schematic `Canvas` repaints on `params` change / mode switch / field commit and draws a stepped-shank profile in 台阶 mode (fallback proportions when D1/L1/D2/L2 are 0, real values once filled); the 3D preview mirrors it: `makeBallMillParts` (in `GraphicsViewport.cpp`) builds a two-step silver shank (台阶段 `D1`/`L1` + 主杆段 `D2`/`L2`) via a single stepped revolve profile when `mode==1 && D1>0 && L1>0 && D2>0`, else the straight `DB` shank. Two QML gotchas fixed here: (1) mutating a JS object property (`root.params.mode = i`) is **not** observable to QML bindings — the mode drives radio highlight + field visibility, so a real `property int modeIndex` mirror is set alongside; (2) a `MouseArea { anchors.fill: parent }` placed directly inside a `Row` can fail to receive clicks — wrap the radio in an `Item` (fixed width) holding an inner `Row` + a `MouseArea` filling the `Item`.
- **「创建几何体」对话框**（AICAM → 插入 → 创建几何）：`CreateGeometryDialog.qml` 为无边框 `Window`（420×520，窗口级模态，`open()` 首次相对主窗口居中），参考 NX：类型下拉（`mill_planar` 等五类）→ 几何子类型四宫格（`MCS`/`WORKPIECE`/`MILL_AREA`/`MILL_BOUNDARY`，图标复用 `ToolIcon`，悬停 ToolTip 显示内部名）→ 位置（`GEOMETRY`）→ 名称（`系统名称` 只读自增 `MCS 1`/`MCS 2`…，`用户定义名称` 可编辑，留空回退系统名）→ 确定/应用/取消。`确定` 与 `应用` 都回调 `CamxWindow.createGeometryNode(node)`，区别仅是前者关闭对话框；节点存于窗口属性 `geometryNodes`（属项目数据，未接入 `.ccpj`），并在 `ProjectPanel`「操作」页的 **几何体 (Geometry)** 分组列出（`TreeRow` 显示 `用户定义名称 · 子类型`，空态提示「暂无几何体」）。`Ribbon.qml` 的 `创建几何` 分支改为 `target.openCreateGeometryDialog()`（原来只弹「暂未实现」提示）。
- **模块树与 ribbon 标签联动（无导向对话框）**：`CamxWindow.moduleTrees` 是预置的树形根节点平铺列表（每项 `{id, module, root, detail?, kind?}` 是一棵独立的树），**没有**「建模/加工/仿真」总根节点——原来的二级节点直接作为根节点，每个模块有多个不同根节点：CAD「导入模型/单位与精度/草图/特征/布尔运算」；CAM「导入模型/毛坯设置/刀具设置/几何体/加工程序/后处理与输出」；SIM「导入资源/毛坯设置/仿真参数/机床选择」。`Ribbon` 点击标签时发 `tabActivated(title)`，`CamxWindow.showProjectTreeForTab` 联动 `ProjectPanel`：CAD/CAM/SIM 切到「操作」页并按 `activeModule` 显示该模块全部根节点，文件切到「模型」页。`ProjectPanel`「操作」页只渲染 `moduleTrees`；`kind: "geometry"` 的「几何体」根节点下挂 `geometryNodes`（空时提示「暂无几何体」），`kind: "operations"` 的「加工程序」根节点下挂 `cam.operations`（含导入 APT 形成的刀路，保留选中、状态圆点与右键仿真菜单；空时提示「暂无工序」）。`TreeSection.hasContent` 决定表头前的展开图标（▾ 展开 / ▸ 收起）：默认按「可见且高度 > 0」的子项自动判断（Repeater 自身是高度为 0 的 Item，不能计入），但折叠后子项隐藏会导致自动判断丢失图标，因此 `ProjectPanel` 对「几何体 / 加工程序」根节点显式绑定 `hasContent: kind === "geometry" || kind === "operations"`。操作区树形图带树形结构线：`TreeSection` 在子项容器内画竖向主干（x = 8 + level·14 + 5，止于最后一个可见子项中线），`TreeRow`（level > 0）与 `ProjectPanel` 的工序行/空态提示各画一条水平分支（整行高度由自定义行自己维护）。

### `src/Cam` — CAM 内核（P1 三轴）

按《CAM 软件总体技术方案_仅 CAM 部分》分层，构建两个静态库（`src/Cam/CMakeLists.txt`）：

- **`camx_cam_core`**（纯 C++，无 Qt / 无 OCCT，GUI / MCP / headless 共用）：冻结的公共数据模型（`Core/cam_types.h`：`GeometryReference`/`GeometrySelection`/`MachiningRegion`/`CadModelRecord`/`WorkpieceDefinition`/`SetupRecord`）、`Tool/tool_definition`（含 `tool_bridge` 从 `src/ToolLib` 映射）、`Toolpath/*`（CL 段：直线/圆弧/螺旋/离散/B 样条，`ToolPose` 带 TCP + 刀轴，采样与长度）、`Operation/*`（工序、参数、类型注册）、`Kinematics/machine` + `three_axis`（工件坐标 CL → 三轴机床 XYZ）、`Postprocessor/*`（`GenericFanucPost`）、`Project/*`（JSON 编解码，`.ccpj` 的 CAM 部分）。
- **`camx_cam_geom`**（OCCT 几何服务层，界面无关）：`CadAdapter/*`（STEP/IGES/BRep 导入、拓扑索引、持久化命名——`GeometryId` 几何签名，`runtimeIndex` 写盘恒为 -1）、`Geometry/*`（平面区域/环、布尔/偏置、扫描线、Z 层截面、孔识别）、`Strategies/*`（`mill_planar` 面铣/轮廓/腔铣，`mill_contour` 等高，`hole_making` 钻孔固定循环，`region_resolver` 区域解析）、`Operation/operation_manager`、`CamSession`。

`CamSession`（`src/Cam/CamSession.{h,cpp}`）：持有 `CamProject` + 运行期 `CadModel` map。`importModelFile` 懒加载并把首个模型写入 `workpiece.partModelId` / 毛坯包围盒、补默认 `Setup 1 (G54)`；`generateOperation` 在模型未加载时按 `sourceFile` 重新导入（`ensureModel`），文件缺失返回明确错误；另有 `generateAll`、`saveProject`/`loadProject`、`exportNc`/`exportNcFile`。区域解析 `resolveOperationRegion` 依次尝试 `regions.front()` 的 floors → boundaries → walls；都没有时回退到水平平面，且按工序类型选默认面：面铣→最高水平面（工件顶面）、腔铣→低于顶面的最高水平面（型腔底面）、其他铣削→面积最大平面；`diagnostic` 说明回退原因。**默认工艺参数由 GUI 补齐，不在内核**：`CamController::applyModelDefaults` 设 `topZ=包围盒 max.z`、`bottomZ=min.z`、`safeZ=top+10`、`clearanceZ=top+20`、`stepover=0.5·D`（headless 调用者需自己填；内核把 0 当作「未指定」）。

**NC 程序头坑：** `GenericFanucPost` 每条刀路输出 `O0001`、`(<programName>)`、`(CAMX CAM generic fanuc post)`，程序号逐条递增。`CamSession::sanitizedProgramName` 只保留 ASCII 字母/数字/下划线，空则回退 `CAMX`——中文工序名（如 `面铣-往复 1`）若保留 `-` 会在注释里出现 `(-1)`，看起来像负数；改动命名逻辑时保持该不变量。

GUI 桥与交互：

- `src/Gui/CamController.{h,cpp}`：`CamSession` 的 Qt 桥，在 `main.cpp` 注册为 `CAMX.Cam 1.0 CamController`。每个文档窗口一个（`OccViewport.qml` 在 OCCT `Loader` 内实例化），经 `Viewport.cam` 暴露。属性：`models`、`operations`、`currentOperationId`、`currentOperation`（当前工序完整参数表）、`toolpathGeometry`（折线 `{rapid, points:[[x,y,z]…]}`）、`status`。方法：`importModel`、`addOperation(typeIndex)`、`removeCurrentOperation`、`selectOperation`、`applyParameters`、`generateWithParameters`、`generateCurrent`、`generateAll`、`saveProject`、`openProject`、`exportNc`。
- 工序类型序号（QML/Ribbon 共用）：0 面铣-往复、1 面铣-单向、2 面铣-中间、3 平面轮廓、4 腔铣、5 型腔分层粗加工、6 等高精加工、7 钻孔、8 深孔钻。**AICAM 标签页只有三个组：插入、推荐工序、工序列表**（工具名与 `docs/加工策略.md` 小节标题逐字一致）。插入 = 创建几何/创建工序；推荐工序 = 已实现（可生成）的 9 个工序：面铣-往复、面铣-单向、面铣-中间刀路、2D线框平面轮廓、腔铣、型腔铣、深度轮廓铣-陡峭、钻孔、钻深孔。工序列表组不显示「工序列表」字样，组标题（底部居中）直接是当前分类名——平面加工（mill_planar，14）、轮廓加工（mill_contour，19）、孔加工（hole_making，16）、多轴加工（mill_multi_axis，11）、叶轮与叶盘（mill_multi_blade，13）；组右下角有一个只有 ▾、无边框底色的 14×14 标签（看起来就是标题旁的小箭头），点击后菜单右缘对齐标签右缘、在标签下方弹出五类菜单，选中后调 `ribbon.selectStrategyCategory(index)`；`tabs` 里的 AICAM `groups` 由 `ribbon.aicamGroups()` 求值，因此改 `strategyCategory` 会通过绑定重算整页组数据。`Ribbon.qml` 的 `camOperationType(text)` 把已实现的工具映射到上述序号（创建工序/面铣-往复→0、面铣-单向→1、面铣-中间刀路→2、2D线框平面轮廓→3、腔铣→4、型腔铣→5、深度轮廓铣-陡峭→6、钻孔→7、钻深孔→8）；`isPendingCamAction(text)` 列出五类里内核尚未实现的工具，点击时弹「工序尚未实现」提示；创建几何目前弹「暂未实现」提示。`CamxWindow.qml` 提供 `createCamOperation`/`generateCamOperation`/`removeCamOperation`/`saveCamProject`/`openCamProject`/`exportCamNc`。
- `RibbonPage.qml` 的工具组 `Row` 放在横向 `Flickable` 里：内容超宽时可拖动 / 滚轮 / 滚动条横向滚动（`ScrollBar.AsNeeded`，溢出时为底部滚动条留 10px），不超宽时与原来的静态布局一致。`RibbonGroup.qml` 支持 `rows: 2`（数据项里的 `rows` 由 `RibbonPage.qml` 透传）：按钮用 `Grid` 按 `columns = ceil(actions.length / rows)` 排两行、`topMargin` 6（单行为 16），用于缩短超长工具组的横向占用。`RibbonGroup` 还支持 `cornerOptions`/`cornerSelected`（由 `RibbonPage.qml` 透传）：非空时在组右下角显示分类切换按钮，弹出白色 `Popup` 菜单并调用 `host.selectStrategyCategory(index)`；`RibbonGroup.qml` 使用了 `Popup`/`ToolTip`，必须 `import QtQuick.Controls`（漏掉会整体加载失败「Popup is not a type」）。
- `ProjectPanel.qml` 的「操作」页列出 `cam.operations`；`CamOperationPanel.qml` 悬浮在视口右侧，字段由 `cam.currentOperation` 动态生成（钻孔/铣削两套），底部「生成刀路」调 `generateWithParameters`、「导出 NC」发 `exportNcRequested`。关闭面板只置 `dismissed`，切换工序时会重新展开。
- 刀路显示：`CamController::rebuildToolpath` 把 CL 几何离散为折线（圆弧/螺旋按 ~0.75 mm 弦长采样，B 样条求值），连续同类型（快速/切削）段合并为一条折线。**Qt 6 坑**：向 `QVariantList` 追加点时不能 `append(QVariantList)`（该重载会把点摊平成 3 个 double），必须 `append(QVariant(pointVariant))`。`GraphicsViewport::displayToolpath` 为切削/快速各建一个 `AIS_Shape` 线框（切削蓝色宽 2.2，快速浅灰宽 1.0），置于 `Graphic3d_ZLayerId_Topmost`（独立深度缓冲）——否则与工件顶面共面的面铣刀路会 z-fighting 被面片遮住。
- 打开项目时先 `Viewport.clearModels()` 再按 `cam.models[i].path` 重新导入几何；CAM 会话本身从项目 JSON 恢复工序与已生成刀路。模型 `sourceFile` 为 UTF-8 路径，导入 URL 需转 `file:///` 并把反斜杠换成 `/`。

范围/限制（P1，方案 §13）：三轴；本视口只做 CAD 选择与刀路显示，不做材料去除仿真（那属于 `src/Sim`）。GUI 目前**没有**交互式选面/边界并写回 `operation.regions` 的入口——区域由上述类型感知回退自动决定（`resolveOperationRegion`）；数据结构已支持多区域，但策略只用 `regions.front()`。工序使用默认 D10 刀具（参数面板可改直径/进给/转速），尚未与刀具库的装配选择打通。平行/环绕/清根等策略仍是 UI 占位。

测试：`tests/cam/test_cam_core`（无 OCCT）与 `tests/cam/test_cam_geometry`（OCCT）覆盖公共模型/JSON、平面区域、扫描线、偏置、Z 层截面、孔识别、各策略、区域回退、项目保存/重开与 NC 输出。

### Stale/orphaned files (do not touch unless resurrecting them)

`src/Gui/` still contains pre-QML Widgets-era files that are **not compiled** (not listed in `src/Gui/CMakeLists.txt`): `MainWindow.{h,cpp}`, `Style.{h,cpp}`, `ViewportWidget.{h,cpp}`, `ViewCubeWidget.{h,cpp}`, `ApplicationBar.{h,cpp}`, `BrowserPanel.{h,cpp}`, `PropertiesPanel.{h,cpp}`, `RibbonBar.{h,cpp}`. They reference `QMainWindow`/`QWidget` and are superseded by the QML UI.

### Build wiring (top-down)

- Root `CMakeLists.txt`: C++17, `CMAKE_AUTOMOC/AUTORCC/AUTOUIC ON`, `find_package(Qt6 REQUIRED COMPONENTS Quick QuickControls2 QuickLayouts OpenGL)`, options `CAMX_WITH_OCCT` (default **ON**) / `CAMX_BUILD_TESTS` (default `OFF`), `find_package(OpenCASCADE)` when OCCT is on, then `add_subdirectory(src)`.
- `src/CMakeLists.txt`: `add_subdirectory(Graphics)` (only if OCCT), then `Sim`, `ToolLib`, `Cam`, `Gui`, `Main`.
- `src/Graphics/CMakeLists.txt`: static lib `camx_graphics` (globbed `*.cpp` + `base/*.cpp` + vendored `fmt/src/format.cc`), OCCT linked by absolute path (see above).
- `src/Cam/CMakeLists.txt`: `camx_cam_core` (always) and `camx_cam_geom` (only when OCCT); the latter links OCCT libs by absolute path the same way as `Graphics`.
- `src/Gui/CMakeLists.txt`: static lib `camx_gui` linking `Qt6::Quick/QuickControls2/QuickLayouts/OpenGL` (+ `camx_graphics` and `camx_cam_geom` only when OCCT; `camx_cam_core` arrives transitively), include root `src/..`. `CamController` is compiled only in the OCCT block.
- `src/Main/CMakeLists.txt`: `CAMX` executable (`WIN32_EXECUTABLE TRUE`) linking `camx_gui`.

**Include convention:** headers are rooted at `src/`, so inside `src/` you write `#include "Gui/MainWindow.h"` (not `#include "MainWindow.h"`), `#include "Graphics/graphics_scene.h"`, `#include "Graphics/base/occ_handle.h"`. This comes from `target_include_directories(<lib> PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)` on each lib and is used throughout. `src/3rdparty` is on the include path for `<gsl/span>`, `<fmt/format.h>`, `<kdbindings/signal.h>`. When adding new modules, keep this `src/`-rooted convention consistent.
