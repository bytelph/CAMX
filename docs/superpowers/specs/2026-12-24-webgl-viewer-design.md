# 浏览器 WebGL2 3D 视口（WebView）设计

## 意图与原因

现有 GUI 的 3D 视口由 Qt Quick + OpenCASCADE（AIS）渲染，功能完整。现在要用**原生
WebGL2 + 手写 GLSL ES 3.00** 另做一个 HTML 3D 窗口，在浏览器中独立打开，显示与 Qt
视口**相同的场景与仿真过程**，以便对比两套渲染效果，并为后续 Web 化 3D 渲染器探路。

HTML 页面不自己算仿真，也不重写仿真内核：它通过本机回环上的轻量服务，从 CAMX 进程
实时接收已有的显示数据（与 `GraphicsViewport` 收到的完全一致），在浏览器里用 WebGL2
重放。Qt/OCCT 视口保持不动，两边可同时打开、同步观察同一场仿真。

## 目标 / 非目标 / 反目标

### 目标

1. 浏览器打开 `http://127.0.0.1:<端口>/`，得到全窗口 3D 视口；纯原生 WebGL2 API，
   着色器全部手写 GLSL ES 3.00，无任何第三方 JS/WebGL 库、无构建步骤。
2. 场景层与 Qt 视口一致：
   - 导入模型（CAMX 导入的 STL/OBJ/PLY/STEP/IGES/BRep 镜像过来）；
   - 普通切削仿真：分页毛坯（毛坯色/切削色）、运动刀具、半透明扫掠体；
   - 机床仿真：机床部件（逐部件颜色/材质/透明度/可见性/世界矩阵）、机床刀具、
     毛坯、理论工件、门（由部件矩阵驱动）；
   - 视图网格、原点坐标轴、视图立方体。
3. 显示与交互与 Qt 视口一致：
   - 8 种显示模式（线框 / 消隐 / 着色 / 着色+边 / 网格线框 / 网格着色 / 网格实体 /
     网格收缩）；
   - 仿真毛坯「哑光 / 光滑着色」切换；背景 `#f3f3f3`；
   - 相机：左键旋转、右键平移、中键框选放大、滚轮缩放、适配视图（含首帧自动适配）、
     视图立方体点击切换视角（OutExpo 缓动动画）；
   - 拾取模式（无/体/面/边/点）、悬停/点击高亮（青色）、状态栏世界坐标；
     毛坯分块悬停高亮。
4. 仿真过程实时镜像与操控：
   - 仿真状态（状态文本、进度、当前步/总步、已用/剩余时间、可拖动时间轴、播放中、
     倍速、最终仅显示、导出状态等）实时同步；
   - 浏览器内可播放/暂停/拖动时间轴/调速、切换显示开关（刀具、毛坯、扫掠体、
     光滑着色、机床外壳、机床刀具、机床毛坯、理论工件、开门）；
   - 普通仿真与机床仿真共用同一时间轴（与 Qt 的 `SimulationController` 一致），
     机床运动跟随 `displayStep`。
5. 与 Qt 视口同时运行时不拖慢 Qt：镜像不改变控制器/渲染器行为；重编码在独立线程。
6. 本地启动入口：CAMX 功能区「视图」增加「网页 3D」按钮，启动本机服务并打开默认浏览器。

### 非目标（本设计不做）

- 用 HTML 替代 OCCT 视口或改动 OCCT 渲染路径；
- 在浏览器里重做 CAMX 的编辑类 UI（功能区、项目树、刀具库对话框、参数面板）；
- 在浏览器里触发导入/导出、启动新的仿真或 NC 程序（启动仍由 Qt 完成；浏览器只镜像
  和操控正在进行的仿真/显示状态）；
- 同框对比的「双视口」（Qt 右侧 `normalViewport`）：HTML 单视口镜像主视口
  `mainViewport` 的数据；
- 刀具库对话框里的 3D 预览窗口（独立 `previewMode` 视口）；
- 认证/权限体系、远程访问；只监听 `127.0.0.1`；
- 在 JS 中做 STEP/IGES 解析或重写仿真内核/网格化简。

### 反目标

- 引入 three.js / babylon.js / 任何 JS 框架或打包工具；
- 改仿真内核行为、改 OCCT 视口输出、让镜像路径阻塞 Qt GUI 线程；
- 在 JS 中复制仿真算法（Tri-Dexel、刀具位姿、机床运动学、时间轴调度等）；
- 让两条窗口各自维护一份「真相」导致状态分叉：所有状态变更只能在 CAMX C++ 侧发生。

## 约束

- Qt 6.8.3（`D:/Qt/6.8.3/msvc2022_64`）**没有** WebEngine / WebSockets / HttpServer
  模块；有 `Qt6::Network`（`QTcpServer` / `QTcpSocket`）。服务端用 `QTcpServer` 手写
  最小 HTTP/1.1 + WebSocket（RFC 6455 子集）。
- Windows + MSVC，UTF-8 源码（`/utf-8`），C++17；include 以 `src/` 为根。
- 仿真显示数据全部经 `GraphicsViewport` 的公开方法在 GUI 线程进入渲染器；镜像从同一
  入口旁路获取，不修改 `SimulationController` / `MachineSimulationController` 调用顺序。
- 坐标/矩阵约定与 `camx::sim::Mat4` 一致：右手系、列主序（GLSL `mat4` 约定）、单位 mm。

## 方案选择

考虑过三条路（用户已选方案 1）：

1. **独立浏览器窗口 + CAMX 本地数据桥（选定）**：C++ 内核不变，旁路镜像显示数据到本机
   WebSocket，HTML 用 WebGL2 渲染并回发控制命令。能显示真实仿真过程，且与 Qt 同一份
   数据/状态。
2. 纯前端 JS 重写简化仿真：只能做演示级，与 Qt 功能不一致。
3. 离线导出 + HTML 回放：非实时，需要导出步骤。

---

## 总体架构

```
 CAMX (Qt 进程)                                     浏览器 (127.0.0.1)
┌────────────────────────────────────────┐          ┌──────────────────────────────┐
│ SimulationController / MachineSim...   │          │ index.html + JS + CSS        │
│   │ viewport->xxx(...)  (GUI 线程)      │          │  ├ protocol.js  (WS 解码)    │
│   ▼                                    │          │  ├ scene.js     (场景层)     │
│ GraphicsViewport ──(原路径)──► OCCT    │          │  ├ gl/ shaders (GLSL ES300)  │
│   │                                    │          │  ├ camera.js / picking.js    │
│   └─► ViewportFeed (新增旁路接口)       │          │  ├ viewcube / grid / axes    │
│          ▼                             │   HTTP   │  └ ui.js  (仿真/显示面板)     │
│   WebBridge (状态缓存 + 编码 + 命令分发) ├─────────►│                              │
│          ▼                             │   WS     │                              │
│   WebServer (QTcpServer: 静态资源+WS)   │◄────────►│                              │
└────────────────────────────────────────┘          └──────────────────────────────┘
```

### 新增模块 `src/WebView`（Qt 库 `camx_webview`）

- 依赖 `Qt6::Core`、`Qt6::Network`、`camx_gui`（使用控制器/视口类型）、`camx_sim`。
- 由 `src/Main` 链接并 `qmlRegisterType<WebBridge>("CAMX.WebView", 1, 0, "WebBridge")`。
- 文件：
  - `src/Gui/ViewportFeed.h` — 纯虚旁路接口 + `MachinePartMesh` 结构（从
    `GraphicsViewport.h` 移入，`GraphicsViewport.h` 继续包含之，保持对外兼容）。
  - `src/WebView/web_server.{h,cpp}` — HTTP 静态资源 + WebSocket 服务端。
  - `src/WebView/web_bridge.{h,cpp}` — QML 可见对象、`ViewportFeed` 实现、状态缓存、
    命令分发、协议编码。
  - `src/WebView/web_encoder.{h,cpp}` — 后台编码线程（网格→二进制帧）。
  - `src/WebView/web_protocol.h` — 消息类型/字段常量与二进制布局说明。
  - `src/WebView/webviewer.qrc` — 把 `web/viewer/**` 打入资源，`:/web/...` 提供。
- 前端源码放仓库根 `web/viewer/`（`index.html`、`css/`、`js/`、`shaders/`），便于
  直接用浏览器/编辑器查看；运行时由 qrc 提供，不依赖工作目录。

### 旁路接口 `ViewportFeed`

`GraphicsViewport` 新增 `void setFeed(ViewportFeed* feed)`（GUI 线程；可由 WebBridge
调用）。`ViewportFeed` 方法逐一对应 `GraphicsViewport` 现有的数据输入方法，参数类型
相同（`camx::sim::TriMesh` / `ChunkPageMesh` / `ToolPose` / `Mat4` / `MachinePartMesh`）：

- 普通仿真：`simulationSetStockReferenceMesh`、`simulationBegin`（首帧单网格）、
  `simulationShowWorkpiece`、`simulationSetPages`、`simulationShowPages`、
  `simulationRemovePages`、`simulationSetToolMesh`、`simulationShowTool`、
  `simulationSetToolVisible`、`simulationSetSweptVolume`、`simulationClearSweptVolume`、
  `simulationSetStockPose`、`simulationSetStockVisible`、`simulationClear`；
- 机床：`machineSetParts`、`machineSetPartTransforms`、`machineSetVisibility`、
  `machineSetToolMesh`、`machineSetToolPose`、`machineSetToolVisible`、
  `machineSetStockMesh`、`machineSetStockPose`、`machineSetStockVisible`、
  `machineSetWorkpieceMesh`、`machineSetWorkpiecePose`、`machineSetWorkpieceVisible`、
  `machineClear`；
- 导入模型：`modelMeshChanged(shared_ptr<const TriMesh>)`、`modelCleared()`（由渲染线程
  提取三角化后经 GUI 线程写回，见阶段 D）。

`GraphicsViewport` 在每个对应方法里把数据原样转给 feed（shared_ptr 共享、不拷贝大网格），
再走原有 `m_input` 入队路径；feed 为空时零开销。**feed 槽函数必须快速返回**：只拷贝
shared_ptr/小对象入队，不做编码或网络 IO。

显示配置不放进 feed：WebBridge 直接连接 `GraphicsViewport` 的现有信号
（`displayModeChanged`、`gridVisibleChanged`、`originVisibleChanged`、
`simulationSmoothShadingChanged`、`previewModeChanged`）并读属性。

### WebBridge（`src/WebView/web_bridge.*`）

QML 类型（`CAMX.WebView 1.0 WebBridge`），在 `CamxWindow.qml` 中随窗口常驻：

- 属性：`viewport: GraphicsViewport*`、`simulation: SimulationController*`、
  `machineSimulation: MachineSimulationController*`；只读状态 `listening`、`url`、
  `port`、`clientCount`、`lastError`。
- 生命周期：**启动即挂接**（`viewport` 绑定变化时重新挂接 feed）。即使服务尚未启动也
  持续缓存场景数据，因此「先跑仿真、后点网页 3D」或刷新浏览器重连都能拿到完整当前状态。
- `Q_INVOKABLE start()` / `stop()` / `openInBrowser()`（`QDesktopServices::openUrl(url)`）；
  `toggle()` 供功能区按钮使用：未监听则 `start()` 并打开浏览器，已监听则直接打开浏览器。
- 状态缓存（late-join 快照）：
  - 普通仿真：`stockReference`、`stockBounds`、`pages: map<ChunkCoord, PageEntry
    {shared_ptr<const TriMesh>, surface 分类结果}>`、`toolMesh`、`toolPose`、`sweptMesh`、
    `stockPose`、各可见性开关、`smoothShading`；
  - 机床：`parts`（每个含网格、材质、颜色、透明度）、`transforms`、`visibility`、
    机床刀具/毛坯/工件网格与位姿、各开关；
  - 导入模型：三角网格与显示模式；
  - 状态对象：`simState`、`machineState` 字段（见协议）。
- 连接控制器信号（`runningChanged`、`statusChanged`、`progressChanged`、
  `displayStepChanged`、`totalStepsChanged`、`scrubEnabledChanged`、`elapsedSecondsChanged`、
  `remainingSecondsChanged`、`timelinePlayingChanged`、`playbackSpeedChanged`、
  `showToolChanged`、`showStockChanged`、`showSweptVolumeChanged`、`stockVisibleChanged`、
  `machineNameChanged`、`machineInfoChanged`、`busyChanged`、`showEnclosureChanged`、
  `showWorkpieceChanged`、`doorOpenChanged`、`machineVisibleChanged` 等）→ 合并为每轮事件
  循环最多发一条 `sim.state` / `machine.state` 文本消息（去抖合并）。
- 命令执行：收到客户端 JSON 后**在 GUI 线程**直接调用现有公开方法（与 QML 调用等价）：
  - 仿真：`SimulationController::toggleTimelinePlayback()`、`playTimeline()`、
    `pauseTimeline()`、`seek(int)`、`setPlaybackSpeed(double)`、`setShowTool(bool)`、
    `setStockVisible(bool)`、`setShowSweptVolume(bool)`；`GraphicsViewport::setSimulationSmoothShading(bool)`。
  - 机床：`MachineSimulationController::setShowEnclosure`、`setShowTool`、`setShowStock`、
    `setShowWorkpiece`、`setDoorOpen`、`setMachineVisible`。
  - 非法/越界值钳制或忽略并回 `error` 文本消息；命令不改变「谁在发起」的语义，控制器
    信号再驱动状态广播（单一真相在 C++）。
- 单视口：只镜像 `mainViewport.gfxViewport`；不接 `normalViewport`。

### WebServer（`src/WebView/web_server.*`）

- `QTcpServer` 只绑定 `QHostAddress::LocalHost`；首选端口 `17650`，被占用时顺延尝试
  `17651..17660`，都失败则报告 `lastError`（QML toast）且 `listening=false`。
- HTTP/1.1 子集：`GET /` → `:/web/index.html`；`GET /<path>` → qrc 资源（路径规范化、
  禁止 `..`；按扩展名给 Content-Type：html/js/css/json/png；`Cache-Control: no-store`
  便于开发刷新）；其他方法/路径返回 404/405。无需分块、gzip、keep-alive 复杂逻辑。
- `GET /ws`（带 `Upgrade: websocket`）→ RFC 6455 握手（`Sec-WebSocket-Accept` 用
  `QCryptographicHash::Sha1` + Base64）。帧编解码支持：
  - 客户端→服务端：要求掩码；支持 text/binary/continuation/ping/pong/close；
  - 服务端→客户端：不掩码、单帧发送（不分片），长度编码 7bit/16bit/64bit；
  - 单消息上限 256 MB；超限或协议错误则关闭该连接；定期 ping 保活可选。
- 多客户端：广播给所有已连接客户端；新连接建立后立即请求 WebBridge 发送完整快照。
- 发送队列与背压：每个客户端有发送缓冲上限（默认 32 MB）。状态/位姿/矩阵等
  「最新值覆盖型」消息在积压时合并（只保留最新）；结构性网格消息不丢弃，若积压超限则
  标记该客户端 `needsResync`，缓冲排空后由 WebBridge 重发全量快照（最坏情况清空队列
  直接重发快照）。简单实现即可，不追求慢客户端不丢帧。

### 编码线程

`WebEncoder` 持有 `QThread` 与 FIFO 队列：`WebBridge` 把 `{shared_ptr<const TriMesh>,
元数据}` 等任务入队；线程把网格序列化为二进制帧（JSON 头 + 顶点/索引/矩阵 blob），
完成后 `QMetaObject::invokeMethod` 回到 GUI 线程交给 `WebServer` 写入 QTcpSocket。
单线程 FIFO 保证消息顺序；状态文本消息体积小，在 GUI 线程直接编码发送。
测试/调试期间可通过简单开关退回同步编码（不作为用户配置项）。

### 启动入口与 QML 接线

- `CamxWindow.qml` 实例化：

  ```qml
  WebBridge {
      id: webBridge
      viewport: mainViewport.gfxViewport
      simulation: simulation
      machineSimulation: machineSim
  }
  ```

- `Ribbon.qml`「视图」页新增按钮「网页 3D」（`onClicked: webBridge.toggle()`）。
- `main.cpp` 注册类型；`Main`/根 CMake 增加 `Qt6::Network` 与 `camx_webview`。

---

## 协议（`web_protocol.h`）

所有数据小端；数字为 float32（几何/矩阵）、uint32（索引）、JSON 为 UTF-8。

### 帧格式

- **文本帧**：JSON 对象，`{"t":"<type>", ...}`，用于状态、开关、清空、命令、错误。
- **二进制帧**：`u32 jsonLen | JSON 头(utf8) | 若干 blob`。JSON 头含 `"t"` 与
  `"blobs":[{"off":<相对 blob 区字节偏移>,"len":<字节数>}, ...]`，blob 区从 JSON 结束处
  开始，各 blob 4 字节对齐。网格/矩阵都走二进制帧，浏览器用 `DataView` 直接建
  `Float32Array`/`Uint32Array`，避免 base64/JSON 膨胀。

### 网格描述（JSON 头内 `meshes` 数组项）

```
{ "v": <blob 序号>,          // Float32 x3 × vertexCount 顶点位置（对象局部/世界，随消息而定）
  "groups": [ { "name": "default"|"stock"|"cut", "i": <blob 序号> } ],
  "vertexCount": N, "bounds": [minx,miny,minz,maxx,maxy,maxz] }
```

- 顶点不复制：`sim.pages` 一个页面共用一份顶点，`stock`/`cut` 各一个索引组（对应 Qt
  把同一 `vertices` 分别配 stock/cut 三角形）；普通网格只有一个 `default` 索引组。
- 法线不进协议。浏览器按 `GraphicsMeshDataSource` 的同一规则按需计算每角点法线：
  位置焊接量化 `tol = max(1e-5, diag*2e-6)`，仅合并面法线点积 `>= 0.55` 的相邻面，
  面积加权平均；无邻接时退回面法线；`default` 组按组内面计算。平面着色直接用法线
  着色器 `dFdx/dFdy` 或面法线。
- 矩阵为列主序 Float32[16]（blob 或 JSON 数组；位姿/变换用 blob）。

### 服务端 → 客户端消息

| 消息 | 形式 | 内容 |
|---|---|---|
| `hello` | 文本 | `{protocol:1, version, camxVersion?}`，连接后第一条 |
| `view.config` | 文本 | `{background:[r,g,b], displayMode, isMeshModel, gridVisible, originVisible, simSmoothShading, previewMode}`；`displayMode` 为 Qt 回写的**生效**模式，`isMeshModel` 决定浏览器下拉框只亮显适用的 4 项（形状 0–3 / 网格 4–7） |
| `model.set` | 二进制 | `{meshes:[...]}`；`model.clear` 文本 |
| `sim.stockRef` | 二进制 | `{mesh}` 或 `{mesh:null}` |
| `sim.pages.set` | 二进制 | `{stockBounds:[min,max], fit:bool, pages:[{key:[x,y,z], mesh}]}` |
| `sim.pages.upsert` | 二进制 | `{pages:[{key, mesh}]}` |
| `sim.pages.remove` | 文本 | `{keys:[[x,y,z],...]}` |
| `sim.clear` | 文本 | 清空普通仿真全部对象（毛坯/刀具/扫掠体） |
| `sim.tool.mesh` | 二进制 | `{mesh}`；`sim.tool.pose` 二进制 `{local:[16f]}`（`translation(tip)*rotation(+Z→axis)`，与 Qt 同式）；`sim.tool.visible` 文本 `{on}` |
| `sim.swept.set` | 二进制 | `{mesh}`；`sim.swept.clear` 文本 |
| `sim.stock.pose` | 二进制 | `{m:[16f]}`；`sim.stock.visible` 文本 `{on}`；`sim.smooth` 文本 `{on}` |
| `machine.parts.set` | 二进制 | `{parts:[{id, color:[r,g,b], transparency, ambient, diffuse, specular, shininess, visible, mesh\|null}], transforms:[16f×n]?}` |
| `machine.parts.transforms` | 二进制 | `{m:[16f × n]}`（n 与 parts 同序） |
| `machine.parts.visible` | 文本 | `{visible:[bool × n]}` |
| `machine.clear` | 文本 | |
| `machine.tool.mesh/pose/visible`、`machine.stock.mesh/pose/visible`、`machine.workpiece.mesh/pose/visible` | 网格为二进制、pose 二进制 `{m:[16f]}`、visible 文本 `{on}` | 与 Qt 对应方法同语义 |
| `sim.state` | 文本 | 普通仿真状态全集（见下） |
| `machine.state` | 文本 | 机床状态全集（见下） |
| `error` | 文本 | `{message}` |

`sim.state` 字段：`running, status, progress, currentStep, totalSteps, displayStep,
scrubEnabled, elapsedSeconds, remainingSeconds, timelinePlaying, playbackSpeed,
showSweptVolume, showTool, stockVisible, dexelStep, finalOnly, threeAxisModel,
exportBusy, exportReady, exportStatus`。

`machine.state` 字段：`status, machineName, machineInfo, busy, displayStep, totalSteps,
scrubEnabled, timelinePlaying, playbackSpeed, showEnclosure, showTool, showStock,
showWorkpiece, doorOpen, machineVisible`。

快照顺序（客户端连接时）：`hello` → `view.config` → 场景全量（model、sim.stockRef、
sim.pages.set、tool/swept/stock、machine.parts.set + transforms + visibility + tool/stock/
workpiece、state 文本）。之后只发增量。客户端收到 `hello` 先清空本地场景再消费后续消息。

### 客户端 → 服务端（全部文本 JSON `{"cmd":"...", ...}`）

- `sim.toggleTimeline`、`sim.playTimeline`、`sim.pauseTimeline`、`sim.seek {step}`、
  `sim.setSpeed {speed}`、`sim.setShowTool {on}`、`sim.setStockVisible {on}`、
  `sim.setSweptVolume {on}`、`sim.setSmoothShading {on}`；
- `machine.setShowEnclosure {on}`、`machine.setShowTool {on}`、`machine.setShowStock {on}`、
  `machine.setShowWorkpiece {on}`、`machine.setDoorOpen {on}`、`machine.setMachineVisible {on}`；
- `view.setDisplayMode {mode}`、`view.setGridVisible {on}`、`view.setOriginVisible {on}`：
  调用 `GraphicsViewport::setDisplayMode/setGridVisible/setOriginVisible`，与 Qt 视口
  **双向同步**（单一真相在 C++；Qt 侧改动同样经 `view.config` 广播回浏览器）。
  不适用于当前模型类型的显示模式被忽略，C++ 回写的生效模式再广播回来。
- 服务端对每条命令回 `{"t":"ack","cmd":...}` 或 `{"t":"error",...}`（可选，调试用）。

MPC（浏览器本地状态，不回传）：相机、拾取模式、视图立方体、适配视图、框选放大、
本地 STL 查看。网格/坐标系/显示模式/光滑着色是共享状态，浏览器只发命令、以 C++ 广播
的 `view.config` 为准（避免后到的广播覆盖本地状态导致两个窗口不一致）。

---

## 前端设计（`web/viewer/`）

### 文件

- `index.html` — canvas + 覆盖层 DOM（连接/错误提示、仿真面板、显示工具栏、状态栏、`<noscript>`/WebGL2 不可用提示）。
- `css/style.css`
- `js/main.js` — 启动、WebSocket 连接/重连（指数退避）、消息分发、rAF 渲染循环（有脏标记或动画时重绘）。
- `js/protocol.js` — 文本/二进制帧解析、快照/增量应用顺序。
- `js/math.js` — vec3/mat4/quat、列主序矩阵、射线、AABB。
- `js/gl.js` — WebGL2 初始化（`antialias:true`, `depth:true`, `alpha:false`）、着色器编译/链接/错误提示、VAO/VBO/UBO、DPR resize。
- `js/shaders.js` — 手写 GLSL ES 3.00 源码（`#version 300 es`，`precision highp float`）：
  - `mesh`：顶点 position/normal（可切换光滑/平面）+ 材质 uniform（ambient/diffuse/specular/shininess/transparency/color）+ model/viewProj/normalMat + `gl_FrontFacing` 双面翻转；平面模式用 `dFdx/dFdy` 求面法线；可选高亮（青色 tint / 描边着色）。
  - `line`：边/轴线/网格线（屏幕空间线宽用屏幕对齐三角条或 `gl.LINES` + uniform 宽度；消隐/线框用）。
  - `grid`：XY 平面 10 mm 网格（范围 1000×1000 mm，随距离淡出），与 OCCT 矩形网格对应。
  - `shrink` 通过顶点属性（每三角形质心）在 mesh 顶点着色器内做收缩，不额外写几何着色器。
  - `viewcube`：正方体 + 轴向面标签纹理（Canvas2D 只用来生成文字图集，渲染仍走 WebGL2）。
- `js/mesh.js` — `GpuMesh`：从协议描述建 VBO/IBO（按 index group 建子网格），按需计算光滑法线/边索引/面质心，记录 bounds；引用计数与 `dispose()`。
- `js/scene.js` — 场景存储：`model`、`stockRef`、`pages`、`simTool`、`swept`、`machineParts`、`machineTool`、`machineStock`、`machineWorkpiece`；每个条目有变换、可见性、材质、层（opaque / transparent / topmost）。毛坯 stock/cut 分类在 C++ 完成（见下），前端不再判断。
- `js/camera.js` — 轨道相机（target + 球坐标/距离，透视 FOV 45°，Z-up）；`fitAll(bounds)`；视图立方体朝向；OutExpo 1 s 预设视角/框选放大动画；屏幕射线。
- `js/picking.js` — 射线-AABB 粗筛 + 射线-三角形（Möller–Trumbore）精确拾取；体/面/边/点模式；命中点世界坐标；选中高亮；毛坯分块悬停高亮（按页/分块 AABB 近似）。
- `js/viewcube.js` / `js/gizmo.js` — 视图立方体渲染与命中（屏幕右上角 46 CSS px 区域，独立投影与视口）；原点三轴（屏幕常定约 50 CSS px、红X/绿Y/蓝Z、X red/Y green/Z blue）。
- `js/ui.js` — DOM 覆盖层与事件绑定：仿真面板（状态、进度条、时间轴 slider、播放/暂停、倍速 slider、显示开关）、显示模式下拉、拾取模式下拉、适配视图按钮、状态栏（坐标、步数、用时/剩余、FPS、连接状态、三角数）。
- `js/sim.js` — `SimState`/`MachineState` 本地镜像与命令发送。
- `js/stl.js`（可选便利功能）— 本地拖拽/选择 STL 文件查看（与桥接无关，不依赖服务器；不阻塞主目标，阶段 D 可做）。

### 渲染管线

1. 每帧：更新相机矩阵 → 清屏为 `#f3f3f3`（线性值直接输出；若未来启用 sRGB 框架再换算，当前默认帧缓冲不做 gamma，按 sRGB 颜色直接给着色器）。
2. 不透明层：模型、毛坯页（stock/cut 分组）、机床部件（transparency=0）、刀具、机床毛坯/工件中不透明者。逐对象上传 `model`、`viewProj`、`normalMat`、材质。
   **显示模式与 Qt 一致，只作用于导入模型**（`m_currentObjects`）：仿真毛坯、刀具、扫掠体、
   机床部件/毛坯/工件始终按各自材质做光照着色（平滑着色开关只影响仿真毛坯）。导入模型
   按 `isMeshModel` 过滤：网格模型接受 4–7，形状模型接受 0–3；不适用的请求忽略并以 C++
   回写的生效模式回显。模型绘制模式：
   - `0 ShapeWireframe`：只画边线（网格三角边），不写深度；
   - `1 ShapeHiddenLineRemoval`：先以背景色填充写深度，再画边线；
   - `2 ShapeShaded`：光照实体；
   - `3 ShapeShadedWithEdges`：光照实体 + 边线（`gl.polygonOffset` 避免 z-fighting）；
   - `4 MeshWireframe`、`5 MeshShaded`、`6 MeshSolid`、`7 MeshShrink`：对应线框 / 平滑着色 / 平面实体 / 面向质心收缩（比例按 OCCT MeshVS 默认，实现时对齐并记录）。
3. 透明层（机床毛坯 α≈0.75、理论工件 α≈0.65、其他 transparency>0 部件）：按相机距离从远到近排序；`gl.enable(BLEND)`、`srcAlpha/oneMinusSrcAlpha`，写深度但可按需要不写；双面渲染。
4. Topmost 层（扫掠体 `#FFD400`，透明度 0.78）：关闭深度测试、在最后绘制（半透明混合），对应 Qt `Graphic3d_ZLayerId_Topmost`。
5. 覆盖物：网格（若开启，在模型下方按深度绘制）、原点三轴、视图立方体（`gl.viewport`/`scissor` 切到右上角区域，独立投影）。
6. 拾取高亮：悬停/选中对象或图元用青色 `(0,1,1)` 标识（整对象着色或重叠绘制图元/边，带 polygonOffset 或深度偏移）；毛坯分块高亮按页包围盒近似整页高亮（与 Qt「整块高亮」对应，具体粒度见「风险」）。
7. 边界情况：零三角网格忽略；`sim.pages.set` 的 `fit:true` 只对**页面包围盒的并集**
   （先乘当前 `stockPose`）做适配，与 Qt `fitViewToSimulationPages()` 一致，不包含导入
   模型/机床部件；「适应」按钮与视图立方体才按场景全部可见层包围盒做 `fitAll`；导入
   模型变化/首帧仿真自动适配各按对应用途执行；空场景显示背景与视图立方体。

相机控制对齐 Qt：
- 左键按下不拖动 = 拾取；拖动超过 4 CSS px = 旋转（与 Qt 阈值一致）；
- 右键拖动 = 平移（屏幕平面内按相机距离缩放）；
- 中键拖动 = 橡皮筋框选放大（DOM 覆盖层画矩形，松开后平滑动画到该区域）；
- 滚轮缩放：`factor = exp(deltaY / 240)`（对齐 Qt `angleDelta/240` 的指数缩放）；
- 视图立方体：左键点击面/轴 → 预设视角 + 1 s OutExpo 过渡；悬停面高亮；命中优先于相机旋转；
- 适配视图：初始首帧（仿真 `fit`、模型导入）、视图立方体、按钮；`fitAll` 按场景所有可见层包围盒、留 10% 边距，算法对齐 Qt `FitAll(0.1)`。

### 状态与 UI

- 连接状态：断开时显示半透明遮罩「已断开，重连中…」，自动重连（0.5 s 起指数退避至 5 s）；重连后以服务端快照覆盖本地场景。
- 顶部或右侧仿真面板（跟随 `sim.state`/`machine.state`）：
  - 状态文本、进度；时间轴 slider（`displayStep/0..totalSteps`，拖动发 `sim.seek`，松开发 `sim.seek` 最终值；`scrubEnabled` 为 false 时禁用）；播放/暂停（发 `sim.toggleTimeline`）；倍速 slider（0.02..1.0，发 `sim.setSpeed`）；已用/剩余时间；
  - 普通仿真开关：显示刀具 `sim.setShowTool`、显示毛坯 `sim.setStockVisible`、扫掠体 `sim.setSweptVolume`、光滑着色 `sim.setSmoothShading`、显示模型（本地）；
  - 机床开关：外壳 `machine.setShowEnclosure`、刀具 `machine.setShowTool`、毛坯 `machine.setShowStock`、理论工件 `machine.setShowWorkpiece`、开门 `machine.setDoorOpen`；
  - 机床名称/信息；当前模式由哪组数据存在决定，两组开关可同时显示（对应 Qt 机床视图）。
- 工具栏：显示模式下拉（按 `isMeshModel` 只亮显适用的形状 0–3 或网格 4–7；发出的
  `view.setDisplayMode` 同步到 Qt 视口）、拾取模式下拉（无/体/面/边/点，浏览器本地）、
  网格、坐标系（均发 `view.set*` 同步到 Qt 视口）、适配视图、视图立方体（画布内）。
- 状态栏：`X: .. Y: .. Z: ..`（保留 3 位小数，与 Qt 格式一致）、当前步/总步、用时/剩余、FPS、三角/绘制对象计数、连接状态。

### 服务端侧的「毛坯面/切削面」拆分

与 Qt 渲染器完全同源：

- 把 `GraphicsViewport.cpp` 内的 `StockSurfaceIndex` + `splitStockAndCutTris` 抽取为
  Sim 内核公共实现 `src/Sim/Stock/stock_cut_split.{h,cpp}`（`camx::sim::StockSurfaceIndex`
  已存在于 `Sim/Stock/stock_surface_index.*`，核对等价后复用；新增
  `splitStockAndCutTris(mesh, stockBox, eps, StockSurfaceIndex*, stockOut, cutOut)`），
  Qt 渲染器改为调用同一函数（行为不变，现有测试/构建验证）。
- WebBridge 在 GUI 线程收到页面/参考网格时调用同一函数，把结果编码为同一顶点的
  `stock` / `cut` 两个索引组发送。与 Qt 相同：**没有参考网格时，用首个页面的合并网格
  构建 `StockSurfaceIndex`**（不是只做 AABB 判断，否则圆柱/异形毛坯会被染成切削色）；
  `splitStockAndCutTris` 始终同时做 AABB 面判断与索引 `onSurface` 判断。后续页面沿用该
  索引；`simulationSetStockReferenceMesh` 若更晚到达，则改用参考网格重建索引并重算
  已缓存页面，重发 `sim.pages.upsert`（Qt 渲染器同样会重建）。
- 容差 `eps = max(1e-6, 1e-5 * diag(stockBounds))`、`StockSurfaceIndex` 容差
  `clamp(max(diag*1.5e-4, 0.02), 0.02, 0.2)` 与 Qt 现值一致。

## 材质/颜色对齐表

| 对象 | 颜色 | 其他 |
|---|---|---|
| 背景 | `#f3f3f3` (sRGB) | 预览模式白色（HTML 主视口不用） |
| 毛坯面 | `#0AAEEE` | 哑光（默认）/光滑（开关） |
| 切削面 | `#7C3AED` | 同上 |
| 仿真刀具 / 机床刀具 | `(0.95, 0.55, 0.12)` | ambient 0.22 / diffuse 0.80 / specular 0.45 / shininess 0.45（与 Qt `configureMachineObject` 默认一致，实现时核对） |
| 扫掠体 | `#FFD400`，透明度 0.78 | Topmost，双面 |
| 机床毛坯 | `(0.04, 0.68, 0.93)`，透明度 0.25 | 双面 |
| 理论工件 | `(0.98, 0.72, 0.12)`，透明度 0.35 | 双面 |
| 机床部件 | 每部件 `r,g,b, transparency, ambient, diffuse, specular, shininess, visible` | 来自 `MachinePartMesh` |
| 高亮（悬停/选中） | 青色 `(0,1,1)` | 边保持深色（整对象高亮时） |
| 原点轴 | X 红 / Y 绿 / Z 蓝 | 屏幕常定 ~50 CSS px |

光源：用「相机方向头灯 + 环境光 + 轻微补光」近似 OCCT 默认灯光（`viewer->SetDefaultLights()`：
头灯 + 环境光）；不一致处允许视觉微调，以对比效果为目标，不逐像素复刻。
`swept`、透明双面、背面法线翻转：按上表。

## 分阶段范围（全部在本设计内，按序交付）

- **阶段 A — 骨架与静态视口**：`ViewportFeed` 旁路 + `camx_webview`（WebServer/WebBridge/
  Encoder/qrc）+ Ribbon「网页 3D」按钮 + 前端 WebGL2 核心（相机、网格/线/着色器、
  背景、网格、原点、视图立方体、状态栏、重连、快照）。静态渲染用机床部件（加载机床后
  即可收到 `machine.*`）和可选的本地 STL 拖拽查看验证；导入模型镜像不在本阶段。
- **阶段 B — 普通切削仿真**：stock/cut 拆分内核函数抽取与 Qt 复用；`view.config` 与
  `view.setDisplayMode/setGridVisible/setOriginVisible` 双向同步；`sim.*` 全量消息与
  快照；毛坯分页（set/upsert/remove）、刀具、扫掠体、位姿、可见性、光滑着色；时间轴
  控制命令与状态同步；首帧 fit（只适配毛坯页）。
- **阶段 C — 机床仿真**：`machine.*` 全量消息（parts/materials/transforms/visibility、
  刀具/毛坯/工件、清空）；机床开关与状态；开门/运动随 transforms 实时更新。
- **阶段 D — 交互与导入模型**：拾取模式与悬停坐标、点击选中高亮、毛坯分块悬停高亮；
  导入模型三角化镜像（渲染器提取 → GUI 线程 → feed → 浏览器）；可选本地 STL 拖拽查看。

## 测试与验收

- C++ 单测：`tests/sim` 新增 `splitStockAndCutTris` 用例（AABB 面/参考曲面/空索引边界），
  保证与抽取前 Qt 行为一致；如方便增加 `WebServer` 握手/帧编解码小测（QTcpSocket 客户端）。
- 协议自检：调试用 JS/Node 客户端或浏览器控制台脚本验证快照与增量顺序、大网格 round-trip。
- 手动验收（两窗口并排）：
  1. 启动 CAMX → 导入 STL/STEP → 点「网页 3D」→ 浏览器显示同一模型，8 种显示模式、
     网格/坐标系、视图立方体、旋转/平移/框选/滚轮、拾取高亮与坐标一致。
  2. 运行普通仿真（三轴/五轴/NC 各一例）：毛坯逐步出现、毛坯/切削配色一致、刀具位姿
     与扫掠体同步、时间轴播放/暂停/seek/倍速、毛坯可见性/光滑着色开关生效。
  3. 机床仿真（Hermle 等）：部件装配与运动、门滑动、毛坯/理论工件、各开关与 Qt 同步；
     普通仿真与机床仿真互相切换后状态正确。
  4. 浏览器刷新/多标签页/关闭重开：随时收到完整快照并继续跟随；CAMX 退出时服务随进程结束。
  5. 性能：五轴逐段动画时 Qt 帧率无明显下降；浏览器内存随页面更新/删除释放。

## 风险与权衡

- **GUI 线程负载**：大网格序列化放到 `WebEncoder` 线程；feed 只入队 shared_ptr。若
  截图显示仍需更多优化，可再按客户端数跳过编码/限流。
- **OCCT 视觉差异**：光照/材质/边线为近似；按上表调参，验收以「看得出同一场景与过程」
  为准，不要求像素一致。
- **导入模型三角化**：BRep 形状需在渲染线程用 OCCT `BRepMesh_IncrementalMesh` +
  `BRep_Tool::Triangulation` 提取（网格类文件直接用读入三角网格）；复杂装配颜色/纹理
  不镜像，统一默认材质。这是阶段 D 最大不确定点，若提取代价高可先只镜像网格类文件，
  并在文档中记录。
- **毛坯分块悬停高亮**：Qt 在高亮整块（chunk/page 网格对象）时由 OCCT 选择；HTML
  用每页 AABB/分组近似高亮会与 Qt 粒度略有差异；阶段 D 视效果调整（可改为按三角形
  连通区域）。
- **多客户端命令语义**：任一浏览器发命令都会作用于 CAMX 当前状态（无权限区分）；
  只监听回环，接受该权衡。
- **WebSocket 手写**：只覆盖浏览器实际使用的帧特性（掩码、文本/二进制、ping/pong/close、
  continuation），不实现 permessage-deflate/子协议；若握手/帧异常直接断开并让浏览器重连。
- **窗口大小/DPR**：canvas 按 `devicePixelRatio` 分配后备缓冲并处理 `ResizeObserver`；
  线宽/视图立方体尺寸按 CSS 像素换算，保证与 Qt 逻辑尺寸观感一致。
