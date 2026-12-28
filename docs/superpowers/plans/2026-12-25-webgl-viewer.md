# 浏览器 WebGL2 3D 视口（WebView）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 CAMX 里加一个本机 HTTP/WebSocket 数据桥，让浏览器用原生 WebGL2 + 手写 GLSL ES 3.00 打开一个独立 3D 窗口，实时镜像并操控 Qt 视口同一份模型 / 切削仿真 / 机床仿真场景。

**Architecture:** `GraphicsViewport` 新增旁路接口 `ViewportFeed`，把现有仿真/机床/模型数据原样转给 `src/WebView` 的 `WebBridge`；`WebBridge` 维护全量状态缓存、在后台线程把网格编码成「JSON 头 + 二进制 blob」帧，通过手写 HTTP + RFC 6455 WebSocket 的 `WebServer`（`QTcpServer`）推给浏览器；`web/viewer/` 前端用 WebGL2 重放并回发 JSON 控制命令。

**Tech Stack:** C++17 / Qt 6.8.3（Core、Network、Quick、OpenGL）/ MSVC / CMake；原生 WebGL2 API + 手写 GLSL ES 3.00 + 无框架 JS（ES modules）；Node v26 仅用于 JS 单元/语法校验。

**Spec:** `docs/superpowers/specs/2026-12-24-webgl-viewer-design.md`

## Global Constraints

- 只监听 `127.0.0.1`；首选端口 `17650`，占用时顺延 `17651..17660`，失败置 `lastError` 不崩溃。
- 原生 WebGL2 + 手写 GLSL ES 3.00；禁止任何第三方 JS/WebGL 库、打包器或框架。
- 不改仿真内核算法、不改 OCCT 渲染行为；`ViewportFeed` 槽函数只拷贝 `shared_ptr`/小对象并入队，不做编码或网络 IO。
- 坐标/矩阵：右手系、列主序、单位 mm；矩阵上传 `glUniformMatrix4fv(..., GL_FALSE, ...)`。
- 颜色对齐 spec「材质/颜色对齐表」：背景 `#f3f3f3`、毛坯 `#0AAEEE`、切削 `#7C3AED`、刀具 `(0.95,0.55,0.12)`、扫掠体 `#FFD400` α=0.22、机床毛坯 `(0.04,0.68,0.93)` α=0.75、理论工件 `(0.98,0.72,0.12)` α=0.65、高亮青色 `(0,1,1)`。
- 显示模式只作用于导入模型，且按 `isMeshModel` 过滤（网格 4–7 / 形状 0–3）；仿真与机床层始终按材质着色。
- 共享状态（显示模式、网格、坐标系、光滑着色、仿真/机床开关与时间轴）单一真相在 CAMX C++；相机、拾取模式、视图立方体、适配视图、框选放大是浏览器本地状态。
- include 以 `src/` 为根（`#include "Gui/..."`、`#include "Sim/..."`、`#include "WebView/..."`）；MSVC 源码 UTF-8（`/utf-8`）。
- 构建：`cmake --build build --config Release --target CAMX`（已有 `build/` 缓存：VS 17 2022、Qt 6.8.3、`CAMX_BUILD_TESTS=ON`、`CAMX_WITH_OCCT=ON`）。单测：`cmake --build build --config Release --target <test_target>` 后运行 `build/tests/<subdir>/Release/<exe>`。JS 语法：`node --check <file>`；JS 单测：`node --test <file>`。
- 每个任务完成后提交（commit），除非用户明确说不要。

## Review Focus

1. **WebSocket 帧边界**：客户端掩码帧、分片（continuation）、>125 / >65535 字节负载、ping/pong、非法/超限帧关闭连接——`test_web_server` 覆盖。
2. **毛坯/切削分类的曲面与晚到参考**：圆柱等异形毛坯、无参考网格（首帧合并页建索引）、参考网格晚到重算、空网格——`test_stock_cut_split` 与 WebBridge 缓存重算步骤覆盖。
3. **平滑法线退化面**：零面积三角形、非焊接/分离顶点、折痕角两侧、空索引——`test_normals.mjs` 覆盖。
4. **快照/增量与生命周期**：刷新连接拿到的全量快照、`sim.clear`/`machine.clear` 清 GPU 缓冲、页面 remove 后重建、普通↔机床模式切换、模型清空/替换不残留旧对象——各任务的手动验收步骤逐项检查。
5. **端口与多客户端**：17700 等端口占用顺延、启动/停止/重启、一个客户端中途断开不影响另一个、慢客户端积压触发重同步——`test_web_server` 与 `WebBridge` 生命周期步骤覆盖。

---

## 文件结构

| 路径 | 责任 |
|---|---|
| `src/Gui/ViewportFeed.h` | 纯虚旁路接口 + `MachinePartMesh`（从 `GraphicsViewport.h` 移入） |
| `src/Gui/GraphicsViewport.{h,cpp}` | 增 `setFeed()`；各数据方法转发 feed；模型三角化回调 |
| `src/Graphics/mesh_to_shape.{h,cpp}` | 新增 `triMeshFromShape`（OCCT shape → `camx::sim::TriMesh`） |
| `src/Sim/Stock/stock_cut_split.{h,cpp}` | 从 `GraphicsViewport.cpp` 抽出的毛坯/切削拆分 |
| `src/WebView/CMakeLists.txt` | 静态库 `camx_webview`（Qt Core/Network + camx_gui + camx_sim） |
| `src/WebView/web_protocol.{h,cpp}` | 协议常量、二进制帧打包、数值 blob 打包 |
| `src/WebView/web_encoder.{h,cpp}` | 单后台线程 FIFO 编码器 |
| `src/WebView/web_server.{h,cpp}` | `QTcpServer` HTTP 静态资源 + WebSocket 服务端、多客户端/背压 |
| `src/WebView/web_bridge.{h,cpp}` | QML 类型、`ViewportFeed` 实现、状态缓存、快照/增量、命令分发 |
| `src/WebView/webviewer.qrc` | 把 `web/viewer/**` 打进 `:/web` |
| `web/viewer/index.html`、`css/style.css` | 页面与覆盖层样式 |
| `web/viewer/js/{math,gl,shaders,normals,mesh,scene,camera,viewcube,protocol,sim,main,picking}.js` | 前端各职责模块 |
| `tests/sim/test_stock_cut_split.cpp` | 拆分单测 |
| `tests/web/{CMakeLists.txt,test_web_server.cpp,test_web_encoder.cpp}` | 服务端/编码单测 |
| `tests/web/test_normals.mjs` | 法线算法 JS 单测（`node --test`） |
| `src/Gui/qml/{CamxWindow,Ribbon}.qml`、`src/Main/main.cpp`、`src/Gui/CMakeLists.txt`、`src/CMakeLists.txt`、`CMakeLists.txt` | 注册/接线/构建 |

---

## 阶段 A：骨架与静态视口

### Task 1: `ViewportFeed` 旁路接口与馈送转发

**Files:**
- Create: `src/Gui/ViewportFeed.h`
- Modify: `src/Gui/GraphicsViewport.h`（把 `MachinePartMesh` 定义移入 `ViewportFeed.h`，改 include；新增 `setFeed` 和私有 `ViewportFeed* m_feed = nullptr;`）
- Modify: `src/Gui/GraphicsViewport.cpp`（各数据方法转发）
- Modify: `src/Gui/CMakeLists.txt`（`GUI_HEADERS` 加 `ViewportFeed.h`）

**Interfaces:**
- Produces: `ViewportFeed`（全部纯虚，除最后两个模型回调有默认空实现）；`GraphicsViewport::setFeed(ViewportFeed*)`；`MachinePartMesh` 字段保持原样（`id, mesh, r,g,b, transparency, ambient, diffuse, specular, shininess, visible`）。

- [ ] **Step 1: 建 `src/Gui/ViewportFeed.h`**

```cpp
#pragma once
// 纯虚旁路接口：GraphicsViewport 在 GUI 线程把收到的显示数据原样转给 feed。
// 方法名用 on* 前缀，参数与 GraphicsViewport 同名方法一致。
#include "Sim/Common/mat4.h"
#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/chunk_page.h"
#include <memory>
#include <vector>

struct MachinePartMesh { /* 从 GraphicsViewport.h 原样搬来，字段与默认值不变 */ };

class ViewportFeed {
public:
    virtual ~ViewportFeed() = default;
    virtual void onSimulationBegin(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationShowWorkpiece(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationSetStockReferenceMesh(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationSetPages(const camx::sim::Aabb& stockBounds,
                                      const std::vector<camx::sim::ChunkPageMesh>& pages,
                                      bool fit) = 0;
    virtual void onSimulationShowPages(const std::vector<camx::sim::ChunkPageMesh>&) = 0;
    virtual void onSimulationRemovePages(const std::vector<camx::sim::ChunkCoord>&) = 0;
    virtual void onSimulationSetToolMesh(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationShowTool(const camx::sim::ToolPose&) = 0;
    virtual void onSimulationSetToolVisible(bool) = 0;
    virtual void onSimulationSetSweptVolume(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationClearSweptVolume() = 0;
    virtual void onSimulationClear() = 0;
    virtual void onSimulationSetStockPose(const camx::sim::Mat4&) = 0;
    virtual void onSimulationSetStockVisible(bool) = 0;
    virtual void onMachineSetParts(const std::vector<MachinePartMesh>&) = 0;
    virtual void onMachineSetPartTransforms(const std::vector<camx::sim::Mat4>&) = 0;
    virtual void onMachineSetVisibility(const std::vector<bool>&) = 0;
    virtual void onMachineSetToolMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetToolPose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetToolVisible(bool) = 0;
    virtual void onMachineSetStockMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetStockPose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetStockVisible(bool) = 0;
    virtual void onMachineSetWorkpieceMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetWorkpiecePose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetWorkpieceVisible(bool) = 0;
    virtual void onMachineClear() = 0;
    virtual void onModelMeshChanged(const std::shared_ptr<const camx::sim::TriMesh>&) {}
    virtual void onModelCleared() {}
};
```

- [ ] **Step 2: 在 `GraphicsViewport` 转发**

`GraphicsViewport.h` 包含 `Gui/ViewportFeed.h` 并声明 `void setFeed(ViewportFeed* feed) { m_feed = feed; }`（定义放 `.cpp` 亦可）。在 `GraphicsViewport.cpp` 的每个对应方法体最前面调用 `if (m_feed) m_feed->onXxx(...);`，注意：
- `simulationSetPages`：在 `std::move(pages)` 之前以 `pages` 转发；
- `machineSetParts`：在 `std::move(parts)` 之前以 `parts` 转发；
- `simulationBegin` / `simulationShowWorkpiece` / `simulationClear` / `machineClear` 等无参/单参方法照常转发；
- 不转发 `simulationSetToolVisible` 以外的显示开关（`setGridVisible` 等由 WebBridge 连信号/读属性）。
- 确认 `MachineSimulationController.cpp` / 其它文件对 `MachinePartMesh` 的 include 仍通过 `GraphicsViewport.h` 间接可用的 `ViewportFeed.h` 编译通过。

- [ ] **Step 3: 构建验证**

Run: `cmake --build build --config Release --target CAMX`
Expected: 编译/链接成功，无新增 warning 阻断。

- [ ] **Step 4: Commit**

```bash
git add src/Gui/ViewportFeed.h src/Gui/GraphicsViewport.h src/Gui/GraphicsViewport.cpp src/Gui/CMakeLists.txt
git commit -m "refactor(gui): add ViewportFeed hook to GraphicsViewport"
```

---

### Task 2: `camx_webview` 模块 + `WebServer`（HTTP/WebSocket）+ 服务端单测

**Files:**
- Create: `src/WebView/CMakeLists.txt`, `src/WebView/web_server.h`, `src/WebView/web_server.cpp`
- Create: `tests/web/CMakeLists.txt`, `tests/web/test_web_server.cpp`
- Modify: `CMakeLists.txt`（`find_package(Qt6 REQUIRED COMPONENTS ... Network)`）
- Modify: `src/CMakeLists.txt`（`if(CAMX_WITH_OCCT) add_subdirectory(WebView) endif()`，放在 `Gui` 之后、`Main` 之前；`camx_webview` 依赖 OCCT 构建下的 `GraphicsViewport`/控制器）
- Modify: `tests/CMakeLists.txt`（`add_subdirectory(web)`）
- Modify: `src/Main/CMakeLists.txt`（`target_link_libraries(CAMX PRIVATE camx_gui camx_webview)`）

**Interfaces:**
- Produces:
```cpp
// web_server.h
class WebServer : public QObject {
    Q_OBJECT
public:
    explicit WebServer(QObject* parent = nullptr);
    ~WebServer() override;
    bool start(quint16 preferredPort = 17650, QString* error = nullptr); // 顺延 preferredPort..+10
    void stop();
    bool isListening() const;
    quint16 port() const;
    int clientCount() const;
    void broadcastText(const QByteArray& jsonUtf8);
    void broadcastBinary(const QByteArray& frame);
signals:
    void clientConnected(int clientId);
    void clientDisconnected(int clientId);
    void textMessage(int clientId, const QByteArray& jsonUtf8);
    void binaryMessage(int clientId, const QByteArray& frame);
};
```
- 资源路径：构造签名可为 `WebServer(QObject* parent = nullptr)`，内部把 `/` → `:/web/index.html`，其它 `/<path>` → `:/web/<path>`（拒绝 `..`、URL 解码 `%20` 等）。资源不存在返回 404。`Cache-Control: no-store`。
- 背压：每客户端待发缓冲上限 32 MB；超出时丢弃尚未发出的「可丢弃」消息（由 `broadcastBinary`/`broadcastText` 正常入队；本任务实现简单队列，超限则关闭该慢客户端并触发 `clientDisconnected`，后续任务如需要再改为重同步）。

- [ ] **Step 1: 写失败测试 `tests/web/test_web_server.cpp`**

用 `QCoreApplication` + `QTcpSocket`：
1. 起 `WebServer`（端口 0 不可用，测试用 `start(18300)` 并容错重试；若都占用则 `QSKIP`），连接后发 `GET /ws` 握手（`Upgrade: websocket`、`Connection: Upgrade`、`Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==`、`Sec-WebSocket-Version: 13`），断言收到 `101` 且含 `Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=`。
2. 发送一个**分两片**的掩码文本帧（FIN=0 op=1 + FIN=1 op=0）`{"cmd":"ping"}`，断言 `textMessage` 收到完整 JSON。
3. 服务端 `broadcastText` / `broadcastBinary`（payload 含 200 字节、70000 字节两种），客户端解析服务端帧（无掩码，长度 7/16/64 位编码）断言字节一致。
4. 客户端发 ping 帧（op=9），断言收到 pong（op=10）回声。
5. 再连第二个客户端，断言 `clientCount()==2`；断开一个后 `clientDisconnected` 触发且 `clientCount()==1`；`stop()` 后 `isListening()==false`。
6. 端口占用顺延：先用一个 `QTcpServer` 占用测试端口 `P`，再 `WebServer::start(P)`，断言返回成功且 `port() != P`（且仍在 `P..P+10` 内）；`stop()` 后可再次启动。
7. 超过 125 / 65535 字节的二进制广播都按 16/64 位长度编码正确解析。

- [ ] **Step 2: 配置测试与模块 CMake，构建确认失败（找不到 web_server.h/符号）**

`tests/web/CMakeLists.txt`:
```cmake
add_executable(test_web_server test_web_server.cpp)
target_link_libraries(test_web_server PRIVATE camx_webview Qt6::Core Qt6::Network)
add_test(NAME web.server COMMAND test_web_server)
```
`src/WebView/CMakeLists.txt` 起 `add_library(camx_webview STATIC ...)`，`target_link_libraries(camx_webview PUBLIC Qt6::Core Qt6::Network camx_gui camx_sim)`，`target_include_directories(camx_webview PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)`，MSVC `/utf-8`。
Run: `cmake --build build --config Release --target test_web_server`
Expected: 编译失败（WebServer 未实现）。

- [ ] **Step 3: 实现 `web_server.h/.cpp`**

- `QTcpServer` 监听 `QHostAddress::LocalHost`；`start()` 循环 `preferredPort + i`（i=0..10）尝试 `listen`，成功返回 true 并记 `m_port = serverPort()`。
- 每个连接对象保存：`QByteArray recvBuf`、`QByteArray sendBuf`、`bool isWebSocket = false`、`int id`。`readyRead` 时追加并解析：
  - 未升级：读完整 `\r\n\r\n` 请求头，解析方法、路径、请求头；`GET /ws` 且有 `Upgrade: websocket` → 校验 key、写 `HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: <accept>\r\n\r\n`，标记 `isWebSocket`，发 `clientConnected`；否则从 `:/web` 读资源响应（200 + Content-Type + Content-Length + `Cache-Control: no-store`，或 404/405）。
  - 已升级：按 RFC6455 解析帧：掩码强制（客户端帧必带 mask，否则关闭）、opcode 0x0/0x1/0x2/0x8/0x9/0xA，length 7/16/64 位，累积 continuation 直到 FIN；文本/二进制消息分别发 `textMessage`/`binaryMessage`（单条上限 256 MB，超出关闭连接）；ping 自动回 pong（同 payload）；close 回 close 并断开。注意 recvBuf 增量消费（不完整时保留等待）。
- 发送：`sendFrame(clientId, opcode, payload)` 生成服务端帧（FIN=1、无掩码、长度编码 7/16/64 bit），写入 socket；若 `bytesToWrite()` + payload 超过 32 MB 则 `abort()` 该连接。`broadcastText/Binary` 遍历所有 WS 客户端。
- `stop()` 关闭所有连接并 `m_server->close()`。

- [ ] **Step 4: 构建并跑测试**

Run: `cmake --build build --config Release --target test_web_server`
Run: `build/tests/web/Release/test_web_server.exe`
Expected: 全部断言通过，退出码 0。

- [ ] **Step 5: Commit**

```bash
git add src/WebView/CMakeLists.txt src/WebView/web_server.h src/WebView/web_server.cpp tests/web/CMakeLists.txt tests/web/test_web_server.cpp CMakeLists.txt src/CMakeLists.txt tests/CMakeLists.txt src/Main/CMakeLists.txt
git commit -m "feat(webview): add local HTTP/WebSocket server"
```

---

### Task 3: 协议打包 + `WebEncoder` 后台编码线程 + 单测

**Files:**
- Create: `src/WebView/web_protocol.h`, `src/WebView/web_protocol.cpp`, `src/WebView/web_encoder.h`, `src/WebView/web_encoder.cpp`
- Create: `tests/web/test_web_encoder.cpp`
- Modify: `src/WebView/CMakeLists.txt`, `tests/web/CMakeLists.txt`

**Interfaces:**
- Produces（`namespace camx::web`）:
```cpp
constexpr quint16 kDefaultPort = 17650;
constexpr int kPortAttempts = 11;
constexpr int kProtocolVersion = 1;

// 小端打包
QByteArray packVec3(const std::vector<camx::sim::Vec3>& v);                         // Float32 x3
QByteArray packTriangles(const std::vector<std::array<std::uint32_t,3>>& tris);     // Uint32 x3
QByteArray packMat4(const camx::sim::Mat4& m);                                      // Float32 16 列主序
QByteArray packMat4s(const std::vector<camx::sim::Mat4>& ms);
// JSON 头 + 顺序 blob；自动写入 header["blobs"] = [{"off":..,"len":..}]（off 相对 blob 区起点），
// 帧 = u32 jsonLen | JSON(UTF-8) | blobs...
QByteArray makeBinaryFrame(QJsonObject header, const QList<QByteArray>& blobs);
QByteArray makeTextFrame(const QJsonObject& msg);  // compact JSON UTF-8
```
- `WebEncoder`:
```cpp
class WebEncoder : public QObject {
    Q_OBJECT
public:
    explicit WebEncoder(QObject* parent = nullptr);
    ~WebEncoder() override;                    // 停线程并排空/取消
    void post(std::function<QByteArray()> job); // 线程安全；在编码线程按 FIFO 执行
signals:
    void frameReady(const QByteArray& frame);  // 从编码线程发出，接收方用 QueuedConnection
};
```

- [ ] **Step 1: 写失败测试 `tests/web/test_web_encoder.cpp`**

- `makeBinaryFrame({{"t","x"}}, {QByteArray(3,'a'), QByteArray(4,'b')})`：读前 4 字节 LE 得 `jsonLen`，解析 JSON 断言 `blobs[0].off==0,len==3`、`blobs[1].off==3,len==4`（或按 4 字节对齐规则断言实际实现：实现**不做**额外对齐，顺序紧排），并断言 blob 区字节正确。
- `packVec3({{1,2,3}})` 长度 12、float 值 1/2/3；`packMat4(Mat4::identity())` 16 个 float 为列主序单位阵；`packTriangles` 长度 12、值正确。
- `WebEncoder`：`QCoreApplication` 事件循环中 `post` 两个任务（第一个 sleep 100ms 返回 "first"，第二个返回 "second"），断言 `frameReady` 顺序为 first→second，且回调在测试线程执行。

- [ ] **Step 2: 构建确认失败**

Run: `cmake --build build --config Release --target test_web_encoder`
Expected: 编译失败/未定义符号。

- [ ] **Step 3: 实现 `web_protocol.{h,cpp}` 与 `web_encoder.{h,cpp}`**

- `makeBinaryFrame`：遍历 blobs 累计 `off/len` 构造 `QJsonArray`；`QJsonDocument(header).toJson(QJsonDocument::Compact)`；输出 `quint32 jsonLen` 小端 + JSON + 依次 append 各 blob。
- 数值打包统一经 `QDataStream`（`LittleEndian`）或手写 `memcpy` + 字节序处理（Windows 小端；测试断言精确字节）。
- `WebEncoder`：内部 `QThread`，子类 `QThread::run` 阻塞在带 `QMutex`/`QWaitCondition` 的 `std::deque<std::function<QByteArray()>>` 上；循环取任务、`QByteArray frame = job()`、`emit frameReady(frame)`（Qt 自动 queued 到接收者线程）；析构置停止标志 + 唤醒 + `wait()`，取消未执行任务。

- [ ] **Step 4: 构建并跑测试**

Run: `cmake --build build --config Release --target test_web_encoder`
Run: `build/tests/web/Release/test_web_encoder.exe`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/WebView/web_protocol.h src/WebView/web_protocol.cpp src/WebView/web_encoder.h src/WebView/web_encoder.cpp tests/web/test_web_encoder.cpp src/WebView/CMakeLists.txt tests/web/CMakeLists.txt
git commit -m "feat(webview): add binary protocol framing and encoder thread"
```

---

### Task 4: `WebBridge` 核心 + 机床仿真消息/状态/命令/快照

**Files:**
- Create: `src/WebView/web_bridge.h`, `src/WebView/web_bridge.cpp`
- Modify: `src/WebView/CMakeLists.txt`（加入 `web_bridge.*`）
- Modify: `src/Main/main.cpp`（`#include "WebView/web_bridge.h"`，`qmlRegisterType<WebBridge>("CAMX.WebView", 1, 0, "WebBridge");` — 用 `#ifdef CAMX_HAS_OCCT` 包住或直接放在 OCCT 条件内，因为控制器类型在 OCCT 构建才存在）

**Interfaces:**
- Produces:
```cpp
class WebBridge : public QObject, public ViewportFeed {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    Q_PROPERTY(SimulationController* simulation READ simulation WRITE setSimulation NOTIFY simulationChanged)
    Q_PROPERTY(MachineSimulationController* machineSimulation READ machineSimulation WRITE setMachineSimulation NOTIFY machineSimulationChanged)
    Q_PROPERTY(bool listening READ listening NOTIFY listeningChanged)
    Q_PROPERTY(QString url READ url NOTIFY urlChanged)
    Q_PROPERTY(int port READ port NOTIFY urlChanged)
    Q_PROPERTY(int clientCount READ clientCount NOTIFY clientCountChanged)
    Q_PROPERTY(QString lastError READ lastError NOTIFY lastErrorChanged)
public:
    explicit WebBridge(QObject* parent = nullptr);
    ~WebBridge() override;
    Q_INVOKABLE void start();
    Q_INVOKABLE void stop();
    Q_INVOKABLE void toggle();          // 未监听→start()+openInBrowser()；已监听→openInBrowser()
    Q_INVOKABLE void openInBrowser();   // QDesktopServices::openUrl(QUrl(url()))
    // ViewportFeed：本任务实现全部 machine* 与 onSimulation* 空桩（Task 8 填实）、onModel* 默认；
    // 注意 onMachineSetParts(const std::vector<MachinePartMesh>&) 等签名与接口一致。
    // view.config 初次/变更广播；isMeshModel/modelDisplayMode 字段本任务先填 viewport 属性。
signals:
    void viewportChanged(); void simulationChanged(); void machineSimulationChanged();
    void listeningChanged(); void urlChanged(); void clientCountChanged(); void lastErrorChanged();
};
```
- URL：`QString("http://127.0.0.1:%1/").arg(port)`。
- 快照顺序：`hello` → `view.config` → 已缓存的机床消息（`machine.parts.set`、`machine.parts.transforms`、`machine.parts.visible`、`machine.tool.*`、`machine.stock.*`、`machine.workpiece.*`）→ `machine.state`；模型/仿真消息 Task 8/12 再插入。
- `view.config` JSON：`{t:"view.config", background:[0.95294,0.95294,0.95294], displayMode:<viewport->displayMode()>, isMeshModel:<viewport->isMeshModel()>, gridVisible:<viewport->gridVisible()>, originVisible:<viewport->originVisible()>, simSmoothShading:<viewport->simulationSmoothShading()>, previewMode:false}`。连接 viewport 信号 `displayModeChanged/gridVisibleChanged/originVisibleChanged/simulationSmoothShadingChanged/isMeshModelChanged` → 广播 `view.config`（多信号同轮用 0ms 单次 QTimer 合并）。
- 机床消息（二进制帧 JSON 头 + blobs，`meshes` 数组每项 `{v:<blobIdx>, "groups":[{"name":"default","i":<blobIdx>}], vertexCount, bounds:[6]}`）：
  - `machine.parts.set`：`parts:[{id, color:[r,g,b], transparency, ambient, diffuse, specular, shininess, visible, mesh:<meshes 下标>|null}]`；空网格 `mesh:null` 占位保持下标对齐。
  - `machine.parts.transforms`：`{t, count}` + blob Float32 16×n。
  - `machine.parts.visible`：文本 `{t, visible:[bool...]}`。
  - `machine.clear` 文本。
  - `machine.tool.mesh` / `machine.tool.pose`（`{t, m:<blobIdx>}`）/ `machine.tool.visible`（`{t, on}`）；`machine.stock.*`、`machine.workpiece.*` 同构。
- `machine.state` 文本字段完整照 spec；连接 `MachineSimulationController` 的所有相关信号 + 0ms 合并定时器广播；连接 `SimulationController` 状态信号可能 Task 8 再做（本任务可先不接）。
- 命令（收到 `textMessage` 后，本任务解析 JSON `cmd`；在 GUI 线程调用）：`machine.setShowEnclosure/setShowTool/setShowStock/setShowWorkpiece/setDoorOpen/setMachineVisible`、`view.setDisplayMode`（忽略非 int/越界）、`view.setGridVisible`、`view.setOriginVisible`、`sim.setSmoothShading`（调用 `viewport->setSimulationSmoothShading`）。回复 `{"t":"ack","cmd":...}` 或 `{"t":"error","message":...}`。
- feed 槽全部只做：拷贝 shared_ptr / 小结构更新缓存 + `m_encoder->post([...]{ 构造 JSON+blobs; return makeBinaryFrame(...); })`；文本消息直接 `m_server->broadcastText(makeTextFrame(...))`。`setViewport`：先对旧 viewport 调 `setFeed(nullptr)`（仅当当前 m_viewport 非空），再用 `QPointer<GraphicsViewport>` 保存并 `setFeed(this)`。
- 缓存：`std::shared_ptr<const std::vector<MachinePartMesh>> m_machineParts`、`std::shared_ptr<const std::vector<Mat4>> m_machineTransforms`、visibility、tool/stock/workpiece mesh 与 pose/visible 等，字段命名自定但要能生成完整快照。
- 启动失败（端口全占）→ `lastError` 赋值并 `listeningChanged`；`start()` 成功后 `listening=true`；`stop()` 清理并 false。

- [ ] **Step 1: 实现头文件与骨架**（先编译通过，含 feed stubs）
- [ ] **Step 2: 实现消息编码/缓存/快照/命令**
- [ ] **Step 3: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 成功；`qmlRegisterType` 编译通过。

- [ ] **Step 4: Commit**

```bash
git add src/WebView/web_bridge.h src/WebView/web_bridge.cpp src/WebView/CMakeLists.txt src/Main/main.cpp
git commit -m "feat(webview): add WebBridge with machine display snapshot and commands"
```

---

### Task 5: 前端 WebGL2 渲染核心 + 机床层 + qrc

**Files:**
- Create: `web/viewer/index.html`, `web/viewer/css/style.css`
- Create: `web/viewer/js/math.js`, `js/normals.js`, `js/gl.js`, `js/shaders.js`, `js/mesh.js`, `js/scene.js`, `js/camera.js`, `js/viewcube.js`, `js/protocol.js`, `js/main.js`
- Create: `tests/web/test_normals.mjs`
- Create: `src/WebView/webviewer.qrc`（`<file alias="index.html">../../web/viewer/index.html</file>` 等全部文件，prefix `/web`）
- Modify: `src/WebView/CMakeLists.txt`（qrc 加入 sources 或 `qt_add_resources`）

**Interfaces:**
- `math.js`（ES module）：`mat4Identity()`, `mat4Mul(a,b)`, `mat4Inverse(m)`, `mat4Perspective(fovyRad, aspect, near, far)`, `mat4LookAt(eye, center, up)`, `mat4FromCol(arr)`, `transformPoint(m,p)`, `vec3Sub/Cross/Dot/Normalize/Length`, `quatFromTwoVectors(from,to)`。
- `normals.js`（纯函数，可 Node import）：
```js
// positions: Float32Array(3n)；tris: Uint32Array(3m)（三角索引）
// 返回 Float32Array(9m)：每三角形 3 角点的单位法线；规则同 GraphicsMeshDataSource：
// 量化 tol=max(1e-5, diag*2e-6)，邻接面点积 >= 0.55 才纳入，面积加权平均，失败退回面法线。
export function computeCornerNormals(positions, tris) { ... }
```
- `mesh.js`：`export class GpuMesh { constructor(gl, desc) /* desc: {positions: Float32Array, groups: {name: Uint32Array}, ...} */; dispose(); bounds; groups: [{name, indexCount}]; drawGroup(gl, name, mode) }`。每个 group 用展开（非索引）顶点缓冲存 pos+法线（光滑法线用 `computeCornerNormals`；同时存面法线或平面模式在着色器用 `dFdx/dFdy`），另建边索引缓冲（每三角形 3 条边）。
- `scene.js`：`export class Scene { objects: Map, parts..., setParts/upsertTransforms/setVisibility/clearMachine..., addModelLayer? }`；每个对象 `{mesh, model: Float32Array(16), color:[r,g,b], transparency, material:{ambient,diffuse,specular,shininess}, visible, pickable, layer}`。
- `camera.js`：`export class OrbitCamera { constructor(canvas); resize(w,h,dpr); fitBounds(min,max, margin=0.1); orbit(dx,dy); pan(dx,dy, cssW, cssH); zoom(wheelDelta); applyPreset(name); animateTo(state, ms=1000); viewProj(); rayFromCss(x,y); }`；初始视角等轴测 Z-up（eye 方向 (1,-1,1) 归一化），FOV 45°。
- `protocol.js`：`export function parseFrame(data) -> {json, blobs: Uint8Array[]}`（文本帧直接 JSON；二进制按 `u32 jsonLen + JSON + blobs[{off,len}]`），`meshFromMessage(json, blobs, meshIndex)` 返回 `{positions, groups}`。
- `main.js`：WebSocket 连接 `(location.protocol==='https:'?'wss':'ws')+'://'+location.host+'/ws'`，重连退避 0.5s→5s；收到 `hello` 清空场景；按 `t` 分发。
- 渲染管线：背景 `#f3f3f3`；不透明层光照着色（Phong：头灯=相机方向 + 环境光）；透明层排序混合；`gl.FrontFacing` 双面翻转；DPR resize；视图立方体右上角 46 CSS px（`gl.scissor` 子视口，独立正交投影，点击面切换预设视角，Canvas2D 生成标签纹理）；原点三轴屏幕常定 ~50 CSS px（X 红/Y 绿/Z 蓝）；网格 XY 10mm/1000mm（默认按 `view.config.gridVisible` 显示）；显示模式 8 种中的网格模式/形状模式着色器能力在任务 12 验证，但着色器与模式分支本任务先实现。
- `index.html`：`<canvas id="viewport">` + `#conn-overlay`（断开/重连提示 + WebGL2 不支持提示）+ `#status-bar`（连接状态、FPS、对象/三角数）。本任务不做完整工具条/仿真面板。

- [ ] **Step 1: 写 JS 法线单测 `tests/web/test_normals.mjs`**（`node:test` + `assert`）
  - 两个共面三角形共享一条边 → 共享顶点角法线等于面法线。
  - 90° 折痕的两个面（点积 0 < 0.55）→ 各自角法线保持各自面法线。
  - 零面积三角形 → 法线为 `(0,0,1)` 不产生 NaN。
  - 输入含未焊接的重复顶点（同坐标不同索引）→ 仍按位置量化焊接。
- [ ] **Step 2: 跑测试确认失败** — `node --test tests/web/test_normals.mjs`（normals.js 不存在）。
- [ ] **Step 3: 实现 `math.js` / `normals.js` / `gl.js` / `shaders.js` / `mesh.js` / `scene.js` / `camera.js` / `viewcube.js` / `protocol.js` / `main.js` / `index.html` / `css/style.css` / qrc**，按上面接口与管线。所有 GLSL 用 `#version 300 es` 并以字符串常量放 `shaders.js`；编译失败在页面覆盖层显示日志。
- [ ] **Step 4: JS 语法与单测**

Run: `node --test tests/web/test_normals.mjs`
Run: `node --check web/viewer/js/math.js` 及其余每个 `web/viewer/js/*.js`
Expected: 全部通过。

- [ ] **Step 5: 构建 + 手动验证静态机床渲染**

Run: `cmake --build build --config Release --target CAMX`
启动 CAMX → 加载一台 `.qmch` 机床（机床仿真对话框）→ 在 Task 6 前可临时在 QML 里直接调 `webBridge.start()`；打开 `http://127.0.0.1:17650/`：
Expected: 浏览器显示与 Qt 一致的机床部件（颜色/透明度/平滑法线/位置），左键旋转、右键平移、滚轮缩放、视图立方体可点；断开 CAMX 显示重连遮罩，重启后恢复。

- [ ] **Step 6: Commit**

```bash
git add web/viewer tests/web/test_normals.mjs src/WebView/webviewer.qrc src/WebView/CMakeLists.txt
git commit -m "feat(webview): add WebGL2 viewer core and machine layer rendering"
```

---

### Task 6: Ribbon 入口 + `CamxWindow` 接线 + 阶段 A 验收

**Files:**
- Modify: `src/Gui/qml/CamxWindow.qml`（实例化 `WebBridge { id: webBridge; viewport: mainViewport.gfxViewport; simulation: simulation; machineSimulation: machineSim }`；新增 `function toggleWebView() { webBridge.toggle() }`；可加 `Connections` 显示 `lastError` toast）
- Modify: `src/Gui/qml/Ribbon.qml`（`tabs`「视图」groups 增加 `{ name: "网页", actions: ["网页 3D"] }`；`triggerAction` 加 `else if (text === "网页 3D") { if (ribbon.target && ribbon.target.toggleWebView) ribbon.target.toggleWebView() }`；`iconForAction` 加 `case "网页 3D": return "cube"`）
- 无需改 `main.cpp`（Task 4 已注册）。

**Interfaces:**
- Consumes: `WebBridge` QML 类型（Task 4），`mainViewport.gfxViewport` 属性（现有 `Viewport.qml`）。

- [ ] **Step 1: 接线 QML**（注意 `import CAMX.WebView 1.0` 加到 CamxWindow.qml 顶部；`WebBridge` 放在 `simulation`/`machineSim` 定义之后以便绑定 id）。
- [ ] **Step 2: 构建运行**

Run: `cmake --build build --config Release --target CAMX`
Run: `build/run_camx.bat`
Expected: 「视图」页出现「网页 3D」；点击后启动服务并打开浏览器；重复点击只打开浏览器不重启服务；加载机床/切视图模式时浏览器画面同步；端口冲突（先 `node -e "require('net').createServer().listen(17650)"`）时顺延到 17651，10 个全占时 Qt 弹错误提示不崩溃（可临时用命令行占端口验证）。
- [ ] **Step 3: Commit**

```bash
git add src/Gui/qml/CamxWindow.qml src/Gui/qml/Ribbon.qml
git commit -m "feat(gui): add web 3D viewer ribbon entry and QML wiring"
```

---

## 阶段 B：普通切削仿真

### Task 7: 抽取 `splitStockAndCutTris` 到 Sim 内核 + Qt 复用 + 单测

**Files:**
- Create: `src/Sim/Stock/stock_cut_split.h`, `src/Sim/Stock/stock_cut_split.cpp`
- Create: `tests/sim/test_stock_cut_split.cpp`
- Modify: `src/Sim/CMakeLists.txt`（加 `Stock/stock_cut_split.*`）
- Modify: `tests/sim/CMakeLists.txt`（加 `test_sim_stock_cut_split` + `add_test(NAME sim.stock_cut_split ...)`）
- Modify: `src/Gui/GraphicsViewport.cpp`（删除本地 `StockSurfaceIndex` 和 `splitStockAndCutTris` 定义，include `Sim/Stock/stock_cut_split.h` 与 `Sim/Stock/stock_surface_index.h`，调用 `camx::sim::splitStockAndCutTris`；调用处语义保持一致）

**Interfaces:**
- Produces:
```cpp
// stock_cut_split.h
namespace camx::sim {
struct StockCutSplit {
    std::vector<std::array<std::uint32_t, 3>> stock;
    std::vector<std::array<std::uint32_t, 3>> cut;
};
// 与 Qt 原实现完全一致：三顶点都在 stockBox 某个面平面(±eps)上 → stock；
// 否则若 surfaceIndex 非空且三顶点均 onSurface → stock；其余 → cut。
StockCutSplit splitStockAndCutTris(const TriMesh& mesh, const Aabb& stockBox, double eps,
                                   const StockSurfaceIndex* surfaceIndex);
}
```
- [ ] **Step 1: 写失败测试 `tests/sim/test_stock_cut_split.cpp`**
  - 立方体 12 三角 = 毛坯盒：`surfaceIndex=nullptr` → 12 stock / 0 cut。
  - 在盒内部加一个不与任何面贴合的三角形 → 归 cut。
  - 圆柱侧面（用若干三角近似）作为 `StockSurfaceIndex`（`build(mesh, defaultTolerance(mesh))`）+ 一个在圆柱面上但不在 AABB 面上的三角形 → stock；把其中一顶点移离表面 → cut。
  - 空索引/空网格 → 所有三角形归 cut（index 空时只有 AABB 规则），无崩溃。
- [ ] **Step 2: 配置 CMake 构建确认失败**
  Run: `cmake --build build --config Release --target test_sim_stock_cut_split`
  Expected: 编译失败（头文件/符号不存在）。
- [ ] **Step 3: 实现 `stock_cut_split.{h,cpp}` 并替换 `GraphicsViewport.cpp` 内的重复实现**（把原 `StockSurfaceIndex` 逻辑删掉，改用 `camx::sim::StockSurfaceIndex`；注意 Qt 渲染器原先 `index->build(mesh, tol)` 的 tol 为 `clamp(max(diag*1.5e-4,0.02),0.02,0.2)`，即 `StockSurfaceIndex::defaultTolerance`，保持数值一致；`GraphicsViewport.cpp` 中 `makeAabbMesh` 等本地函数保留）。
- [ ] **Step 4: 构建并跑测试**

Run: `cmake --build build --config Release --target test_sim_stock_cut_split CAMX`
Run: `build/tests/sim/Release/test_sim_stock_cut_split.exe`
Expected: PASS；CAMX 编译成功。
- [ ] **Step 5: Commit**

```bash
git add src/Sim/Stock/stock_cut_split.h src/Sim/Stock/stock_cut_split.cpp src/Sim/CMakeLists.txt tests/sim/test_stock_cut_split.cpp tests/sim/CMakeLists.txt src/Gui/GraphicsViewport.cpp
git commit -m "refactor(sim): share stock/cut triangle split with renderer and web bridge"
```

---

### Task 8: `WebBridge` 普通仿真消息、状态与命令

**Files:**
- Modify: `src/WebView/web_bridge.h`, `src/WebView/web_bridge.cpp`

**Interfaces:**
- Consumes: `ViewportFeed` sim methods（Task 1）、`camx::sim::splitStockAndCutTris` / `StockSurfaceIndex`（Task 7）、`makeBinaryFrame`/`pack*`（Task 3）、`SimulationController` 的公开方法与信号、`GraphicsViewport` 的 `setSimulationSmoothShading/setDisplayMode/setGridVisible/setOriginVisible`。
- Produces: 消息 `sim.stockRef/sim.pages.set/sim.pages.upsert/sim.pages.remove/sim.clear/sim.tool.mesh/sim.tool.pose/sim.tool.visible/sim.swept.set/sim.swept.clear/sim.stock.pose/sim.stock.visible/sim.smooth/sim.state`；命令 `sim.toggleTimeline/sim.playTimeline/sim.pauseTimeline/sim.seek/sim.setSpeed/sim.setShowTool/sim.setStockVisible/sim.setSweptVolume/sim.setSmoothShading`。
- 状态缓存结构（建议）：
  - `struct SimPage { std::shared_ptr<const TriMesh> mesh; std::vector<std::array<uint32_t,3>> stockTris, cutTris; };`
  - `std::map<ChunkCoord, SimPage> m_simPages;`、`std::shared_ptr<const TriMesh> m_simStockRefMesh;`、`std::shared_ptr<const StockSurfaceIndex> m_simStockIndex;`、`Aabb m_simStockBounds{}; double m_simEps = 1e-6; bool m_simIndexFromRef = false;`
  - 其余 `m_simToolMesh`, `m_simToolPoseLocal`（有效标志）, `m_simToolVisible`（默认 true？以控制器/视口初值：Qt 初始 `m_simToolVisible` 为 true；首次 `simulationSetToolVisible` 会覆盖）, `m_simSweptMesh`, `m_simStockPose`（默认单位阵）, `m_simStockVisible=true`、compat 字段。
- 分类与容差必须与 spec/Task 7 一致：
  - `onSimulationSetPages(bounds, pages, fit)`：清空现有页/兼容工件，置 `m_simStockBounds=bounds`、`m_simEps=max(1e-6, 1e-5*diag(bounds))`；若 `!m_simStockIndex`：若已有 `m_simStockRefMesh` 用其建索引（`defaultTolerance`），否则把 `pages` 合并成单网格建索引（同 Qt `applySimulationPageSet`）；重建哈希仅在索引为空时；然后对每页调用 `splitStockAndCutTris(*mesh, bounds, eps, index.get())` 存 stock/cut 三角形；广播 `sim.pages.set`（JSON `{t, stockBounds:[6], fit, pages:[{key:[x,y,z], mesh:<meshes 下标>}]}`，每个网格 groups `stock`/`cut` 两个索引 blob；顶点共用）。
  - `onSimulationShowPages(pages)`：对每页同上分类并覆盖缓存；广播 `sim.pages.upsert`。
  - `onSimulationRemovePages(keys)`：从缓存删；广播 `sim.pages.remove` `{t, keys:[[x,y,z]...]}`。
  - `onSimulationSetStockReferenceMesh(mesh)`：缓存 ref；广播 `sim.stockRef`（非空二进制 `{mesh}`，空为文本/头 `{mesh:null}`）；空网格 → 清 ref/index/`m_simIndexFromRef=false`，不重发页面；非空 → 建新索引（`defaultTolerance(mesh)`），若已有页则逐页重算并广播 `sim.pages.upsert`（全量）。
  - `onSimulationBegin(mesh)`：内部走 `setPages(mesh.boundingBox(), {{key{0,0,0}, shared_ptr copy}}, true)`（清掉 compat 状态）；`onSimulationShowWorkpiece(mesh)`：内部按当前 bounds/eps/index 重算 key{0,0,0} 并广播 upsert（若 pages 缓存为空则先按 setPages 逻辑初始化 bounds/eps/index 再发 upsert 或 set，保持 fit=false）。
  - `onSimulationSetStockPose(m)`：缓存并广播 `sim.stock.pose`（二进制 `{t, m:0}` + Matrix blob）；`onSimulationSetStockVisible(on)`：缓存并广播文本；`onSimulationSetToolMesh`、`onSimulationSetToolVisible`、`onSimulationSetSweptVolume`、`onSimulationClearSweptVolume`、`onSimulationShowTool(pose)`（用 `pose.toolToWorld` 列主序发送）同上。
  - `onSimulationClear()`：清空全部普通仿真缓存（pages、index、ref、bounds、eps、tool、swept、stockPose=identity、stockVisible=true），广播 `sim.clear` 文本。
- 快照：在 `machine.*` 之前/之后按 spec 顺序发送已缓存的 `sim.stockRef`、`sim.pages.set`（fit=false）、`sim.tool.mesh/pose/visible`、`sim.swept.set`、`sim.stock.pose/visible`、`sim.smooth`、`sim.state`；未缓存的不发。
- `sim.state`：连接 `SimulationController` 信号（`runningChanged,statusChanged,progressChanged,currentStepChanged,totalStepsChanged,displayStepChanged,scrubEnabledChanged,elapsedSecondsChanged,remainingSecondsChanged,timelinePlayingChanged,playbackSpeedChanged,showToolChanged,showSweptVolumeChanged,stockVisible? 无信号→用 `stockVisible()` 读值并靠 setStockVisible 调用后手动发；dexelStepChanged,finalOnlyChanged,threeAxisModelChanged,exportBusyChanged,exportReadyChanged,exportStatusChanged`）→ 0ms 合并后广播一次 JSON（字段集合照 spec）。`simulation` 属性 setter 时重新连接并广播初始 state。
- 命令实现：
  - `sim.toggleTimeline` → `simulation->toggleTimelinePlayback()`
  - `sim.playTimeline` → `playTimeline()`；`sim.pauseTimeline` → `pauseTimeline()`
  - `sim.seek {step:int}` → `simulation->seek(step)`
  - `sim.setSpeed {speed:double}` → `simulation->setPlaybackSpeed(speed)`
  - `sim.setShowTool {on}` → `simulation->setShowTool(on)`
  - `sim.setStockVisible {on}` → `simulation->setStockVisible(on)`（调用后立即广播一次 `sim.state`）
  - `sim.setSweptVolume {on}` → `simulation->setShowSweptVolume(on)`
  - `sim.setSmoothShading {on}` → `viewport->setSimulationSmoothShading(on)`（其信号会广播 view.config；另广播 `sim.smooth`）
  - 非法参数回 `error`；`simulation` 为空时回 error。
- `SimulationController::setShowTool/setStockVisible/setShowSweptVolume/setPlaybackSpeed` 是 public 非 Q_INVOKABLE（C++ 可直接调用；在 `web_bridge.cpp` include `Gui/SimulationController.h`）。
- `view.config` 已含 `simSmoothShading`；连接 `simulationSmoothShadingChanged` 时同时发送 `{"t":"sim.smooth","on":...}`。

- [ ] **Step 1: 实现 sim feed 槽 + 缓存 + 编码**（按上述规则；编码在 encoder 线程）。
- [ ] **Step 2: 实现 sim.state 合并广播 + 快照顺序补全 + 命令分发**。
- [ ] **Step 3: 构建**

Run: `cmake --build build --config Release --target CAMX`
Expected: 编译成功。

- [ ] **Step 4: 临时协议自检**（无需任务 9 UI）：可用 Node 连 `ws://127.0.0.1:17650/ws`（Node v26 自带 `WebSocket`）打印收到的 `t` 序列；运行一次三轴仿真应看到 `sim.pages.set`、`sim.pages.upsert`、`sim.tool.*`、`sim.state` 等；或在任务 9 完成后做端到端验证。
- [ ] **Step 5: Commit**

```bash
git add src/WebView/web_bridge.h src/WebView/web_bridge.cpp
git commit -m "feat(webview): bridge cutting simulation pages, tool, swept volume and timeline"
```

---

### Task 9: 前端普通仿真图层与渲染层扩展

**Files:**
- Create: `web/viewer/js/sim.js`（普通仿真图层状态 + GPU 资源/消息处理）
- Modify: `web/viewer/js/{protocol,scene,main,shaders,mesh}.js`

**Interfaces:**
- Consumes: Task 5 的 Scene/GpuMesh/相机/渲染循环与协议解析；Task 8 的消息。
- 消息处理：
  - `sim.stockRef`：记下参考网格（仅用于状态/调试，分类在服务端完成）；`mesh:null` 清掉。
  - `sim.pages.set`：清空旧页并释放 GPU 资源；为每页创建 `GpuMesh`（groups `stock`/`cut`，材质：毛坯色 `#0AAEEE`/切削色 `#7C3AED`、哑光/光滑由 `smoothShading` 控制、双面）；存页 bounds（用协议 `bounds`）；`fit==true` 时把相机适配到**所有页 bounds 的并集**乘当前 `stockPose`（不包含模型/机床）。
  - `sim.pages.upsert`：替换对应 key 的页（dispose 旧 GpuMesh），其余不动。
  - `sim.pages.remove`：dispose 并删除 key 页。
  - `sim.clear`：清空 pages/tool 网格/swept、stockPose 归单位阵、stockVisible=true、toolPose 无效；保留 smoothShading 设置。
  - `sim.tool.mesh`：建/替换刀具网格对象（颜色 `(0.95,0.55,0.12)`，材质默认 ambient .22/diffuse .80/specular .45/shininess .45，不透明，不可拾取）；`sim.tool.pose`：缓存局部矩阵；`sim.tool.visible`：布尔。
  - `sim.swept.set` / `sim.swept.clear`：Topmost 层网格（黄色 α=0.22、双面、关闭深度测试、最后绘制）。
  - `sim.stock.pose` / `sim.stock.visible`：毛坯页 + 仿真刀具都乘 stockPose（与 Qt `applySimulationToolTransform` 一致：`world = stockPose * toolLocal`）；页可见性开关只影响毛坯页，不影响刀具。
  - `sim.smooth` / `view.config.simSmoothShading`：切换毛坯页着色（光滑：每角点平滑法线 + 默认高光；哑光：面法线、无高光）。
- 渲染管线：不透明层（模型/机床/毛坯页/刀具）→ 透明层（机床毛坯/工件等，远到近、blend）→ Topmost（扫掠体，深度测试关闭）→ 覆盖物（网格、原点轴、视图立方体）。GPU 资源在页替换/清空时 `deleteBuffer`/`deleteVertexArray`。
- `sim.pages.set` 快照（连接时）重复到达时同样处理（先清空再建）。

- [ ] **Step 1: 实现 Scene 仿真层数据与 GPU 生命周期**（页 Map、tool、swept、pose/visible/smooth）。
- [ ] **Step 2: 实现消息分发与 fit 逻辑**（pages-only bounds 适配）。
- [ ] **Step 3: 实现 Topmost/透明层渲染顺序**并确保 `dispose` 释放 GL 资源。
- [ ] **Step 4: 语法检查 + 构建**

Run: `node --check web/viewer/js/sim.js`（及修改的 js 文件）
Run: `cmake --build build --config Release --target CAMX`
Expected: 成功。

- [ ] **Step 5: Commit**

```bash
git add web/viewer/js
git commit -m "feat(webview): render cutting simulation pages, tool and swept volume"
```

---

### Task 10: 前端覆盖层 UI（工具条/仿真面板/机床面板/状态栏）+ 阶段 B/C 手动验收

**Files:**
- Modify: `web/viewer/js/sim.js`（Task 9 已建；本任务加入 `sim.state`/`machine.state` 镜像与命令发送）
- Modify: `web/viewer/index.html`, `web/viewer/css/style.css`, `web/viewer/js/main.js`

**Interfaces:**
- DOM id 固定：`#toolbar`（`#display-mode` select、`#grid-toggle`、`#origin-toggle`、`#fit-btn`）；`#sim-panel`（`#sim-status`、`#sim-progress`、`#timeline` range、`#play-btn`、`#speed` range、`#sim-tool`、`#sim-stock`、`#sim-swept`、`#sim-smooth` checkbox、`#sim-step`、`#sim-time`）；`#machine-panel`（`#machine-name`、`#machine-info`、`#machine-status`、`#machine-enclosure`、`#machine-tool`、`#machine-stock`、`#machine-workpiece`、`#machine-door`）；`#status-bar`（`#conn-state`、`#fps`、`#counts`）。
- `sim.state` → 更新面板控件/文本（非拖动中时）；命令：时间轴 slider `input` 期间只更新本地显示并置 `scrubbing=true`，`change`/pointerup 发 `{"cmd":"sim.seek","step":n}`；播放按钮发 `sim.toggleTimeline`；speed slider 发 `sim.setSpeed`（0.02..1.0）；checkbox 发对应 `sim.set*`/`machine.set*`；`view.config` → 回显 display mode select（按 `isMeshModel` enable 形状 4 项或网格 4 项；label：线框/隐藏线/着色/着色带边/网格线框/网格着色/网格实体/网格收缩）、grid/origin/smooth checkbox；修改这些控件发 `view.setDisplayMode` / `view.setGridVisible` / `view.setOriginVisible` / `sim.setSmoothShading`。`machine.state` → 回显机床名称/信息/状态与 5 个开关（门按钮发 `machine.setDoorOpen`）。
- 控件事件不得触发反馈回环（用 `updatingFromServer` 标志）。
- 无数据时面板可隐藏或禁用对应控件（sim.panel 依据 `sim.state` 存在；machine panel 依据 `machine.state.machineName` 非空）。

- [ ] **Step 1: 实现 `sim.js` 与 DOM 事件绑定**（含回环保护、slider 拖拽逻辑）。
- [ ] **Step 2: 语法检查 + 构建**

Run: `node --check web/viewer/js/sim.js web/viewer/js/main.js`
Run: `cmake --build build --config Release --target CAMX`

- [ ] **Step 3: 阶段 B 手动验收（两窗口并排）**
  1. 运行「3轴综合测试」：毛坯页逐步出现，毛坯/切削配色与 Qt 一致；“只显示最终结果”下完成后再出现；拖动 `#timeline` 回放与 Qt 画面一致；播放/暂停/倍速生效。
  2. 切换 `#sim-smooth` 光滑着色，毛坯明暗与 Qt 切换一致；`#sim-tool`、`#sim-stock`、`#sim-swept` 与 Qt 功能区开关同步（两边互切）。
  3. 运行「S件加工仿真」（五轴）：刀具位姿/毛坯随步变化与 Qt 一致；`fit` 只框毛坯页。
  4. 浏览器刷新后能直接看到当前完整仿真状态。
- [ ] **Step 4: 阶段 C 手动验收**
  1. 加载 Hermle 机床 → 浏览器出现机床部件；运行机床仿真（NC/内置示例）：部件运动、刀具、门滑动、毛坯与理论工件与 Qt 同步。
  2. 操作 `#machine-enclosure/#machine-tool/#machine-stock/#machine-workpiece/#machine-door` 与 Qt 工具栏开关双向同步。
  3. 普通仿真与机床仿真互相切换/重置后无残留对象（页面清空、旧 GPU 缓冲释放；在 DevTools 里确认无报错）。
- [ ] **Step 5: Commit**

```bash
git add web/viewer
git commit -m "feat(webview): add overlay controls for simulation, machine and view state"
```

---

## 阶段 D：拾取交互与导入模型镜像

### Task 11: 浏览器拾取（模式、悬停坐标、高亮、毛坯块高亮）

**Files:**
- Create: `web/viewer/js/picking.js`
- Modify: `web/viewer/js/{main,camera,scene,shaders,index.html,css/style.css}`（工具栏加 `#pick-mode` select，状态栏加 `#coords`）

**Interfaces:**
- `picking.js`:
```js
export function rayFromCss(camera, x, y, cssW, cssH) // 返回 {origin:[3], dir:[3]}
export function pickScene(scene, camera, x, y, cssW, cssH, pickMode)
// 返回 null 或 {layer, objectId, pageKey?, triIndex, point:[x,y,z], edge:[i0,i1], vertex:i}
// 只对可拾取且可见的对象做射线测试：导入模型 + 普通仿真毛坯页；机床部件/刀具/扫掠体不可拾取。
// body 模式命中对象后不再细分；face 返回三角形；edge 返回命中三角形最近边；point 返回最近顶点。
```
- 拾取射线：Möller–Trumbore（不剔背面，双面）；粗筛 AABB；模型需乘逆 model 矩阵（毛坯页需乘逆 stockPose）变换射线，结果点再变回世界坐标。
- 交互（对齐 Qt）：左键按下记录位置；拖动 ≥4 CSS px 进入旋转；松开时若未拖动且 `pickMode != 'none'` 则锁定选中命中图元，点空白清除；悬停（无按键）时每次移动做一次拾取：有命中对象则 `#coords` 显示 `X: <f3>    Y: <f3>    Z: <f3>`（空则清空）；`pickMode != 'none'` 时悬停高亮（青色）：
  - body：整对象重绘为青色（模型/整页毛坯）；
  - face：命中三角形青色覆盖；
  - edge：命中三角形最近边青色线段；
  - point：命中顶点画小方块/点；
  - 选中（点击锁定）与悬停同色青色，悬停优先级低于选中；无拾取模式不画高亮。
  - 毛坯页在 body 模式下高亮整页（与 Qt 整块高亮对应，spec 风险已记录）。
- 高亮绘制：用动态 VBO + 现有着色器/线着色器，带 `gl.polygonOffset` 或 `depthFunc(LEQUAL)`；点用 `gl.POINTS`（`gl_PointSize`）或小四边形。
- 不参与相机旋转：命中视图立方体时优先视图立方体（Task 5 已有）。
- 选择状态在页/模型替换或 `sim.clear`/`machine.clear` 时清空。

- [ ] **Step 1: 实现 `picking.js` 与渲染高亮**
- [ ] **Step 2: 接入鼠标事件状态机**（旋转/拾取阈值 4px；悬停更新坐标；离开画布清空 `#coords`）
- [ ] **Step 3: 工具栏/状态栏 DOM 接线**
- [ ] **Step 4: 验证**

Run: `node --check web/viewer/js/picking.js`（及其余修改文件）
Run: `cmake --build build --config Release --target CAMX`
手动：导入 STL 或运行仿真后，切换体/面/边/点模式，悬停显示与 Qt 同位置坐标（3 位小数）；点击高亮青色；点空白取消；None 模式只显示坐标不高亮；旋转拖动不触发 picking；毛坯页在体模式整页高亮。

- [ ] **Step 5: Commit**

```bash
git add web/viewer
git commit -m "feat(webview): add WebGL2 ray picking, highlight and hover coordinates"
```

---

### Task 12: 导入模型镜像 + 显示模式同步 + 最终验收

**Files:**
- Create: `src/Graphics/shape_to_mesh.h`, `src/Graphics/shape_to_mesh.cpp`（`src/Graphics/CMakeLists.txt` 已 glob `*.cpp`，确认自动编入 `camx_graphics`）
- Modify: `src/Gui/GraphicsViewport.{h,cpp}`（`setShape` / `setDocument` 成功后提取 `TriMesh` 并在 GUI 线程调用 `m_feed->onModelMeshChanged`；无模型/清空时 `onModelCleared`；具体回调需经 `QMetaObject::invokeMethod(viewport, lambda, Qt::QueuedConnection)` 回 GUI 线程）
- Modify: `src/WebView/web_bridge.{h,cpp}`（`onModelMeshChanged/onModelCleared`、`model.set/model.clear`、快照、`view.config` 已有 `isMeshModel/displayMode`）
- Modify: `web/viewer/js/{main,scene,protocol,sim}.js` + `index.html`/`css`（模型图层 + 显示模式过滤/回显）

**Interfaces:**
- `shape_to_mesh.h`：
```cpp
// 对 shape 三角化并导出世界坐标三角网格（含 TopLoc 变换、面朝向修正）。
// deflection 为相对线性偏差；失败返回 false 并清空 out。
namespace Mayo {
bool triMeshFromShape(const TopoDS_Shape& shape, camx::sim::TriMesh& out,
                      double deflection = 0.0); // 0 = 按 bbox 对角线 * 0.002 自动取
}
```
  实现：`BRepMesh_IncrementalMesh(shape, defl, Standard_False, 0.5, Standard_True)`；`TopExp_Explorer` 遍历 `TopAbs_FACE`；`BRep_Tool::Triangulation(face, loc)`；节点经 `loc.Transformation()`；`face.Orientation() == TopAbs_REVERSED` 时交换三角形后两个索引；跳过无三角化/退化面。用 `BRep_Tool::Triangulation` 后确保不重复 mesh 已有三角化。
- `GraphicsViewport`：在 `setShape` 成功建立对象后、`setDocument` 成功后取 `m_currentShape` 调 `Mayo::triMeshFromShape(m_currentShape, mesh)`（可放渲染线程；对已三角化 shape 直接提取）；把结果包成 `shared_ptr<const TriMesh>` 并通过 `QMetaObject::invokeMethod(m_viewport, [vp, mesh]{ vp->publishModelMesh(mesh); }, Qt::QueuedConnection)` 回到 GUI 线程；`GraphicsViewport::publishModelMesh` 调用 `if (m_feed) m_feed->onModelMeshChanged(mesh)`。`clearCurrentObjects` 清空导入模型时（非替换流程中的暂态可跳过——由调用方显式判断）发 `onModelCleared`；导入失败不改变现有模型与浏览器模型。不要把刀具库预览（`setToolParts`/`displayToolShape`）当模型镜像（这些只发生在预览视口，主视口不会走）。
- WebBridge：缓存 `std::shared_ptr<const TriMesh> m_modelMesh`；`onModelMeshChanged` 广播二进制 `model.set`（`{t, meshes:[meshDesc]}`，单 `default` 索引组）；空网格或 `onModelCleared` 时清缓存并广播文本 `model.clear`；快照在 `view.config` 之后发送 `model.set`（若有）。`view.config` 的 `isMeshModel` / `displayMode` 已由 Task 4 连接 `isMeshModelChanged` 与 `displayModeChanged` 广播（确认已实现，缺则补上）。
- 前端：`model.set/clear` 建/替换/释放模型对象（灰色金属感材质，可两面色；不透明；可拾取）；显示模式只作用于模型对象（共享 shaders 模式分支：0 线框 / 1 消隐（背景色填充+写深度后画边）/ 2 着色 / 3 着色+边（polygonOffset）/ 4 网格线框 / 5 网格着色（平滑）/ 6 网格实体（平面法线）/ 7 网格收缩（每三角形向质心收缩约 0.8，通过每三角形质心属性在顶点着色器实现））；`#display-mode` 按 `isMeshModel` 只启用 0–3 或 4–7 并回显 `view.config.displayMode`；切换发 `view.setDisplayMode`（C++ 对不适用模式忽略并回写生效值）。模型替换/清空时清除对其的选中状态。
- 本地 STL 拖拽查看为 spec 可选，不在本计划内。

- [ ] **Step 1: 实现 `shape_to_mesh` 并在 `GraphicsViewport` 提取/上报**（先确保 `setShape`/`setDocument` 两条路径与 `clear` 路径正确）。
- [ ] **Step 2: 实现 `WebBridge` 模型消息、缓存与快照**。
- [ ] **Step 3: 实现前端模型图层与 8 种显示模式、显示模式联动**。
- [ ] **Step 4: 构建与语法检查**

Run: `cmake --build build --config Release --target CAMX`
Run: `node --check <修改的 js>`

- [ ] **Step 5: 最终手动验收（对照 spec 验收清单逐项）**
  1. 分别导入 STL 与 STEP（或 IGES/BRep）：浏览器出现同一模型；8 种显示模式（按类型 4 项）与 Qt 效果对应；网格/坐标系同步；视图立方体、旋转/平移/框选/滚轮、适配合适。
  2. 模型 + 普通仿真同时存在：首帧仿真 fit 只框毛坯页；毛坯配色/刀具/扫掠体/时间轴/倍速/开关正确；拾取与坐标正确。
  3. 机床仿真（Hermle）：装配、部件运动、门、毛坯/理论工件、开关、时间轴与 Qt 同步；普通↔机床↔同框模式切换后浏览器状态正确。
  4. 刷新、多标签页、断开 CAMX、重启 CAMX 重连：快照完整；退出 CAMX 后页面显示断开遮罩；无 JS/WebGL 控制台报错。
  5. 性能观察：五轴逐段播放时 Qt 窗口无明显卡顿；反复替换页面/模型后浏览器内存不持续增长。
- [ ] **Step 6: Commit**

```bash
git add src/Graphics src/Gui/GraphicsViewport.h src/Gui/GraphicsViewport.cpp src/WebView web/viewer
git commit -m "feat(webview): mirror imported model with display modes and finalize viewer"
```
