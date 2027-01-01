// WebBridge 快照协议集成测试：直接调用 ViewportFeed 槽喂入机床/普通仿真/模型数据，
// 通过真实 WebSocket 客户端读取快照并校验消息类型与网格/分组 blob。
#include "WebView/web_bridge.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTcpSocket>
#include <QThread>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <set>

namespace {

int g_failures = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "CHECK failed %s:%d: %s\n", __FILE__, __LINE__, #c); ++g_failures; } } while (0)

bool waitFor(const std::function<bool()>& pred, int ms = 8000)
{
    QElapsedTimer t; t.start();
    while (!pred()) {
        if (t.elapsed() > ms) return false;
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        QThread::msleep(1);
    }
    return true;
}

camx::sim::TriMesh cubeMesh(double s)
{
    using namespace camx::sim;
    TriMesh m;
    const Vec3 c[8] = {{0,0,0},{s,0,0},{s,s,0},{0,s,0},{0,0,s},{s,0,s},{s,s,s},{0,s,s}};
    const int faces[6][4] = {{0,2,1,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
    for (const auto& f : faces) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        for (int k = 0; k < 4; ++k) m.vertices.push_back(c[f[k]]);
        m.triangles.push_back({base, base + 1, base + 2});
        m.triangles.push_back({base, base + 2, base + 3});
    }
    return m;
}

QByteArray handshake()
{
    return QByteArray("GET /ws HTTP/1.1\r\nHost: 127.0.0.1\r\nUpgrade: websocket\r\n"
                      "Connection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                      "Sec-WebSocket-Version: 13\r\n\r\n");
}

// 读取一个完整的服务端帧；返回 opcode，payload 写入 out。
bool readFrame(QTcpSocket& s, QByteArray& buf, quint8* opcode, QByteArray* payload,
               int timeoutMs = 6000)
{
    QElapsedTimer t; t.start();
    auto need = [&](int n) {
        while (buf.size() < n) {
            if (t.elapsed() > timeoutMs) return false;
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
            if (s.bytesAvailable() > 0) buf.append(s.readAll());
            else QThread::msleep(1);
        }
        return true;
    };
    if (!need(2)) return false;
    const quint8 b0 = quint8(buf[0]);
    quint64 len = quint8(buf[1]) & 0x7F;
    int pos = 2;
    if (len == 126) {
        if (!need(4)) return false;
        len = (quint64(quint8(buf[2])) << 8) | quint64(quint8(buf[3]));
        pos = 4;
    } else if (len == 127) {
        if (!need(10)) return false;
        len = 0;
        for (int i = 0; i < 8; ++i) len = (len << 8) | quint64(quint8(buf[2 + i]));
        pos = 10;
    }
    if (len > 64u * 1024u * 1024u) return false;
    if (!need(pos + int(len))) return false;
    *opcode = b0 & 0x0F;
    *payload = buf.mid(pos, int(len));
    buf.remove(0, pos + int(len));
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);

    WebBridge bridge;
    using namespace camx::sim;

    const TriMesh cube = cubeMesh(10.0);
    const Aabb bounds = cube.boundingBox();

    // 机床：部件 + 变换 + 可见性 + 刀具 + 毛坯
    MachinePartMesh part;
    part.id = 3; part.mesh = cube; part.r = 0.5f; part.g = 0.25f; part.b = 0.75f;
    part.transparency = 0.2;
    bridge.onMachineSetParts({part});
    bridge.onMachineSetPartTransforms({Mat4::identity() * Mat4::translation({1, 2, 3})});
    bridge.onMachineSetVisibility({true});
    bridge.onMachineSetToolMesh(cube);
    bridge.onMachineSetToolPose(Mat4::identity());
    bridge.onMachineSetToolVisible(true);
    bridge.onMachineSetStockMesh(cube);
    bridge.onMachineSetStockPose(Mat4::identity());
    bridge.onMachineSetStockVisible(true);

    // 普通仿真：先不给参考网格（首帧合并页自建索引），页内加一个盒内三角形（非毛坯面）。
    TriMesh pageMesh = cube;
    {
        const std::uint32_t base = static_cast<std::uint32_t>(pageMesh.vertices.size());
        pageMesh.vertices.push_back({2, 2, 5});
        pageMesh.vertices.push_back({4, 2, 5});
        pageMesh.vertices.push_back({2, 4, 5});
        pageMesh.triangles.push_back({base, base + 1, base + 2});
    }
    std::vector<ChunkPageMesh> pages;
    pages.push_back({ChunkCoord{0, 0, 0}, std::make_shared<const TriMesh>(pageMesh)});
    bridge.onSimulationSetPages(bounds, pages, true);
    bridge.onSimulationSetToolMesh(cube);
    bridge.onSimulationShowTool(makeToolPose({1, 2, 3}, {0, 0, 1}));
    bridge.onSimulationSetToolVisible(true);
    bridge.onSimulationSetStockPose(Mat4::identity());
    bridge.onSimulationSetStockVisible(true);

    // 导入模型
    bridge.onModelMeshChanged(std::make_shared<const TriMesh>(cube));

    bridge.start();
    CHECK(bridge.listening());
    if (!bridge.listening()) {
        std::fprintf(stderr, "start failed: %s\n", qPrintable(bridge.lastError()));
        return 2;
    }

    QTcpSocket sock;
    sock.connectToHost(QHostAddress::LocalHost, bridge.port());
    CHECK(waitFor([&] { return sock.state() == QAbstractSocket::ConnectedState; }));
    sock.write(handshake());
    sock.flush();

    QByteArray buf;
    // 读握手响应
    CHECK(waitFor([&] {
        if (sock.bytesAvailable() > 0) buf.append(sock.readAll());
        return buf.contains("\r\n\r\n");
    }));
    const int hdrEnd = buf.indexOf("\r\n\r\n") + 4;
    const QByteArray hdr = buf.left(hdrEnd);
    buf.remove(0, hdrEnd);
    CHECK(hdr.startsWith("HTTP/1.1 101"));

    std::set<QString> seen;
    bool pagesGroupsOk = false;
    bool partsOk = false;
    bool modelOk = false;
    bool toolPoseOk = false;
    bool pageSnapshotAllStock = false;
    bool lateRefUpsertOk = false;

    for (int i = 0; i < 80; ++i) {
        quint8 op = 0;
        QByteArray payload;
        if (!readFrame(sock, buf, &op, &payload, 700)) break;
        if (op == 0x1) {
            const QJsonObject o = QJsonDocument::fromJson(payload).object();
            const QString t = o.value("t").toString();
            if (!t.isEmpty()) seen.insert(t);
        } else if (op == 0x2) {
            CHECK(payload.size() >= 4);
            const quint32 jl = quint32(quint8(payload[0])) | (quint32(quint8(payload[1])) << 8) |
                               (quint32(quint8(payload[2])) << 16) | (quint32(quint8(payload[3])) << 24);
            CHECK(jl % 4 == 0);
            const QJsonObject o = QJsonDocument::fromJson(payload.mid(4, int(jl))).object();
            const QString t = o.value("t").toString();
            seen.insert(t);
            const QJsonArray blobs = o.value("blobs").toArray();
            const int blobBase = 4 + int(jl);
            auto blobData = [&](int idx) {
                const QJsonObject b = blobs[idx].toObject();
                return payload.mid(blobBase + b.value("off").toInt(), b.value("len").toInt());
            };
            if (t == "sim.pages.set") {
                const QJsonArray ps = o.value("pages").toArray();
                CHECK(ps.size() == 1);
                const QJsonObject po = ps[0].toObject();
                CHECK(po.value("key").toArray().size() == 3);
                const QJsonObject mesh = o.value("meshes").toArray()[po.value("mesh").toInt()].toObject();
                CHECK(mesh.value("vertexCount").toInt() == int(pageMesh.vertices.size()));
                const QJsonArray groups = mesh.value("groups").toArray();
                QStringList names;
                int stockBytes = -1, cutBytes = -1;
                for (const auto& gv : groups) {
                    const QJsonObject g = gv.toObject();
                    const QString gn = g.value("name").toString();
                    names << gn;
                    const QByteArray ib = blobData(g.value("i").toInt());
                    CHECK(ib.size() % 12 == 0);
                    if (gn == "stock") stockBytes = ib.size();
                    if (gn == "cut") cutBytes = ib.size();
                    CHECK(blobData(mesh.value("v").toInt()).size() ==
                          int(pageMesh.vertices.size()) * 12);
                }
                pagesGroupsOk = names.contains("stock") && names.contains("cut");
                // 无参考网格：首帧合并页自建索引 -> 盒内三角形也被视为毛坯面（13 stock / 0 cut）。
                pageSnapshotAllStock = stockBytes == 13 * 12 && cutBytes == 0;
            } else if (t == "sim.pages.upsert") {
                const QJsonArray ps = o.value("pages").toArray();
                CHECK(ps.size() == 1);
                const QJsonObject po = ps[0].toObject();
                const QJsonObject mesh = o.value("meshes").toArray()[po.value("mesh").toInt()].toObject();
                int stockBytes = -1, cutBytes = -1;
                for (const auto& gv : mesh.value("groups").toArray()) {
                    const QJsonObject g = gv.toObject();
                    const QByteArray ib = blobData(g.value("i").toInt());
                    if (g.value("name").toString() == "stock") stockBytes = ib.size();
                    if (g.value("name").toString() == "cut") cutBytes = ib.size();
                }
                // 晚到参考网格（立方体）：盒内三角形改判为切削面（12 stock / 1 cut）。
                lateRefUpsertOk = stockBytes == 12 * 12 && cutBytes == 1 * 12;
            } else if (t == "machine.parts.set") {
                const QJsonArray parts = o.value("parts").toArray();
                CHECK(parts.size() == 1);
                const QJsonObject p = parts[0].toObject();
                CHECK(p.value("id").toInt() == 3);
                partsOk = std::fabs(p.value("transparency").toDouble() - 0.2) < 1e-9 &&
                          p.value("mesh").isDouble();
            } else if (t == "model.set") {
                modelOk = o.value("meshes").toArray().size() == 1;
            } else if (t == "sim.tool.pose") {
                const QByteArray mb = blobData(o.value("m").toInt());
                CHECK(mb.size() == 64);
                float f[16];
                std::memcpy(f, mb.constData(), 64);
                // translation(1,2,3): column-major m[12..14]
                toolPoseOk = std::fabs(f[12] - 1.0f) < 1e-5f && std::fabs(f[13] - 2.0f) < 1e-5f &&
                             std::fabs(f[14] - 3.0f) < 1e-5f && std::fabs(f[15] - 1.0f) < 1e-5f;
            }
        }
    }

    CHECK(seen.count("hello") == 1);
    CHECK(seen.count("view.config") == 1);
    CHECK(seen.count("machine.state") == 1);
    CHECK(seen.count("sim.state") == 1);
    CHECK(seen.count("model.set") == 1);
    CHECK(seen.count("machine.parts.set") == 1);
    CHECK(seen.count("machine.parts.transforms") == 1);
    CHECK(seen.count("machine.tool.mesh") == 1);
    CHECK(seen.count("sim.pages.set") == 1);
    CHECK(seen.count("sim.tool.mesh") == 1);
    CHECK(seen.count("sim.stock.pose") == 1);
    CHECK(pagesGroupsOk);
    CHECK(partsOk);
    CHECK(modelOk);
    CHECK(toolPoseOk);
    CHECK(pageSnapshotAllStock);

    // 晚到参考网格：应广播 sim.stockRef + sim.pages.upsert（重新分类）。
    bridge.onSimulationSetStockReferenceMesh(cube);
    bool sawUpsert = false;
    for (int i = 0; i < 20; ++i) {
        quint8 op = 0;
        QByteArray payload;
        if (!readFrame(sock, buf, &op, &payload, 700)) break;
        if (op != 0x2) continue;
        const quint32 jl = quint32(quint8(payload[0])) | (quint32(quint8(payload[1])) << 8) |
                           (quint32(quint8(payload[2])) << 16) | (quint32(quint8(payload[3])) << 24);
        const QJsonObject o = QJsonDocument::fromJson(payload.mid(4, int(jl))).object();
        if (o.value("t").toString() != "sim.pages.upsert") continue;
        sawUpsert = true;
        const QJsonArray blobs = o.value("blobs").toArray();
        const int blobBase = 4 + int(jl);
        auto blobData = [&](int idx) {
            const QJsonObject b = blobs[idx].toObject();
            return payload.mid(blobBase + b.value("off").toInt(), b.value("len").toInt());
        };
        const QJsonObject po = o.value("pages").toArray()[0].toObject();
        const QJsonObject mesh = o.value("meshes").toArray()[po.value("mesh").toInt()].toObject();
        int stockBytes = -1, cutBytes = -1;
        for (const auto& gv : mesh.value("groups").toArray()) {
            const QJsonObject g = gv.toObject();
            const QByteArray ib = blobData(g.value("i").toInt());
            if (g.value("name").toString() == "stock") stockBytes = ib.size();
            if (g.value("name").toString() == "cut") cutBytes = ib.size();
        }
        lateRefUpsertOk = stockBytes == 12 * 12 && cutBytes == 1 * 12;
        break;
    }
    CHECK(sawUpsert);
    CHECK(lateRefUpsertOk);

    bridge.stop();
    CHECK(!bridge.listening());

    if (g_failures > 0) {
        std::fprintf(stderr, "%d check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("test_web_bridge: all checks passed (unique msg types: %d)\n", int(seen.size()));
    return 0;
}
