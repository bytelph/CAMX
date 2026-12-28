#include "WebView/web_protocol.h"

#include <QJsonArray>
#include <QJsonDocument>

#include <cstring>

namespace camx::web {

namespace {

void appendF32(QByteArray& out, float v)
{
    char buf[4];
    std::memcpy(buf, &v, 4); // x86_64 小端
    out.append(buf, 4);
}

void appendU32(QByteArray& out, std::uint32_t v)
{
    char buf[4];
    buf[0] = char(v & 0xFF);
    buf[1] = char((v >> 8) & 0xFF);
    buf[2] = char((v >> 16) & 0xFF);
    buf[3] = char((v >> 24) & 0xFF);
    out.append(buf, 4);
}

void appendU16(QByteArray& out, quint16 v)
{
    out.append(char(v & 0xFF));
    out.append(char((v >> 8) & 0xFF));
}

} // namespace

QByteArray packVec3(const std::vector<camx::sim::Vec3>& v)
{
    QByteArray out;
    out.resize(int(v.size() * 12));
    char* p = out.data();
    for (const auto& pt : v) {
        const float xyz[3] = {float(pt.x), float(pt.y), float(pt.z)};
        std::memcpy(p, xyz, 12);
        p += 12;
    }
    return out;
}

QByteArray packTriangles(const std::vector<std::array<std::uint32_t, 3>>& tris)
{
    QByteArray out;
    out.reserve(int(tris.size() * 12));
    for (const auto& t : tris) {
        appendU32(out, t[0]);
        appendU32(out, t[1]);
        appendU32(out, t[2]);
    }
    return out;
}

QByteArray packMat4(const camx::sim::Mat4& m)
{
    QByteArray out;
    out.resize(64);
    char* p = out.data();
    for (int i = 0; i < 16; ++i) {
        const float f = float(m.m[i]);
        std::memcpy(p, &f, 4);
        p += 4;
    }
    return out;
}

QByteArray packMat4s(const std::vector<camx::sim::Mat4>& ms)
{
    QByteArray out;
    out.resize(int(ms.size() * 64));
    char* p = out.data();
    for (const auto& m : ms) {
        for (int i = 0; i < 16; ++i) {
            const float f = float(m.m[i]);
            std::memcpy(p, &f, 4);
            p += 4;
        }
    }
    return out;
}

QByteArray makeBinaryFrame(QJsonObject header, const QList<QByteArray>& blobs)
{
    QJsonArray entries;
    qint64 off = 0;
    for (const QByteArray& b : blobs) {
        QJsonObject e;
        e.insert(QStringLiteral("off"), double(off));
        e.insert(QStringLiteral("len"), double(b.size()));
        entries.append(e);
        off += b.size();
    }
    header.insert(QStringLiteral("blobs"), entries);
    QByteArray json = QJsonDocument(header).toJson(QJsonDocument::Compact);
    // 4 字节对齐 JSON 区，使后面的 float32/uint32 blob 在浏览器里可直接零拷贝视图；
    // JSON 解析器忽略尾部空白。
    while (json.size() % 4 != 0) json.append(' ');
    QByteArray frame;
    frame.reserve(4 + json.size() + int(off));
    appendU32(frame, static_cast<std::uint32_t>(json.size()));
    frame.append(json);
    for (const QByteArray& b : blobs) frame.append(b);
    return frame;
}

QByteArray makeTextFrame(const QJsonObject& msg)
{
    return QJsonDocument(msg).toJson(QJsonDocument::Compact);
}

} // namespace camx::web
