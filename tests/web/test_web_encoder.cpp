// WebEncoder / web_protocol 单元测试：帧布局、数值打包、FIFO 顺序与线程归属。
#include "WebView/web_encoder.h"
#include "WebView/web_protocol.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QThread>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__,      \
                         #cond);                                                         \
            ++g_failures;                                                                \
        }                                                                                \
    } while (0)

float readF32(const QByteArray& b, int pos)
{
    float f = 0;
    std::memcpy(&f, b.constData() + pos, 4);
    return f;
}

quint32 readU32(const QByteArray& b, int pos)
{
    return quint32(quint8(b[pos])) | (quint32(quint8(b[pos + 1])) << 8) |
           (quint32(quint8(b[pos + 2])) << 16) | (quint32(quint8(b[pos + 3])) << 24);
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);

    // —— 打包 ——
    const QByteArray pv = camx::web::packVec3({{1.0, 2.0, 3.0}, {4.5, -5.0, 6.0}});
    CHECK(pv.size() == 24);
    CHECK(readF32(pv, 0) == 1.0f && readF32(pv, 4) == 2.0f && readF32(pv, 8) == 3.0f);
    CHECK(readF32(pv, 12) == 4.5f && readF32(pv, 16) == -5.0f && readF32(pv, 20) == 6.0f);

    const QByteArray pt = camx::web::packTriangles({{1, 2, 3}, {4, 5, 6}});
    CHECK(pt.size() == 24);
    CHECK(readU32(pt, 0) == 1 && readU32(pt, 4) == 2 && readU32(pt, 8) == 3);
    CHECK(readU32(pt, 12) == 4 && readU32(pt, 16) == 5 && readU32(pt, 20) == 6);

    const camx::sim::Mat4 id = camx::sim::Mat4::identity();
    const QByteArray pm = camx::web::packMat4(id);
    CHECK(pm.size() == 64);
    for (int i = 0; i < 16; ++i)
        CHECK(readF32(pm, i * 4) == ((i % 5 == 0) ? 1.0f : 0.0f));
    const QByteArray pms = camx::web::packMat4s({id, id});
    CHECK(pms.size() == 128);

    // —— 二进制帧布局 ——
    QJsonObject hdr{{"t", "x"}};
    QByteArray blob0(3, 'a');
    QByteArray blob1(4, 'b');
    const QByteArray frame = camx::web::makeBinaryFrame(hdr, {blob0, blob1});
    CHECK(frame.size() > 4);
    const quint32 jsonLen = readU32(frame, 0);
    CHECK(int(jsonLen) + 4 + 7 == frame.size());
    const QByteArray jsonBytes = frame.mid(4, int(jsonLen));
    QJsonParseError perr{};
    const QJsonDocument doc = QJsonDocument::fromJson(jsonBytes, &perr);
    CHECK(perr.error == QJsonParseError::NoError);
    const QJsonObject obj = doc.object();
    CHECK(obj.value("t").toString() == "x");
    const QJsonArray blobs = obj.value("blobs").toArray();
    CHECK(blobs.size() == 2);
    CHECK(blobs[0].toObject().value("off").toInt() == 0);
    CHECK(blobs[0].toObject().value("len").toInt() == 3);
    CHECK(blobs[1].toObject().value("off").toInt() == 3);
    CHECK(blobs[1].toObject().value("len").toInt() == 4);
    CHECK(frame.mid(4 + int(jsonLen), 7) == QByteArray("aaabbbb"));

    const QByteArray text = camx::web::makeTextFrame(QJsonObject{{"t", "pong"}});
    CHECK(QJsonDocument::fromJson(text).object().value("t").toString() == "pong");

    // —— WebEncoder FIFO / 线程归属 ——
    WebEncoder enc;
    QStringList got;
    bool wrongThread = false;
    QObject::connect(&enc, &WebEncoder::frameReady, [&](const QByteArray& f) {
        if (QThread::currentThread() != app.thread()) wrongThread = true;
        got.append(QString::fromUtf8(f));
    });
    enc.post([] {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return QByteArray("first");
    });
    enc.post([] { return QByteArray("second"); });
    QElapsedTimer t;
    t.start();
    while (got.size() < 2 && t.elapsed() < 4000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        QThread::msleep(1);
    }
    CHECK(got.size() == 2);
    if (got.size() == 2) {
        CHECK(got[0] == "first");
        CHECK(got[1] == "second");
    }
    CHECK(!wrongThread);

    if (g_failures > 0) {
        std::fprintf(stderr, "%d check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("test_web_encoder: all checks passed\n");
    return 0;
}
