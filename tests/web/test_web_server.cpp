// WebServer 单元测试：HTTP/WebSocket 握手、分片、大帧、ping/pong、多客户端、端口顺延。
#include "WebView/web_server.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QElapsedTimer>
#include <QHostAddress>
#include <QTcpServer>
#include <QTcpSocket>
#include <QThread>

#include <cstdio>
#include <cstdlib>
#include <functional>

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

bool waitFor(const std::function<bool()>& pred, int ms = 4000)
{
    QElapsedTimer t;
    t.start();
    while (!pred()) {
        if (t.elapsed() > ms) return false;
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        QThread::msleep(1);
    }
    return true;
}

void pump(int ms = 50)
{
    QElapsedTimer t;
    t.start();
    while (t.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        QThread::msleep(1);
    }
}

QByteArray clientFrame(quint8 opcode, const QByteArray& payload, bool fin = true,
                       bool mask = true)
{
    QByteArray f;
    f.append(char((fin ? 0x80 : 0) | (opcode & 0x0F)));
    const quint64 len = quint64(payload.size());
    const quint8 maskBit = mask ? 0x80 : 0x00;
    if (len <= 125) {
        f.append(char(maskBit | len));
    } else if (len <= 65535) {
        f.append(char(maskBit | 126));
        f.append(char((len >> 8) & 0xFF));
        f.append(char(len & 0xFF));
    } else {
        f.append(char(maskBit | 127));
        for (int i = 7; i >= 0; --i) f.append(char((len >> (8 * i)) & 0xFF));
    }
    const quint8 key[4] = {0x12, 0x34, 0x56, 0x78};
    if (mask) {
        f.append(reinterpret_cast<const char*>(key), 4);
        for (int i = 0; i < payload.size(); ++i)
            f.append(char(payload[i] ^ key[i % 4]));
    } else {
        f.append(payload);
    }
    return f;
}

struct ServerFrame {
    bool ok = false;
    quint8 opcode = 0;
    QByteArray payload;
};

ServerFrame readServerFrame(QTcpSocket& s, QByteArray& buf, int timeoutMs = 4000)
{
    ServerFrame out;
    QElapsedTimer t;
    t.start();
    auto need = [&](int n) {
        while (buf.size() < n) {
            if (t.elapsed() > timeoutMs) return false;
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
            if (s.bytesAvailable() > 0) buf.append(s.readAll());
            else QThread::msleep(1);
        }
        return true;
    };
    if (!need(2)) return out;
    const quint8 b0 = quint8(buf[0]);
    const quint8 b1 = quint8(buf[1]);
    const quint8 opcode = b0 & 0x0F;
    if (b1 & 0x80) return out; // 服务端帧不应掩码
    quint64 len = b1 & 0x7F;
    int pos = 2;
    if (len == 126) {
        if (!need(4)) return out;
        len = (quint64(quint8(buf[2])) << 8) | quint64(quint8(buf[3]));
        pos = 4;
    } else if (len == 127) {
        if (!need(10)) return out;
        len = 0;
        for (int i = 0; i < 8; ++i)
            len = (len << 8) | quint64(quint8(buf[2 + i]));
        pos = 10;
    }
    if (len > 64u * 1024u * 1024u) return out;
    if (!need(pos + int(len))) return out;
    out.ok = true;
    out.opcode = opcode;
    out.payload = buf.mid(pos, int(len));
    buf.remove(0, pos + int(len));
    return out;
}

QByteArray readHttpHeaders(QTcpSocket& s, QByteArray& buf, int timeoutMs = 4000)
{
    QElapsedTimer t;
    t.start();
    while (!buf.contains("\r\n\r\n")) {
        if (t.elapsed() > timeoutMs) return {};
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        if (s.bytesAvailable() > 0) buf.append(s.readAll());
        else QThread::msleep(1);
    }
    const int idx = buf.indexOf("\r\n\r\n") + 4;
    const QByteArray header = buf.left(idx);
    buf.remove(0, idx);
    return header;
}

QByteArray handshakeRequest(const QByteArray& key = "dGhlIHNhbXBsZSBub25jZQ==")
{
    return QByteArray("GET /ws HTTP/1.1\r\nHost: 127.0.0.1\r\nUpgrade: websocket\r\n"
                      "Connection: Upgrade\r\nSec-WebSocket-Key: ") +
           key + "\r\nSec-WebSocket-Version: 13\r\n\r\n";
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);

    WebServer server;
    QString err;
    if (!server.start(18300, &err)) {
        std::fprintf(stderr, "WebServer start failed: %s\n", qPrintable(err));
        return 2;
    }
    CHECK(server.isListening());
    CHECK(server.port() >= 18300 && server.port() <= 18310);

    QByteArray textReceived;
    int textCount = 0;
    QByteArray binReceived;
    int binCount = 0;
    int connectedCount = 0;
    int disconnectedCount = 0;
    QObject::connect(&server, &WebServer::textMessage, [&](int, const QByteArray& d) {
        textReceived = d;
        ++textCount;
    });
    QObject::connect(&server, &WebServer::binaryMessage, [&](int, const QByteArray& d) {
        binReceived = d;
        ++binCount;
    });
    QObject::connect(&server, &WebServer::clientConnected, [&](int) { ++connectedCount; });
    QObject::connect(&server, &WebServer::clientDisconnected, [&](int) { ++disconnectedCount; });

    // 1) 握手
    QTcpSocket c1;
    c1.connectToHost(QHostAddress::LocalHost, server.port());
    CHECK(waitFor([&] { return c1.state() == QAbstractSocket::ConnectedState; }));
    c1.write(handshakeRequest());
    c1.flush();
    QByteArray buf1;
    const QByteArray resp = readHttpHeaders(c1, buf1);
    CHECK(resp.startsWith("HTTP/1.1 101"));
    CHECK(resp.contains("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo="));
    CHECK(waitFor([&] { return connectedCount == 1; }));
    CHECK(server.clientCount() == 1);

    // 2) 分片文本帧
    c1.write(clientFrame(0x1, "{\"cmd\"", false));
    c1.write(clientFrame(0x0, ":\"ping\"}", true));
    c1.flush();
    CHECK(waitFor([&] { return textCount == 1; }));
    CHECK(textReceived == "{\"cmd\":\"ping\"}");

    // 3) 服务端广播：文本 + 200B 二进制(16 位长度) + 70000B 二进制(64 位长度)
    buf1.clear();
    server.broadcastText("{\"t\":\"hello\"}");
    ServerFrame f = readServerFrame(c1, buf1);
    CHECK(f.ok && f.opcode == 0x1 && f.payload == "{\"t\":\"hello\"}");

    QByteArray b200(200, '\0');
    for (int i = 0; i < b200.size(); ++i) b200[i] = char(i * 7 + 3);
    server.broadcastBinary(b200);
    f = readServerFrame(c1, buf1);
    CHECK(f.ok && f.opcode == 0x2 && f.payload == b200);

    QByteArray b70k(70000, '\0');
    for (int i = 0; i < b70k.size(); ++i) b70k[i] = char((i * 13 + 5) & 0xFF);
    server.broadcastBinary(b70k);
    f = readServerFrame(c1, buf1, 8000);
    CHECK(f.ok && f.opcode == 0x2 && f.payload == b70k);

    // 4) 客户端二进制帧(300B，16 位长度编码)，验证收完整
    QByteArray c300(300, '\0');
    for (int i = 0; i < c300.size(); ++i) c300[i] = char((i * 3) & 0xFF);
    c1.write(clientFrame(0x2, c300, true, true));
    c1.flush();
    CHECK(waitFor([&] { return binCount == 1; }));
    CHECK(binReceived == c300);

    // 5) ping -> pong 回声
    buf1.clear();
    c1.write(clientFrame(0x9, "hi"));
    c1.flush();
    f = readServerFrame(c1, buf1);
    CHECK(f.ok && f.opcode == 0xA && f.payload == "hi");

    // 6) 第二个客户端
    QTcpSocket c2;
    c2.connectToHost(QHostAddress::LocalHost, server.port());
    CHECK(waitFor([&] { return c2.state() == QAbstractSocket::ConnectedState; }));
    c2.write(handshakeRequest("dGhlIHNhbXBsZSBub25jZQ=="));
    c2.flush();
    QByteArray buf2;
    const QByteArray resp2 = readHttpHeaders(c2, buf2);
    CHECK(resp2.startsWith("HTTP/1.1 101"));
    CHECK(waitFor([&] { return server.clientCount() == 2; }));
    c2.disconnectFromHost();
    CHECK(waitFor([&] { return server.clientCount() == 1; }));
    CHECK(disconnectedCount >= 1);

    // 7) 非法(未掩码)帧关闭连接
    c1.write(clientFrame(0x1, "x", true, false));
    c1.flush();
    CHECK(waitFor([&] { return server.clientCount() == 0; }));

    // 8) 端口占用顺延
    QTcpServer blocker;
    if (blocker.listen(QHostAddress::LocalHost, 0)) {
        const quint16 busy = blocker.serverPort();
        WebServer server2;
        QString err2;
        const bool ok2 = server2.start(busy, &err2);
        CHECK(ok2);
        if (ok2) {
            CHECK(server2.port() != busy);
            CHECK(server2.port() > busy && server2.port() <= busy + 10);
            server2.stop();
            CHECK(!server2.isListening());
        }
        blocker.close();
        // 停止后可重启
        CHECK(server2.start(busy, &err2));
        server2.stop();
    }

    // 9) 停止
    server.stop();
    CHECK(!server.isListening());
    CHECK(server.clientCount() == 0);
    CHECK(server.start(18300, &err));
    CHECK(server.isListening());
    server.stop();

    if (g_failures > 0) {
        std::fprintf(stderr, "%d check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("test_web_server: all checks passed\n");
    return 0;
}
