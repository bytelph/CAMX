#include "WebView/web_server.h"

#include <QCryptographicHash>
#include <QFile>
#include <QHostAddress>
#include <QMetaObject>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QUrl>

#include <algorithm>

namespace {

constexpr qint64 kMaxSendBuffer = 512LL * 1024 * 1024;  // 每客户端待发上限（单帧可达 256MB）
constexpr int kMaxMessageSize = 256 * 1024 * 1024;     // 单消息上限
constexpr int kMaxHttpHeader = 64 * 1024;

QByteArray wsAcceptKey(const QByteArray& key)
{
    static const QByteArray kGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    return QCryptographicHash::hash(key + kGuid, QCryptographicHash::Sha1).toBase64();
}

QByteArray contentTypeFor(const QString& path)
{
    const QString p = path.toLower();
    if (p.endsWith(".html") || p.endsWith(".htm")) return "text/html; charset=utf-8";
    if (p.endsWith(".js") || p.endsWith(".mjs")) return "text/javascript; charset=utf-8";
    if (p.endsWith(".css")) return "text/css; charset=utf-8";
    if (p.endsWith(".json")) return "application/json; charset=utf-8";
    if (p.endsWith(".png")) return "image/png";
    if (p.endsWith(".svg")) return "image/svg+xml";
    if (p.endsWith(".ico")) return "image/x-icon";
    return "application/octet-stream";
}

QByteArray httpReason(int status)
{
    switch (status) {
    case 200: return "OK";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 405: return "Method Not Allowed";
    default: return "Error";
    }
}

// RFC 6455: 扩展长度字段为网络字节序（大端）。
void appendU16(QByteArray& b, quint16 v)
{
    b.append(char((v >> 8) & 0xFF));
    b.append(char(v & 0xFF));
}

void appendU64(QByteArray& b, quint64 v)
{
    for (int i = 7; i >= 0; --i) b.append(char((v >> (8 * i)) & 0xFF));
}

quint64 readU64(const QByteArray& b, int pos)
{
    quint64 v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | quint64(quint8(b[pos + i]));
    return v;
}

QByteArray headerValue(const QHash<QByteArray, QByteArray>& headers, const QByteArray& name)
{
    for (auto it = headers.begin(); it != headers.end(); ++it) {
        if (it.key().toLower() == name) return it.value();
    }
    return {};
}

} // namespace

WebServer::WebServer(QObject* parent) : QObject(parent)
{
    m_server = new QTcpServer(this);
    connect(m_server, &QTcpServer::newConnection, this, &WebServer::onNewConnection);
}

WebServer::~WebServer()
{
    stop();
}

bool WebServer::start(quint16 preferredPort, QString* error)
{
    if (m_server->isListening()) return true;
    QString lastError;
    for (int i = 0; i < 11; ++i) {
        const quint16 candidate = quint16(preferredPort + i);
        if (candidate < 1024 && i == 0) {
            // 允许显式低端口（测试/调试），不做特权限制
        }
        if (m_server->listen(QHostAddress::LocalHost, candidate)) {
            m_port = m_server->serverPort();
            return true;
        }
        lastError = m_server->errorString();
    }
    if (error) *error = lastError;
    m_port = 0;
    return false;
}

void WebServer::stop()
{
    if (!m_server) return;
    const QList<int> ids = m_clients.keys();
    for (int id : ids) {
        auto it = m_clients.find(id);
        if (it == m_clients.end()) continue;
        QTcpSocket* s = it->socket;
        m_clients.erase(it);
        if (s) {
            s->disconnect(this);
            s->abort();
            s->deleteLater();
        }
        emit clientDisconnected(id);
    }
    if (m_server->isListening()) m_server->close();
    m_port = 0;
}

bool WebServer::isListening() const
{
    return m_server && m_server->isListening();
}

int WebServer::clientCount() const
{
    int n = 0;
    for (auto it = m_clients.begin(); it != m_clients.end(); ++it) {
        if (it->ws) ++n;
    }
    return n;
}

void WebServer::onNewConnection()
{
    while (QTcpSocket* s = m_server->nextPendingConnection()) {
        Client c;
        c.socket = s;
        c.id = m_nextId++;
        m_clients.insert(c.id, c);
        connect(s, &QTcpSocket::readyRead, this, &WebServer::onReadyRead);
        connect(s, &QTcpSocket::disconnected, this, &WebServer::onDisconnected);
    }
}

int WebServer::idForSocket(QTcpSocket* s) const
{
    for (auto it = m_clients.begin(); it != m_clients.end(); ++it) {
        if (it->socket == s) return it.key();
    }
    return 0;
}

void WebServer::onReadyRead()
{
    QTcpSocket* s = qobject_cast<QTcpSocket*>(sender());
    if (!s) return;
    const int id = idForSocket(s);
    if (id == 0) return;
    auto it = m_clients.find(id);
    if (it == m_clients.end()) return;
    it->recv.append(s->readAll());
    processClient(id);
}

void WebServer::onDisconnected()
{
    QTcpSocket* s = qobject_cast<QTcpSocket*>(sender());
    if (!s) return;
    const int id = idForSocket(s);
    if (id == 0) return;
    auto it = m_clients.find(id);
    if (it == m_clients.end()) return;
    const bool wasWs = it->ws;
    m_clients.erase(it);
    s->deleteLater();
    if (wasWs) emit clientDisconnected(id);
}

void WebServer::closeClient(int id)
{
    auto it = m_clients.find(id);
    if (it == m_clients.end()) return;
    const bool wasWs = it->ws;
    QTcpSocket* s = it->socket;
    m_clients.erase(it);
    if (s) {
        s->disconnect(this);
        s->abort();
        s->deleteLater();
    }
    if (wasWs) emit clientDisconnected(id);
}

void WebServer::sendHttp(QTcpSocket* s, int status, const QByteArray& contentType,
                         const QByteArray& body)
{
    QByteArray resp;
    resp += "HTTP/1.1 " + QByteArray::number(status) + " " + httpReason(status) + "\r\n";
    resp += "Content-Type: " + contentType + "\r\n";
    resp += "Content-Length: " + QByteArray::number(body.size()) + "\r\n";
    resp += "Cache-Control: no-store\r\n";
    resp += "Connection: close\r\n\r\n";
    resp += body;
    s->write(resp);
    s->flush();
    s->disconnectFromHost();
}

void WebServer::processClient(int id)
{
    auto it = m_clients.find(id);
    if (it == m_clients.end()) return;
    // 处理 HTTP 请求或 WebSocket 帧；每次操作后重新查找（连接可能被关闭/移除）。
    for (;;) {
        it = m_clients.find(id);
        if (it == m_clients.end()) return;
        if (!it->ws) {
            if (!processHttp(*it)) return;
            // 若刚升级为 WS，继续循环处理 recv 中剩余的帧
            it = m_clients.find(id);
            if (it == m_clients.end() || !it->ws) return;
        }
        if (!processWsFrames(id)) return;
        it = m_clients.find(id);
        if (it == m_clients.end()) return;
        // 完整帧都处理完；若剩余数据不足以构成完整帧/请求，等待更多数据。
        if (!it->ws) return;
        if (it->recv.isEmpty()) return;
        // 再尝试解析一次；processWsFrames 在数据不足时返回 false 且未消费。
        const int before = it->recv.size();
        it->closeRequested = false; // 仅标志用于避免重复发送 close
        if (it->recv.size() == before) return;
        return;
    }
}

bool WebServer::processHttp(Client& c)
{
    const int end = c.recv.indexOf("\r\n\r\n");
    if (end < 0) {
        if (c.recv.size() > kMaxHttpHeader) closeClient(c.id);
        return false;
    }
    const QByteArray headerBlock = c.recv.left(end);
    c.recv.remove(0, end + 4);

    const QList<QByteArray> lines = headerBlock.split('\n');
    if (lines.isEmpty()) {
        sendHttp(c.socket, 400, "text/plain", "bad request");
        return false;
    }
    const QList<QByteArray> reqLine = lines.front().trimmed().split(' ');
    if (reqLine.size() < 2) {
        sendHttp(c.socket, 400, "text/plain", "bad request");
        return false;
    }
    const QByteArray method = reqLine[0];
    const QByteArray target = reqLine[1];
    QHash<QByteArray, QByteArray> headers;
    for (int i = 1; i < lines.size(); ++i) {
        const QByteArray line = lines[i].trimmed();
        const int colon = line.indexOf(':');
        if (colon <= 0) continue;
        headers.insert(line.left(colon).trimmed(), line.mid(colon + 1).trimmed());
    }

    if (method != "GET") {
        sendHttp(c.socket, 405, "text/plain", "method not allowed");
        return false;
    }

    QByteArray path = target;
    const int q = path.indexOf('?');
    if (q >= 0) path = path.left(q);
    path = QUrl::fromPercentEncoding(path).toUtf8();

    const bool wantsWs = headerValue(headers, "upgrade").toLower() == "websocket";
    if (path == "/ws" && wantsWs) {
        const QByteArray key = headerValue(headers, "sec-websocket-key");
        if (key.isEmpty()) {
            sendHttp(c.socket, 400, "text/plain", "missing key");
        return false;
        }
        QByteArray resp;
        resp += "HTTP/1.1 101 Switching Protocols\r\n";
        resp += "Upgrade: websocket\r\n";
        resp += "Connection: Upgrade\r\n";
        resp += "Sec-WebSocket-Accept: " + wsAcceptKey(key) + "\r\n\r\n";
        c.socket->write(resp);
        c.socket->flush();
        c.ws = true;
        c.frag.clear();
        c.fragOpcode = 0;
        emit clientConnected(c.id);
        return true;
    }

    // 静态资源
    QString rel = QString::fromUtf8(path);
    if (rel == "/" || rel.isEmpty()) rel = "index.html";
    else {
        while (rel.startsWith('/')) rel.remove(0, 1);
    }
    if (rel.contains("..") || rel.contains('\\') || rel.contains(':')) {
        sendHttp(c.socket, 400, "text/plain", "bad path");
        return false;
    }
    QFile file(QStringLiteral(":/web/") + rel);
    if (!file.exists() || !file.open(QIODevice::ReadOnly)) {
        sendHttp(c.socket, 404, "text/plain", "not found");
        return false;
    }
    const QByteArray body = file.readAll();
    sendHttp(c.socket, 200, contentTypeFor(rel), body);
        return false;
}

bool WebServer::processWsFrames(int id)
{
    for (;;) {
        auto it = m_clients.find(id);
        if (it == m_clients.end() || !it->ws) return false;
        Client& c = *it;
        if (c.recv.size() < 2) return true;
        const quint8 b0 = quint8(c.recv[0]);
        const quint8 b1 = quint8(c.recv[1]);
        const bool fin = (b0 & 0x80) != 0;
        const quint8 opcode = b0 & 0x0F;
        const bool masked = (b1 & 0x80) != 0;
        quint64 len = b1 & 0x7F;
        int pos = 2;
        if (!masked) {
            closeClient(id);
            return false;
        }
        if (len == 126) {
            if (c.recv.size() < 4) return true;
            len = (quint64(quint8(c.recv[2])) << 8) | quint64(quint8(c.recv[3]));
            pos = 4;
        } else if (len == 127) {
            if (c.recv.size() < 10) return true;
            len = readU64(c.recv, 2);
            pos = 10;
        }
        if (len > quint64(kMaxMessageSize)) {
            closeClient(id);
            return false;
        }
        if (c.recv.size() < pos + 4 + int(len)) return true;
        const quint8 mask[4] = {quint8(c.recv[pos]), quint8(c.recv[pos + 1]),
                                quint8(c.recv[pos + 2]), quint8(c.recv[pos + 3])};
        pos += 4;
        QByteArray payload = c.recv.mid(pos, int(len));
        for (int i = 0; i < payload.size(); ++i) payload[i] = char(payload[i] ^ mask[i % 4]);
        c.recv.remove(0, pos + int(len));

        // 控制帧：不可分片、负载 <= 125
        if (opcode >= 0x8) {
            if (!fin || payload.size() > 125) {
                closeClient(id);
                return false;
            }
            if (opcode == 0x8) { // close
                sendWsFrame(c, 0x8, payload.left(125));
                closeClient(id);
                return false;
            }
            if (opcode == 0x9) { // ping -> pong
                sendWsFrame(c, 0xA, payload);
                continue; // 重新查找客户端（发送可能因背压关闭连接）
            }
            if (opcode == 0xA) continue; // pong
            closeClient(id);
            return false;
        }

        quint8 deliverOp = 0;
        QByteArray deliverPayload;
        if (opcode == 0x1 || opcode == 0x2) {
            if (c.fragOpcode != 0) {
                closeClient(id);
                return false;
            }
            if (fin) {
                deliverOp = opcode;
                deliverPayload = std::move(payload);
            } else {
                c.fragOpcode = opcode;
                c.frag = payload;
            }
        } else if (opcode == 0x0) {
            if (c.fragOpcode == 0) {
                closeClient(id);
                return false;
            }
            if (c.frag.size() + payload.size() > kMaxMessageSize) {
                closeClient(id);
                return false;
            }
            c.frag.append(payload);
            if (fin) {
                deliverOp = quint8(c.fragOpcode);
                deliverPayload = std::move(c.frag);
                c.frag.clear();
                c.fragOpcode = 0;
            }
        } else {
            closeClient(id);
            return false;
        }
        // 先释放对 Client 的引用再发信号：槽函数可能发送回包并触发背压关闭本连接。
        if (deliverOp != 0) {
            deliverWsMessage(id, deliverOp, deliverPayload);
            continue; // 循环顶部重新查找 id，避免悬挂引用
        }
    }
}

void WebServer::deliverWsMessage(int clientId, quint8 opcode, const QByteArray& payload)
{
    if (opcode == 0x1) emit textMessage(clientId, payload);
    else if (opcode == 0x2) emit binaryMessage(clientId, payload);
}

void WebServer::sendWsFrame(Client& c, quint8 opcode, const QByteArray& payload)
{
    if (!c.socket) return;
    if (c.socket->bytesToWrite() > kMaxSendBuffer) {
        closeClient(c.id);
        return;
    }
    QByteArray frame;
    frame.reserve(payload.size() + 10);
    frame.append(char(0x80 | (opcode & 0x0F)));
    const quint64 len = quint64(payload.size());
    if (len <= 125) {
        frame.append(char(len));
    } else if (len <= 65535) {
        frame.append(char(126));
        appendU16(frame, quint16(len));
    } else {
        frame.append(char(127));
        appendU64(frame, len);
    }
    frame.append(payload);
    c.socket->write(frame);
}

void WebServer::broadcastText(const QByteArray& jsonUtf8)
{
    const QList<int> ids = m_clients.keys();
    for (int id : ids) {
        auto it = m_clients.find(id);
        if (it == m_clients.end() || !it->ws) continue;
        sendWsFrame(*it, 0x1, jsonUtf8);
    }
}

void WebServer::broadcastBinary(const QByteArray& frame)
{
    const QList<int> ids = m_clients.keys();
    for (int id : ids) {
        auto it = m_clients.find(id);
        if (it == m_clients.end() || !it->ws) continue;
        sendWsFrame(*it, 0x2, frame);
    }
}

void WebServer::sendText(int clientId, const QByteArray& jsonUtf8)
{
    auto it = m_clients.find(clientId);
    if (it == m_clients.end() || !it->ws) return;
    sendWsFrame(*it, 0x1, jsonUtf8);
}

void WebServer::sendBinary(int clientId, const QByteArray& frame)
{
    auto it = m_clients.find(clientId);
    if (it == m_clients.end() || !it->ws) return;
    sendWsFrame(*it, 0x2, frame);
}
