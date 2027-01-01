#pragma once

// 本机 Web 服务：QTcpServer 上实现的 HTTP/1.1 静态资源 + RFC 6455 WebSocket 子集。
// 只监听 127.0.0.1；静态资源来自 :/web（webviewer.qrc）。客户端→服务端只接受文本 JSON。

#include <QByteArray>
#include <QHash>
#include <QObject>
#include <QString>

class QTcpServer;
class QTcpSocket;

class WebServer : public QObject {
    Q_OBJECT
public:
    explicit WebServer(QObject* parent = nullptr);
    ~WebServer() override;

    // 尝试 preferredPort..preferredPort+10；成功返回 true。失败时写入 error。
    bool start(quint16 preferredPort = 17650, QString* error = nullptr);
    void stop();

    bool isListening() const;
    quint16 port() const { return m_port; }
    int clientCount() const;

    void broadcastText(const QByteArray& jsonUtf8);
    void broadcastBinary(const QByteArray& frame);
    void sendText(int clientId, const QByteArray& jsonUtf8);
    void sendBinary(int clientId, const QByteArray& frame);

signals:
    void clientConnected(int clientId);
    void clientDisconnected(int clientId);
    void textMessage(int clientId, const QByteArray& jsonUtf8);
    void binaryMessage(int clientId, const QByteArray& frame);

private slots:
    void onNewConnection();
    void onReadyRead();
    void onDisconnected();

private:
    struct Client {
        QTcpSocket* socket = nullptr;
        int id = 0;
        QByteArray recv;
        bool ws = false;
        QByteArray frag;
        int fragOpcode = 0;
        bool closeRequested = false;
    };

    void processClient(int id);
    bool processHttp(Client& c);
    bool processWsFrames(int id);
    void sendHttp(QTcpSocket* s, int status, const QByteArray& contentType,
                  const QByteArray& body);
    void sendWsFrame(Client& c, quint8 opcode, const QByteArray& payload);
    void deliverWsMessage(int clientId, quint8 opcode, const QByteArray& payload);
    void closeClient(int id);
    int idForSocket(QTcpSocket* s) const;

    QTcpServer* m_server = nullptr;
    QHash<int, Client> m_clients;
    int m_nextId = 1;
    quint16 m_port = 0;
};
