#pragma once

// 后台编码线程：WebBridge 把「构造一帧」的函数入队，线程按 FIFO 执行并
// 通过 frameReady（跨线程 queued 到接收者线程）交付已编码好的 WebSocket 帧。

#include <QByteArray>
#include <QObject>

#include <functional>

class WebEncoder : public QObject {
    Q_OBJECT
public:
    explicit WebEncoder(QObject* parent = nullptr);
    ~WebEncoder() override;

    // 线程安全；空函数忽略。
    void post(std::function<QByteArray()> job, int clientId = 0, bool asText = false);

signals:
    // clientId == 0 表示广播；asText 决定按文本帧还是二进制帧发送。
    void frameReady(const QByteArray& frame, int clientId, bool asText);

private:
    class Worker;
    Worker* m_worker = nullptr;
};
