#pragma once

#include <QAbstractListModel>
#include <QByteArray>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QVariantList>
#include <QVector>

class QProcess;

// 聊天消息列表模型（QML ListView 的数据源）。
// 流式回复时只对最后一行发 dataChanged，避免整表重置造成闪烁。
class AgentMessageModel : public QAbstractListModel {
    Q_OBJECT
    Q_PROPERTY(int count READ count NOTIFY countChanged)

public:
    enum Roles { MsgRole = Qt::UserRole + 1, MsgText };

    explicit AgentMessageModel(QObject* parent = nullptr);

    int rowCount(const QModelIndex& parent = QModelIndex()) const override;
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override;

    int count() const { return m_messages.size(); }

    void appendMessage(const QString& role, const QString& text);
    // 流式增量：把文本追加到最后一行的正文
    void appendTextToLast(const QString& text);
    void clear();
    QVariantList toVariantList() const;
    void setMessages(const QVariantList& messages);

signals:
    void countChanged();

private:
    struct Message {
        QString role;
        QString text;
    };
    QVector<Message> m_messages;
};

// Claude Code 会话桥（GUI 层，不属于 CAMX 内核）：
//   * 用 QProcess 启动本地 `claude` CLI 的常驻进程：
//       claude -p --input-format stream-json --output-format stream-json --verbose
//              --include-partial-messages
//   * stdin 每行一个 user 消息 JSON；stdout 每行一个事件 JSON。assistant 正文用
//     stream_event 的 text_delta 增量显示（流式），tool_use 来自 assistant 完整消息。
//   * 进程在两次提问之间保持存活（同一 session）；stop() 终止进程后，下次发送自动
//     以 --resume <session_id> 恢复上下文；newChat() 丢弃会话重新开始。
//   * 聊天记录：每个会话（消息 + session id + 标题）保存在 %APPDATA%/CAMX/CAMX/
//     agent_history.json，左侧侧栏可切换；切回旧会话后下一条消息以 --resume 续接。
//   * 权限：默认只放行只读工具（Read/Glob/Grep/WebFetch/WebSearch）；其余工具的调用
//     会被 CLI 拒绝，并在聊天里给出提示。批准 UI（「请求批准」）留待下一步。
class AgentController : public QObject {
    Q_OBJECT
    Q_PROPERTY(AgentMessageModel* messages READ messages CONSTANT)
    Q_PROPERTY(QVariantList chats READ chats NOTIFY chatsChanged)
    Q_PROPERTY(QString currentChatId READ currentChatId NOTIFY currentChatChanged)
    Q_PROPERTY(QString currentChatTitle READ currentChatTitle NOTIFY currentChatChanged)
    Q_PROPERTY(bool busy READ busy NOTIFY busyChanged)
    Q_PROPERTY(bool running READ running NOTIFY runningChanged)
    Q_PROPERTY(QString sessionId READ sessionId NOTIFY sessionIdChanged)

public:
    explicit AgentController(QObject* parent = nullptr);
    ~AgentController() override;

    AgentMessageModel* messages() const { return m_messages; }
    // 历史会话摘要（最近优先）：[{ id, title }]
    QVariantList chats() const;
    QString currentChatId() const { return m_currentChatId; }
    QString currentChatTitle() const;
    bool busy() const { return m_busy; }
    bool running() const;
    QString sessionId() const { return m_sessionId; }

    // 发送一条用户消息；busy 时忽略。
    Q_INVOKABLE void send(const QString& text);
    // 终止当前回复（保留 session，下次发送自动 --resume）。
    Q_INVOKABLE void stop();
    // 开始新会话：结束当前进程、保存当前记录、清空消息。
    Q_INVOKABLE void newChat();
    // 切换到历史会话；切走后下一条消息以 --resume 续接该会话。
    Q_INVOKABLE void switchChat(const QString& id);

signals:
    void busyChanged();
    void runningChanged();
    void sessionIdChanged();
    void chatsChanged();
    void currentChatChanged();
    void streamingDelta();  // 每收到一段流式正文后发出（供 QML 跟随滚动）

private:
    struct Chat {
        QString id;
        QString sessionId;
        QString title;
        QVariantList messages;
        qint64 updatedAt = 0;
    };

    void ensureStarted();
    void onStdout();
    void handleLine(const QByteArray& line);
    void handleEvent(const QJsonObject& event);
    void appendMessage(const QString& role, const QString& text);
    void setBusy(bool busy);
    void onProcessError(int error);
    void onFinished(int exitCode);
    QString resolveWorkingDirectory() const;

    int currentChatIndex() const;
    void ensureChatForSend();
    void syncCurrentChat();     // 把当前消息模型写回当前会话记录
    void updateCurrentTitle();  // 标题 = 第一条用户消息（截断）
    void moveCurrentChatToTop();
    void stopProcess();
    void persistChats() const;
    void loadChats();

    QProcess* m_process = nullptr;
    QByteArray m_stdoutBuf;   // 未凑满一行的 stdout 残留
    QByteArray m_stderrBuf;   // 最近的 stderr，用于异常退出时提示
    AgentMessageModel* m_messages = nullptr;
    QVector<Chat> m_chats;    // 最近优先
    QString m_currentChatId;  // 空 = 尚未写入历史的空白会话
    QString m_sessionId;
    bool m_busy = false;
    bool m_stopping = false;  // stop()/newChat() 主动终止：finished 不当作异常
    bool m_sawStreamEvents = false;  // 本轮是否收到 stream_event（增量正文）
    bool m_streamOpen = false;       // 当前文本块是否已创建消息行
};
