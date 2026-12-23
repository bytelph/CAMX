#include "Gui/AgentController.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QProcess>
#include <QSaveFile>
#include <QStandardPaths>
#include <QStringList>
#include <QUuid>

namespace {

// 仅允许只读工具：聊天窗口先以「问答 / 看代码」为主，写入与执行类工具
// 由 CLI 拒绝并通过 permission_denials 回传，后续再接入批准 UI。
const char* kAllowedTools = "Read,Glob,Grep,WebFetch,WebSearch";

const char* kAssistant = "assistant";
const char* kUser = "user";
const char* kTool = "tool";
const char* kSystem = "system";
const char* kError = "error";

// 聊天记录上限（超出丢弃最旧的会话）
constexpr int kMaxChats = 50;

QString chatsFilePath() {
    return QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)
        + QStringLiteral("/agent_history.json");
}

}  // namespace

// ============================ AgentMessageModel ============================

AgentMessageModel::AgentMessageModel(QObject* parent) : QAbstractListModel(parent) {}

int AgentMessageModel::rowCount(const QModelIndex& parent) const {
    return parent.isValid() ? 0 : m_messages.size();
}

QVariant AgentMessageModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0 || index.row() >= m_messages.size())
        return {};
    const Message& message = m_messages.at(index.row());
    switch (role) {
    case MsgRole:
        return message.role;
    case MsgText:
        return message.text;
    default:
        return {};
    }
}

QHash<int, QByteArray> AgentMessageModel::roleNames() const {
    return { { MsgRole, "msgRole" }, { MsgText, "msgText" } };
}

void AgentMessageModel::appendMessage(const QString& role, const QString& text) {
    beginInsertRows(QModelIndex(), m_messages.size(), m_messages.size());
    m_messages.append(Message{ role, text });
    endInsertRows();
    emit countChanged();
}

void AgentMessageModel::appendTextToLast(const QString& text) {
    if (m_messages.isEmpty()) {
        appendMessage(QLatin1String(kAssistant), text);
        return;
    }
    const int row = m_messages.size() - 1;
    m_messages[row].text += text;
    const QModelIndex idx = index(row, 0);
    emit dataChanged(idx, idx, { MsgText });
}

void AgentMessageModel::clear() {
    if (m_messages.isEmpty())
        return;
    beginResetModel();
    m_messages.clear();
    endResetModel();
    emit countChanged();
}

QVariantList AgentMessageModel::toVariantList() const {
    QVariantList list;
    list.reserve(m_messages.size());
    for (const Message& message : m_messages) {
        QVariantMap map;
        map.insert(QStringLiteral("role"), message.role);
        map.insert(QStringLiteral("text"), message.text);
        list.append(map);
    }
    return list;
}

void AgentMessageModel::setMessages(const QVariantList& messages) {
    beginResetModel();
    m_messages.clear();
    m_messages.reserve(messages.size());
    for (const QVariant& value : messages) {
        const QVariantMap map = value.toMap();
        m_messages.append(Message{ map.value(QStringLiteral("role")).toString(),
                                   map.value(QStringLiteral("text")).toString() });
    }
    endResetModel();
    emit countChanged();
}

// ============================= AgentController =============================

AgentController::AgentController(QObject* parent)
    : QObject(parent), m_messages(new AgentMessageModel(this)) {
    loadChats();
}

AgentController::~AgentController() {
    if (m_process && m_process->state() != QProcess::NotRunning) {
        m_stopping = true;
        m_process->kill();
        m_process->waitForFinished(1000);
    }
    syncCurrentChat();
    persistChats();
}

bool AgentController::running() const {
    return m_process && m_process->state() != QProcess::NotRunning;
}

QString AgentController::currentChatTitle() const {
    const int index = currentChatIndex();
    if (index < 0 || m_chats.at(index).title.isEmpty())
        return QStringLiteral("新的对话");
    return m_chats.at(index).title;
}

QVariantList AgentController::chats() const {
    QVariantList list;
    list.reserve(m_chats.size());
    for (const Chat& chat : m_chats) {
        QVariantMap map;
        map.insert(QStringLiteral("id"), chat.id);
        map.insert(QStringLiteral("title"),
                   chat.title.isEmpty() ? QStringLiteral("新的对话") : chat.title);
        list.append(map);
    }
    return list;
}

int AgentController::currentChatIndex() const {
    if (m_currentChatId.isEmpty())
        return -1;
    for (int i = 0; i < m_chats.size(); ++i) {
        if (m_chats.at(i).id == m_currentChatId)
            return i;
    }
    return -1;
}

// 第一次发送时把空白会话登记进历史（侧栏立即出现）
void AgentController::ensureChatForSend() {
    if (currentChatIndex() >= 0)
        return;
    Chat chat;
    chat.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    chat.updatedAt = QDateTime::currentMSecsSinceEpoch();
    m_chats.prepend(chat);
    m_currentChatId = chat.id;
    while (m_chats.size() > kMaxChats)
        m_chats.removeLast();
    emit chatsChanged();
    emit currentChatChanged();
}

void AgentController::syncCurrentChat() {
    const int index = currentChatIndex();
    if (index < 0)
        return;
    Chat& chat = m_chats[index];
    chat.messages = m_messages->toVariantList();
    if (!m_sessionId.isEmpty())
        chat.sessionId = m_sessionId;
    chat.updatedAt = QDateTime::currentMSecsSinceEpoch();
}

void AgentController::updateCurrentTitle() {
    const int index = currentChatIndex();
    if (index < 0)
        return;
    QString title;
    for (const QVariant& value : m_messages->toVariantList()) {
        const QVariantMap map = value.toMap();
        const QString text = map.value(QStringLiteral("text")).toString();
        if (map.value(QStringLiteral("role")).toString() == QLatin1String(kUser) && !text.isEmpty()) {
            title = text;
            break;
        }
    }
    if (title.size() > 30)
        title = title.left(30) + QStringLiteral("…");
    if (m_chats.at(index).title == title)
        return;
    m_chats[index].title = title;
    emit chatsChanged();
    emit currentChatChanged();
}

void AgentController::moveCurrentChatToTop() {
    const int index = currentChatIndex();
    if (index <= 0)
        return;
    const Chat chat = m_chats.takeAt(index);
    m_chats.prepend(chat);
    emit chatsChanged();
}

// claude 的工作目录决定相对路径与项目上下文：
// 优先用「当前目录」（若它看起来是 CAMX 工程根），否则从 exe 所在目录向上找
// 含 CMakeLists.txt + src 的工程根；都找不到就退回当前目录。
QString AgentController::resolveWorkingDirectory() const {
    const auto looksLikeProjectRoot = [](const QString& dir) {
        return QFileInfo::exists(dir + QStringLiteral("/CMakeLists.txt"))
            && QFileInfo::exists(dir + QStringLiteral("/src"));
    };

    const QString cwd = QDir::currentPath();
    if (looksLikeProjectRoot(cwd))
        return cwd;

    QDir dir(QCoreApplication::applicationDirPath());
    for (int depth = 0; depth < 6; ++depth) {
        if (looksLikeProjectRoot(dir.absolutePath()))
            return dir.absolutePath();
        if (!dir.cdUp())
            break;
    }
    return cwd;
}

void AgentController::send(const QString& text) {
    const QString trimmed = text.trimmed();
    if (trimmed.isEmpty() || m_busy)
        return;

    ensureChatForSend();
    appendMessage(QLatin1String(kUser), trimmed);
    updateCurrentTitle();
    moveCurrentChatToTop();
    syncCurrentChat();
    persistChats();

    m_sawStreamEvents = false;
    m_streamOpen = false;
    setBusy(true);
    ensureStarted();

    if (!m_process || m_process->state() == QProcess::NotRunning) {
        // 启动失败由 errorOccurred 处理（FailedToStart 会附带 errorString）
        return;
    }

    const QJsonObject message{
        { QStringLiteral("role"), QStringLiteral("user") },
        { QStringLiteral("content"),
          QJsonArray{ QJsonObject{
              { QStringLiteral("type"), QStringLiteral("text") },
              { QStringLiteral("text"), trimmed } } } },
    };
    const QJsonObject root{
        { QStringLiteral("type"), QStringLiteral("user") },
        { QStringLiteral("message"), message },
    };
    // QProcess 在 Starting 阶段会缓存写入，进程就绪后按行送入 stdin。
    m_process->write(QJsonDocument(root).toJson(QJsonDocument::Compact) + '\n');
}

void AgentController::stopProcess() {
    if (!m_process || m_process->state() == QProcess::NotRunning)
        return;
    m_stopping = true;
    m_process->kill();
    m_process->waitForFinished(1500);
    m_stopping = false;
    emit runningChanged();
}

void AgentController::stop() {
    if (!m_busy)
        return;
    setBusy(false);
    appendMessage(QLatin1String(kSystem), QStringLiteral("已停止本轮回复"));
    stopProcess();
    syncCurrentChat();
    persistChats();
}

void AgentController::newChat() {
    stopProcess();
    setBusy(false);
    syncCurrentChat();
    persistChats();

    m_currentChatId.clear();
    m_sessionId.clear();
    m_sawStreamEvents = false;
    m_streamOpen = false;
    m_messages->clear();
    emit currentChatChanged();
    emit sessionIdChanged();
}

void AgentController::switchChat(const QString& id) {
    if (id.isEmpty() || id == m_currentChatId)
        return;
    int target = -1;
    for (int i = 0; i < m_chats.size(); ++i) {
        if (m_chats.at(i).id == id) {
            target = i;
            break;
        }
    }
    if (target < 0)
        return;

    // 保存当前会话进度（回复中切换则终止本轮）
    stopProcess();
    setBusy(false);
    syncCurrentChat();
    persistChats();

    const Chat& chat = m_chats.at(target);
    m_currentChatId = chat.id;
    m_sessionId = chat.sessionId;
    m_sawStreamEvents = false;
    m_streamOpen = false;
    m_messages->setMessages(chat.messages);
    emit currentChatChanged();
    emit sessionIdChanged();
}

void AgentController::ensureStarted() {
    if (!m_process) {
        m_process = new QProcess(this);
        m_process->setProcessChannelMode(QProcess::SeparateChannels);

        connect(m_process, &QProcess::readyReadStandardOutput, this, &AgentController::onStdout);
        connect(m_process, &QProcess::readyReadStandardError, this, [this]() {
            m_stderrBuf += m_process->readAllStandardError();
            if (m_stderrBuf.size() > 8192)
                m_stderrBuf = m_stderrBuf.right(4096);
        });
        connect(m_process, &QProcess::stateChanged, this, [this](QProcess::ProcessState) {
            emit runningChanged();
        });
        connect(m_process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
            onProcessError(static_cast<int>(error));
        });
        connect(m_process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
                [this](int exitCode, QProcess::ExitStatus) { onFinished(exitCode); });
    }

    if (m_process->state() != QProcess::NotRunning) {
        if (m_stopping) {
            // 上一轮 stop() 的进程尚在退出：等它彻底结束再启动
            m_process->kill();
            m_process->waitForFinished(1500);
        } else {
            return;  // 已有进程（空闲或正在回复）
        }
    }

    m_stdoutBuf.clear();
    m_stderrBuf.clear();
    m_process->setWorkingDirectory(resolveWorkingDirectory());

    QStringList args{
        QStringLiteral("-p"),
        QStringLiteral("--input-format"), QStringLiteral("stream-json"),
        QStringLiteral("--output-format"), QStringLiteral("stream-json"),
        QStringLiteral("--verbose"),
        QStringLiteral("--include-partial-messages"),
        QStringLiteral("--allowedTools"), QLatin1String(kAllowedTools),
    };
    if (!m_sessionId.isEmpty())
        args << QStringLiteral("--resume") << m_sessionId;

    m_process->start(QStringLiteral("claude"), args);
    emit runningChanged();
}

void AgentController::onStdout() {
    if (!m_process)
        return;
    m_stdoutBuf += m_process->readAllStandardOutput();
    int newline = -1;
    while ((newline = m_stdoutBuf.indexOf('\n')) >= 0) {
        QByteArray line = m_stdoutBuf.left(newline);
        m_stdoutBuf.remove(0, newline + 1);
        line = line.trimmed();
        if (!line.isEmpty())
            handleLine(line);
    }
}

void AgentController::handleLine(const QByteArray& line) {
    QJsonParseError parseError{};
    const QJsonDocument doc = QJsonDocument::fromJson(line, &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject())
        return;
    handleEvent(doc.object());
}

void AgentController::handleEvent(const QJsonObject& event) {
    const QString type = event.value(QStringLiteral("type")).toString();

    // 会话标识（init / result / stream 事件都带 session_id）
    const QString sid = event.value(QStringLiteral("session_id")).toString();
    if (!sid.isEmpty() && sid != m_sessionId) {
        m_sessionId = sid;
        emit sessionIdChanged();
    }

    // —— 流式增量：assistant 正文逐段到达 ——
    if (type == QLatin1String("stream_event")) {
        m_sawStreamEvents = true;
        const QJsonObject ev = event.value(QStringLiteral("event")).toObject();
        const QString evType = ev.value(QStringLiteral("type")).toString();

        if (evType == QLatin1String("message_start")) {
            m_streamOpen = false;
        } else if (evType == QLatin1String("content_block_start")) {
            const QJsonObject block = ev.value(QStringLiteral("content_block")).toObject();
            if (block.value(QStringLiteral("type")).toString() == QLatin1String("text"))
                m_streamOpen = false;  // 下一段 text_delta 新建一个气泡
        } else if (evType == QLatin1String("content_block_delta")) {
            const QJsonObject delta = ev.value(QStringLiteral("delta")).toObject();
            if (delta.value(QStringLiteral("type")).toString() == QLatin1String("text_delta")) {
                const QString text = delta.value(QStringLiteral("text")).toString();
                if (!text.isEmpty()) {
                    if (m_streamOpen) {
                        m_messages->appendTextToLast(text);
                    } else {
                        appendMessage(QLatin1String(kAssistant), text);
                        m_streamOpen = true;
                    }
                    emit streamingDelta();
                }
            }
            // thinking_delta 等其余增量不展示
        }
        return;
    }

    if (type == QLatin1String("assistant")) {
        const QJsonObject message = event.value(QStringLiteral("message")).toObject();
        const QJsonArray content = message.value(QStringLiteral("content")).toArray();
        QStringList texts;
        QStringList tools;
        for (const QJsonValue& value : content) {
            const QJsonObject block = value.toObject();
            const QString blockType = block.value(QStringLiteral("type")).toString();
            if (blockType == QLatin1String("text")) {
                // 有流式事件时正文已增量显示，避免重复
                if (!m_sawStreamEvents) {
                    const QString text = block.value(QStringLiteral("text")).toString();
                    if (!text.trimmed().isEmpty())
                        texts << text;
                }
            } else if (blockType == QLatin1String("tool_use")) {
                tools << block.value(QStringLiteral("name")).toString();
            }
            // thinking 块不展示
        }
        if (!texts.isEmpty())
            appendMessage(QLatin1String(kAssistant), texts.join(QStringLiteral("\n\n")));
        for (const QString& name : tools)
            appendMessage(QLatin1String(kTool), QStringLiteral("调用工具 · %1").arg(name));
        return;
    }

    if (type == QLatin1String("result")) {
        if (event.value(QStringLiteral("is_error")).toBool()) {
            const QString result = event.value(QStringLiteral("result")).toString();
            appendMessage(QLatin1String(kError),
                          result.isEmpty() ? QStringLiteral("Claude Code 返回错误") : result);
        } else {
            // 未授权工具会被 CLI 直接拒绝：明确告知用户当前权限范围
            const QJsonArray denials = event.value(QStringLiteral("permission_denials")).toArray();
            QStringList names;
            for (const QJsonValue& value : denials) {
                const QString name = value.toObject().value(QStringLiteral("tool_name")).toString();
                if (!name.isEmpty() && !names.contains(name))
                    names << name;
            }
            if (!names.isEmpty()) {
                appendMessage(QLatin1String(kSystem),
                              QStringLiteral("已拒绝未授权的工具调用：%1（当前仅开放只读工具）")
                                  .arg(names.join(QStringLiteral("、"))));
            }
        }
        m_streamOpen = false;
        setBusy(false);
        syncCurrentChat();
        persistChats();
        return;
    }

    // system（init / hook 事件）与 user（工具结果）无需展示
}

void AgentController::appendMessage(const QString& role, const QString& text) {
    m_messages->appendMessage(role, text);
}

void AgentController::setBusy(bool busy) {
    if (m_busy == busy)
        return;
    m_busy = busy;
    emit busyChanged();
}

void AgentController::onProcessError(int error) {
    if (error != static_cast<int>(QProcess::FailedToStart))
        return;  // 其余错误由 finished 统一收尾，避免重复提示
    appendMessage(QLatin1String(kError),
                  QStringLiteral("无法启动 claude，请确认已安装 Claude Code 并加入 PATH：")
                      + (m_process ? m_process->errorString() : QString()));
    setBusy(false);
    syncCurrentChat();
    persistChats();
    emit runningChanged();
}

void AgentController::onFinished(int exitCode) {
    if (m_process)
        onStdout();  // 处理退出时未换行的残留

    if (m_stopping) {
        m_stopping = false;
        emit runningChanged();
        return;
    }

    if (m_busy) {
        QString detail = QString::fromUtf8(m_stderrBuf).trimmed();
        if (detail.size() > 300)
            detail = detail.right(300);
        appendMessage(QLatin1String(kError),
                      QStringLiteral("Claude Code 进程已退出（exit %1）%2")
                          .arg(exitCode)
                          .arg(detail.isEmpty() ? QString() : QStringLiteral("：") + detail));
        setBusy(false);
        syncCurrentChat();
        persistChats();
    }
    emit runningChanged();
}

void AgentController::persistChats() const {
    const QString path = chatsFilePath();
    const QString dirPath = QFileInfo(path).absolutePath();
    QDir().mkpath(dirPath);

    QJsonArray chatArray;
    for (const Chat& chat : m_chats) {
        QJsonArray messageArray;
        for (const QVariant& value : chat.messages) {
            const QVariantMap map = value.toMap();
            messageArray.append(QJsonObject{
                { QStringLiteral("role"), map.value(QStringLiteral("role")).toString() },
                { QStringLiteral("text"), map.value(QStringLiteral("text")).toString() },
            });
        }
        chatArray.append(QJsonObject{
            { QStringLiteral("id"), chat.id },
            { QStringLiteral("sessionId"), chat.sessionId },
            { QStringLiteral("title"), chat.title },
            { QStringLiteral("updatedAt"), static_cast<double>(chat.updatedAt) },
            { QStringLiteral("messages"), messageArray },
        });
    }
    const QJsonObject root{
        { QStringLiteral("version"), 1 },
        { QStringLiteral("chats"), chatArray },
    };

    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly))
        return;
    file.write(QJsonDocument(root).toJson(QJsonDocument::Compact));
    file.commit();
}

void AgentController::loadChats() {
    QFile file(chatsFilePath());
    if (!file.open(QIODevice::ReadOnly))
        return;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll());
    if (!doc.isObject())
        return;
    const QJsonArray chatArray = doc.object().value(QStringLiteral("chats")).toArray();
    for (const QJsonValue& value : chatArray) {
        const QJsonObject object = value.toObject();
        Chat chat;
        chat.id = object.value(QStringLiteral("id")).toString();
        if (chat.id.isEmpty())
            continue;
        chat.sessionId = object.value(QStringLiteral("sessionId")).toString();
        chat.title = object.value(QStringLiteral("title")).toString();
        chat.updatedAt = static_cast<qint64>(object.value(QStringLiteral("updatedAt")).toDouble());
        for (const QJsonValue& messageValue : object.value(QStringLiteral("messages")).toArray()) {
            const QJsonObject message = messageValue.toObject();
            QVariantMap map;
            map.insert(QStringLiteral("role"),
                       message.value(QStringLiteral("role")).toString());
            map.insert(QStringLiteral("text"), message.value(QStringLiteral("text")).toString());
            chat.messages.append(map);
        }
        m_chats.append(chat);
        if (m_chats.size() >= kMaxChats)
            break;
    }
}
