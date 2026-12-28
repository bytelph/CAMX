#include "WebView/web_encoder.h"

#include <QMetaObject>
#include <QMutex>
#include <QMutexLocker>
#include <QThread>
#include <QWaitCondition>

#include <deque>
#include <utility>

class WebEncoder::Worker : public QThread {
public:
    explicit Worker(WebEncoder* owner) : m_owner(owner) {}

    struct Job { std::function<QByteArray()> fn; int clientId = 0; bool asText = false; };

    void enqueue(Job job)
    {
        QMutexLocker lock(&m_mutex);
        if (m_stop) return;
        m_jobs.push_back(std::move(job));
        m_cond.wakeOne();
    }

    void stopAndWait()
    {
        {
            QMutexLocker lock(&m_mutex);
            m_stop = true;
            m_cond.wakeAll();
        }
        wait();
    }

protected:
    void run() override
    {
        for (;;) {
            Job job;
            {
                QMutexLocker lock(&m_mutex);
                while (m_jobs.empty() && !m_stop) m_cond.wait(&m_mutex);
                if (m_stop && m_jobs.empty()) break;
                job = std::move(m_jobs.front());
                m_jobs.pop_front();
            }
            QByteArray frame = job.fn ? job.fn() : QByteArray();
            if (frame.isEmpty()) continue;
            WebEncoder* owner = m_owner;
            const int clientId = job.clientId;
            const bool asText = job.asText;
            QMetaObject::invokeMethod(
                owner, [owner, frame = std::move(frame), clientId, asText]() mutable {
                    emit owner->frameReady(frame, clientId, asText);
                },
                Qt::QueuedConnection);
        }
    }

private:
    WebEncoder* m_owner = nullptr;
    QMutex m_mutex;
    QWaitCondition m_cond;
    std::deque<Job> m_jobs;
    bool m_stop = false;
};

WebEncoder::WebEncoder(QObject* parent) : QObject(parent)
{
    m_worker = new Worker(this);
    m_worker->start();
}

WebEncoder::~WebEncoder()
{
    if (m_worker) {
        m_worker->stopAndWait();
        delete m_worker;
        m_worker = nullptr;
    }
}

void WebEncoder::post(std::function<QByteArray()> job, int clientId, bool asText)
{
    if (!m_worker || !job) return;
    m_worker->enqueue(Worker::Job{std::move(job), clientId, asText});
}
