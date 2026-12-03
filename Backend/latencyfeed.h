#pragma once

#include <QElapsedTimer>
#include <QHash>
#include <QHostAddress>
#include <QObject>
#include <QTimer>
#include <QUdpSocket>
#include <QVariantList>

class LatencyFeed : public QObject
{
    Q_OBJECT
    Q_PROPERTY(bool available READ available NOTIFY changed)
    Q_PROPERTY(bool totalAvailable READ totalAvailable NOTIFY changed)
    Q_PROPERTY(double producerMs READ producerMs NOTIFY changed)
    Q_PROPERTY(double networkMs READ networkMs NOTIFY changed)
    Q_PROPERTY(double totalMs READ totalMs NOTIFY changed)
    Q_PROPERTY(double p95TotalMs READ p95TotalMs NOTIFY changed)
    Q_PROPERTY(QVariantList stages READ stages NOTIFY changed)
    Q_PROPERTY(bool lidarUsed READ lidarUsed NOTIFY changed)
    Q_PROPERTY(double yellowMs READ yellowMs CONSTANT)
    Q_PROPERTY(double redMs READ redMs CONSTANT)

public:
    explicit LatencyFeed(bool clockSynced = false, double yellowMs = 100,
                         double redMs = 200, QObject *parent = nullptr);
    bool listen(quint16 port, const QHostAddress &address = QHostAddress::LocalHost);
    bool available() const { return m_available; }
    bool totalAvailable() const { return m_totalAvailable; }
    double producerMs() const { return m_producerMs; }
    double networkMs() const { return m_networkMs; }
    double totalMs() const { return m_totalMs; }
    double p95TotalMs() const { return m_p95TotalMs; }
    QVariantList stages() const { return m_stages; }
    bool lidarUsed() const { return m_lidarUsed; }
    double yellowMs() const { return m_yellowMs; }
    double redMs() const { return m_redMs; }

public slots:
    void detectionApplied(const QString &session, qint64 seq, qint64 receivedUnixMs);

signals:
    void changed();

private:
    using Key = QPair<QString, qint64>;
    struct Telemetry {
        double producerMs;
        double sentUnixMs;
        QVariantList stages;
        bool lidarUsed;
        qint64 cachedAt;
    };
    struct Detection {
        qint64 receivedUnixMs;
        qint64 cachedAt;
        quint64 order;
    };
    void readPending();
    void expire();
    void correlate(const Key &key);
    void boundCaches();

    QUdpSocket m_socket;
    QTimer m_timer;
    QElapsedTimer m_clock;
    QHash<Key, Telemetry> m_telemetry;
    QHash<Key, Detection> m_detections;
    QHash<Key, qint64> m_consumed;
    QList<double> m_totals;
    bool m_clockSynced;
    double m_yellowMs;
    double m_redMs;
    bool m_available = false;
    bool m_totalAvailable = false;
    double m_producerMs = 0;
    double m_networkMs = 0;
    double m_totalMs = 0;
    double m_p95TotalMs = 0;
    QVariantList m_stages;
    bool m_lidarUsed = false;
    quint64 m_detectionOrder = 0;
    quint64 m_latestDetectionOrder = 0;
    qint64 m_lastMatchAt = -1;
};
