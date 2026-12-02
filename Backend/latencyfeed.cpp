#include "latencyfeed.h"
#include "latencyprotocol.h"

#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkDatagram>
#include <algorithm>
#include <cmath>

namespace {
constexpr qint64 staleMs = 2000;
constexpr qsizetype cacheLimit = 256;
constexpr qsizetype historyLimit = 100;

bool nonnegativeNumber(const QJsonValue &value, double &out)
{
    if (!value.isDouble())
        return false;
    out = value.toDouble();
    return std::isfinite(out) && out >= 0;
}
}

LatencyFeed::LatencyFeed(bool clockSynced, double yellowMs, double redMs, QObject *parent)
    : QObject(parent), m_clockSynced(clockSynced), m_yellowMs(yellowMs), m_redMs(redMs)
{
    if (!std::isfinite(m_yellowMs) || !std::isfinite(m_redMs)
        || m_yellowMs <= 0 || m_redMs <= m_yellowMs) {
        m_yellowMs = 100;
        m_redMs = 200;
    }
    m_clock.start();
    connect(&m_socket, &QUdpSocket::readyRead, this, &LatencyFeed::readPending);
    connect(&m_timer, &QTimer::timeout, this, &LatencyFeed::expire);
    m_timer.start(250);
}

bool LatencyFeed::listen(quint16 port, const QHostAddress &address)
{
    if (!m_socket.bind(address, port, QUdpSocket::ShareAddress)) {
        qWarning() << "Latency feed: cannot bind UDP address" << address.toString()
                   << "port" << port << m_socket.errorString();
        return false;
    }
    return true;
}

void LatencyFeed::readPending()
{
    while (m_socket.hasPendingDatagrams()) {
        const auto data = m_socket.receiveDatagram().data();
        const QJsonDocument doc = QJsonDocument::fromJson(data);
        if (!doc.isObject())
            continue;
        const QJsonObject o = doc.object();
        QString session;
        qint64 seq;
        double producer, sent;
        if (!o.value("version").isDouble() || o.value("version").toDouble() != 1
            || !LatencyProtocol::id(o, session, seq)
            || !nonnegativeNumber(o.value("producer_ms"), producer)
            || !nonnegativeNumber(o.value("sent_unix_ms"), sent)
            || !o.value("stages").isArray() || !o.value("lidar_used").isBool())
            continue;
        const QJsonArray stages = o.value("stages").toArray();
        if (stages.size() > 128)
            continue;
        QVariantList parsed;
        bool valid = true;
        for (const auto &value : stages) {
            if (!value.isObject()) { valid = false; break; }
            const auto stage = value.toObject();
            const auto name = stage.value("name");
            double start, end;
            if (!name.isString() || name.toString().isEmpty() || name.toString().size() > 256
                || !nonnegativeNumber(stage.value("start_ms"), start)
                || !nonnegativeNumber(stage.value("end_ms"), end)
                || end < start || end > producer) {
                valid = false;
                break;
            }
            QVariantMap details;
            if (stage.contains("details_ms")) {
                if (!stage.value("details_ms").isObject()) { valid = false; break; }
                const QJsonObject values = stage.value("details_ms").toObject();
                if (values.size() > 32) { valid = false; break; }
                for (auto it = values.begin(); it != values.end(); ++it) {
                    double duration;
                    if (it.key().isEmpty() || it.key().size() > 128
                        || !nonnegativeNumber(it.value(), duration)) {
                        valid = false;
                        break;
                    }
                    details.insert(it.key(), duration);
                }
                if (!valid)
                    break;
            }
            parsed.append(QVariantMap{{"name", name.toString()}, {"start_ms", start},
                                      {"end_ms", end}, {"details_ms", details}});
        }
        if (!valid)
            continue;
        expire();
        const Key key(session, seq);
        if (m_consumed.contains(key) || m_telemetry.contains(key))
            continue;
        m_telemetry.insert(key, Telemetry{producer, sent, parsed, o.value("lidar_used").toBool(), m_clock.elapsed()});
        correlate(key);
        boundCaches();
    }
}

void LatencyFeed::detectionApplied(const QString &session, qint64 seq, qint64 receivedUnixMs)
{
    if (session.isEmpty() || session.size() > 256 || seq < 0
        || seq > 9007199254740991LL || receivedUnixMs < 0)
        return;
    expire();
    const Key key(session, seq);
    if (m_consumed.contains(key) || m_detections.contains(key))
        return;
    m_detections.insert(key, Detection{receivedUnixMs, m_clock.elapsed(), ++m_detectionOrder});
    correlate(key);
    boundCaches();
}

void LatencyFeed::correlate(const Key &key)
{
    if (!m_telemetry.contains(key) || !m_detections.contains(key))
        return;
    const Telemetry telemetry = m_telemetry.take(key);
    const Detection detection = m_detections.take(key);
    const qint64 now = m_clock.elapsed();
    m_consumed.insert(key, now);
    const double network = double(detection.receivedUnixMs) - telemetry.sentUnixMs;
    const bool totalAvailable = m_clockSynced && std::isfinite(network) && network >= 0
                                && std::isfinite(telemetry.producerMs + network);
    if (totalAvailable) {
        m_totals.append(telemetry.producerMs + network);
        if (m_totals.size() > historyLimit)
            m_totals.removeFirst();
        QList<double> sorted = m_totals;
        std::sort(sorted.begin(), sorted.end());
        m_p95TotalMs = sorted.at(qsizetype(std::ceil(sorted.size() * 0.95)) - 1);
    }
    if (detection.order > m_latestDetectionOrder) {
        m_latestDetectionOrder = detection.order;
        m_lastMatchAt = detection.cachedAt;
        m_available = true;
        m_producerMs = telemetry.producerMs;
        m_totalAvailable = totalAvailable;
        m_networkMs = totalAvailable ? network : 0;
        m_totalMs = totalAvailable ? telemetry.producerMs + network : 0;
        m_stages = telemetry.stages;
        m_lidarUsed = telemetry.lidarUsed;
    }
    emit changed();
}

void LatencyFeed::expire()
{
    const qint64 now = m_clock.elapsed();
    for (auto it = m_telemetry.begin(); it != m_telemetry.end();)
        it = now - it->cachedAt >= staleMs ? m_telemetry.erase(it) : ++it;
    for (auto it = m_detections.begin(); it != m_detections.end();)
        it = now - it->cachedAt >= staleMs ? m_detections.erase(it) : ++it;
    for (auto it = m_consumed.begin(); it != m_consumed.end();)
        it = now - it.value() >= staleMs ? m_consumed.erase(it) : ++it;
    if (m_available && now - m_lastMatchAt >= staleMs) {
        m_available = false;
        m_totalAvailable = false;
        m_stages.clear();
        m_totals.clear();
        emit changed();
    }
}

void LatencyFeed::boundCaches()
{
    auto trim = [](auto &cache, auto timeOf) {
        while (cache.size() > cacheLimit) {
            auto oldest = cache.begin();
            for (auto it = cache.begin(); it != cache.end(); ++it)
                if (timeOf(it.value()) < timeOf(oldest.value()))
                    oldest = it;
            cache.erase(oldest);
        }
    };
    trim(m_telemetry, [](const Telemetry &v) { return v.cachedAt; });
    trim(m_detections, [](const Detection &v) { return v.cachedAt; });
    trim(m_consumed, [](qint64 v) { return v; });
}
