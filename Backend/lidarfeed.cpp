#include "lidarfeed.h"

#include <QDebug>
#include <QHostAddress>
#include <QNetworkDatagram>
#include <QtEndian>
#include <algorithm>
#include <cmath>

namespace {
constexpr qint64 kPointLifetimeMs = 500;
constexpr int kMaxPointsPerSector = 16;
constexpr double kPi = 3.14159265358979323846;
}

LidarFeed::LidarFeed(QObject *parent)
    : QObject(parent)
{
    m_clock.start();
    m_staleTimer.setInterval(50);
    connect(&m_staleTimer, &QTimer::timeout, this, &LidarFeed::checkStale);
    m_staleTimer.start();
    connect(&m_socket, &QUdpSocket::readyRead, this, &LidarFeed::readPending);
}

bool LidarFeed::listen(quint16 port, const QHostAddress &address)
{
    if (!m_socket.bind(address, port, QUdpSocket::ShareAddress)) {
        qWarning() << "Lidar feed: cannot bind UDP address" << address.toString()
                   << "port" << port << m_socket.errorString();
        return false;
    }
    return true;
}

void LidarFeed::readPending()
{
    while (m_socket.hasPendingDatagrams()) {
        const QByteArray data = m_socket.receiveDatagram().data();
        if (data.size() % 4 != 0) {
            qWarning() << "Lidar feed: invalid datagram length" << data.size();
            continue;
        }
        const int count = data.size() / 4;
        QList<QPointF> scan;
        scan.reserve(count);
        const uchar *raw = reinterpret_cast<const uchar *>(data.constData());
        for (int i = 0; i < count; ++i) {
            const qint16 x = qFromLittleEndian<qint16>(raw + i * 4);
            const qint16 y = qFromLittleEndian<qint16>(raw + i * 4 + 2);
            scan.append(QPointF(x / 100.0, y / 100.0));
        }
        setScan(scan);
    }
}

void LidarFeed::setScan(const QList<QPointF> &scan)
{
    const qint64 now = m_clock.elapsed();
    if (m_rawPoints != scan) {
        m_rawPoints = scan;
        emit rawPointsChanged();
    }
    std::array<bool, AngleBins> updated{};
    for (const QPointF &point : scan) {
        if (!std::isfinite(point.x()) || !std::isfinite(point.y())
            || (point.x() == 0 && point.y() == 0))
            continue;
        const double angle = std::atan2(point.y(), point.x());
        const int index = std::clamp(int((angle + kPi) * AngleBins / (2 * kPi)), 0, AngleBins - 1);
        Sector &sector = m_sectors[index];
        if (!updated[index]) {
            sector.points.clear();
            sector.receivedMs = now;
            updated[index] = true;
        }
        if (sector.points.size() < kMaxPointsPerSector)
            sector.points.append(point);
    }
    m_sinceScan.restart();
    updatePoints();
    if (!m_streaming) {
        m_streaming = true;
        emit streamingChanged();
    }
}

void LidarFeed::checkStale()
{
    updatePoints();
    if (!m_rawPoints.isEmpty() && m_sinceScan.isValid()
        && m_sinceScan.elapsed() > kPointLifetimeMs) {
        m_rawPoints.clear();
        emit rawPointsChanged();
    }
    if (m_streaming && (!m_sinceScan.isValid() || m_sinceScan.elapsed() > 1500)) {
        m_streaming = false;
        emit streamingChanged();
    }
}

void LidarFeed::updatePoints()
{
    const qint64 now = m_clock.elapsed();
    QList<QPointF> points;
    for (Sector &sector : m_sectors) {
        if (sector.receivedMs >= 0 && now - sector.receivedMs > kPointLifetimeMs) {
            sector.points.clear();
            sector.receivedMs = -1;
        }
        points.append(sector.points);
    }
    if (points != m_points) {
        m_points = points;
        emit pointsChanged();
    }
}
