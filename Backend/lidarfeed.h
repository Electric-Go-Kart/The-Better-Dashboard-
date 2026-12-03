#pragma once

#include <QElapsedTimer>
#include <QHostAddress>
#include <QList>
#include <QObject>
#include <QPointF>
#include <QTimer>
#include <QUdpSocket>
#include <array>

// Receives low-density lidar scans from ml-tools/ingest/simulated/carla/carla_vesc_bridge.py.
// Each UDP datagram is one scan: little-endian int16 pairs (x forward, y right) in centimetres.
class LidarFeed : public QObject
{
    Q_OBJECT
    Q_PROPERTY(QList<QPointF> points READ points NOTIFY pointsChanged)
    Q_PROPERTY(QList<QPointF> rawPoints READ rawPoints NOTIFY rawPointsChanged)
    Q_PROPERTY(bool streaming READ streaming NOTIFY streamingChanged)

public:
    explicit LidarFeed(QObject *parent = nullptr);

    bool listen(quint16 port, const QHostAddress &address = QHostAddress::LocalHost);
    void setScan(const QList<QPointF> &scan);
    QList<QPointF> points() const { return m_points; }
    QList<QPointF> rawPoints() const { return m_rawPoints; }
    bool streaming() const { return m_streaming; }

signals:
    void pointsChanged();
    void rawPointsChanged();
    void streamingChanged();

private:
    void readPending();
    void checkStale();
    void updatePoints();

    static constexpr int AngleBins = 1440;
    struct Sector {
        qint64 receivedMs = -1;
        QList<QPointF> points;
    };
    QUdpSocket m_socket;
    QTimer m_staleTimer;
    QElapsedTimer m_sinceScan;
    QElapsedTimer m_clock;
    std::array<Sector, AngleBins> m_sectors;
    QList<QPointF> m_points;
    QList<QPointF> m_rawPoints;
    bool m_streaming = false;
};
