#pragma once

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QPointF>
#include <QTimer>
#include <QUdpSocket>
#include <QVariantMap>

class PlannerFeed : public QObject
{
    Q_OBJECT
    Q_PROPERTY(QVariantMap state READ state NOTIFY changed)
    Q_PROPERTY(QList<QPointF> points READ points NOTIFY changed)
    Q_PROPERTY(bool streaming READ streaming NOTIFY changed)

public:
    explicit PlannerFeed(QObject *parent = nullptr);
    bool listen(quint16 port);
    QVariantMap state() const { return m_state; }
    QList<QPointF> points() const { return m_points; }
    bool streaming() const { return m_streaming; }

signals:
    void changed();

private:
    void readPending();
    void checkStale();
    QUdpSocket m_socket;
    QTimer m_timer;
    QElapsedTimer m_sincePacket;
    QVariantMap m_state;
    QList<QPointF> m_points;
    bool m_streaming = false;
};
