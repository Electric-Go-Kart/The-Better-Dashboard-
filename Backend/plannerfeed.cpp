#include "plannerfeed.h"

#include <QDebug>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkDatagram>
#include <cmath>

namespace {
bool number(const QJsonValue &value)
{
    return value.isDouble() && std::isfinite(value.toDouble());
}
}

PlannerFeed::PlannerFeed(QObject *parent) : QObject(parent)
{
    connect(&m_socket, &QUdpSocket::readyRead, this, &PlannerFeed::readPending);
    connect(&m_timer, &QTimer::timeout, this, &PlannerFeed::checkStale);
    m_timer.start(100);
}

bool PlannerFeed::listen(quint16 port)
{
    if (!m_socket.bind(QHostAddress::AnyIPv4, port)) {
        qWarning() << "Planner feed: cannot bind UDP port" << port << m_socket.errorString();
        return false;
    }
    return true;
}

void PlannerFeed::readPending()
{
    while (m_socket.hasPendingDatagrams()) {
        QJsonParseError error;
        const QJsonDocument doc = QJsonDocument::fromJson(m_socket.receiveDatagram().data(), &error);
        const QJsonObject msg = doc.object();
        const QJsonArray kart = msg.value("kart").toArray();
        const QJsonValue laneValue = msg.value("lane");
        const QJsonObject lane = laneValue.toObject();
        bool valid = error.error == QJsonParseError::NoError && doc.isObject()
            && msg.value("state").isString() && number(msg.value("v"))
            && number(msg.value("v_target")) && number(msg.value("nudge"))
            && msg.value("pts").isArray() && kart.size() == 4;
        for (const QJsonValue &v : kart)
            valid = valid && number(v);
        if (!laneValue.isNull() && !laneValue.isUndefined()) {
            valid = valid && laneValue.isObject() && lane.value("valid").isBool();
            if (lane.value("valid").toBool()) {
                valid = valid && number(lane.value("offset")) && number(lane.value("heading"))
                    && (lane.value("curv").isUndefined() || number(lane.value("curv")))
                    && (lane.value("width").isUndefined() || lane.value("width").isNull()
                        || number(lane.value("width")));
            }
        }
        for (const char *key : {"a_req", "gap"})
            valid = valid && (msg.value(key).isNull() || number(msg.value(key)));
        QList<QPointF> points;
        for (const QJsonValue &value : msg.value("pts").toArray()) {
            const QJsonArray pt = value.toArray();
            if (!value.isArray() || pt.size() != 2 || !number(pt[0]) || !number(pt[1])) {
                valid = false;
                break;
            }
            points.append(QPointF(pt[0].toDouble(), pt[1].toDouble()));
        }
        if (!valid) {
            qWarning() << "Planner feed: invalid debug datagram";
            continue;
        }
        m_state = msg.toVariantMap();
        m_points = points;
        m_sincePacket.restart();
        m_streaming = true;
        emit changed();
    }
}

void PlannerFeed::checkStale()
{
    if (m_streaming && m_sincePacket.elapsed() > 1000) {
        m_streaming = false;
        m_state.clear();
        m_points.clear();
        emit changed();
    }
}
