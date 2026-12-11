#include "ml_debug_feed.h"

#include <QDebug>
#include <QHostInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkDatagram>

MlDebugFeed::MlDebugFeed(QObject *parent)
    : QObject(parent), m_store(std::make_shared<CameraFrameStore>())
{
    connect(&m_socket, &QUdpSocket::readyRead, this, &MlDebugFeed::readPending);
    m_timer.setInterval(1000);
    connect(&m_timer, &QTimer::timeout, this, &MlDebugFeed::tick);
}

MlDebugFeed::~MlDebugFeed()
{
    stop();
}

void MlDebugFeed::start(const QString &host)
{
    stop();
    m_error.clear();
    if (host.trimmed().isEmpty()) {
        m_error = QStringLiteral("Enter the Pi hostname or IPv4 address");
        emit changed();
        return;
    }
    const QHostInfo info = QHostInfo::fromName(host.trimmed());
    for (const QHostAddress &address : info.addresses()) {
        if (address.protocol() == QAbstractSocket::IPv4Protocol) {
            m_host = address;
            break;
        }
    }
    if (m_host.isNull()) {
        m_error = QStringLiteral("Cannot resolve Pi address: ") + host;
        emit changed();
        return;
    }
    if (!m_socket.bind(QHostAddress::AnyIPv4, quint16(0))) {
        m_error = QStringLiteral("Cannot open debug socket: ") + m_socket.errorString();
        emit changed();
        return;
    }
    m_active = true;
    sendControl("KART_DEBUG_V1");
    m_timer.start();
    emit changed();
}

void MlDebugFeed::sendControl(const QByteArray &message)
{
    for (const quint16 port : {quint16(5620), quint16(5622)}) {
        if (m_socket.writeDatagram(message, m_host, port) < 0) {
            m_error = QStringLiteral("Debug request failed: ") + m_socket.errorString();
            qWarning() << m_error;
            emit changed();
        }
    }
}

void MlDebugFeed::stop()
{
    if (m_active)
        sendControl("KART_DEBUG_STOP_V1");
    m_timer.stop();
    m_socket.close();
    m_active = m_cameraLive = m_yoloLive = false;
    m_host = QHostAddress();
    m_boxes.clear();
    m_cameraAge.invalidate();
    m_yoloAge.invalidate();
    emit changed();
}

void MlDebugFeed::readPending()
{
    while (m_socket.hasPendingDatagrams()) {
        const QNetworkDatagram datagram = m_socket.receiveDatagram();
        if (!m_active || datagram.senderAddress() != m_host)
            continue;
        const QByteArray data = datagram.data();
        if (data.startsWith('I') && datagram.senderPort() == 5620) {
            const QImage image = QImage::fromData(data.mid(1), "JPEG");
            if (image.isNull()) {
                qWarning() << "Invalid debug camera image";
                continue;
            }
            m_store->set(image);
            ++m_frameCount;
            m_cameraAge.restart();
            m_cameraLive = true;
            emit changed();
        } else if (data.startsWith('J') && datagram.senderPort() == 5622) {
            QJsonParseError error;
            const QJsonObject msg = QJsonDocument::fromJson(data.mid(1), &error).object();
            if (error.error != QJsonParseError::NoError || !msg.value("boxes").isArray()
                || !msg.value("w").isDouble() || !msg.value("h").isDouble()
                || msg.value("w").toInt() <= 0 || msg.value("h").toInt() <= 0) {
                qWarning() << "Invalid YOLO debug datagram";
                continue;
            }
            m_boxes = msg.value("boxes").toArray().toVariantList();
            m_boxWidth = msg.value("w").toInt();
            m_boxHeight = msg.value("h").toInt();
            m_yoloAge.restart();
            m_yoloLive = true;
            emit changed();
        }
    }
}

void MlDebugFeed::tick()
{
    sendControl("KART_DEBUG_V1");
    if (m_cameraLive && m_cameraAge.elapsed() > 1500)
        m_cameraLive = false;
    if (m_yoloLive && m_yoloAge.elapsed() > 1500) {
        m_yoloLive = false;
        m_boxes.clear();
    }
    emit changed();
}
