#pragma once

#include "camerafeed.h"

#include <QElapsedTimer>
#include <QHostAddress>
#include <QObject>
#include <QTimer>
#include <QUdpSocket>
#include <QVariantList>

class MlDebugFeed : public QObject
{
    Q_OBJECT
    Q_PROPERTY(bool active READ active NOTIFY changed)
    Q_PROPERTY(bool cameraLive READ cameraLive NOTIFY changed)
    Q_PROPERTY(bool yoloLive READ yoloLive NOTIFY changed)
    Q_PROPERTY(int frameCount READ frameCount NOTIFY changed)
    Q_PROPERTY(QVariantList boxes READ boxes NOTIFY changed)
    Q_PROPERTY(int boxWidth READ boxWidth NOTIFY changed)
    Q_PROPERTY(int boxHeight READ boxHeight NOTIFY changed)
    Q_PROPERTY(QString error READ error NOTIFY changed)

public:
    explicit MlDebugFeed(QObject *parent = nullptr);
    ~MlDebugFeed() override;
    Q_INVOKABLE void start(const QString &host);
    Q_INVOKABLE void stop();
    bool active() const { return m_active; }
    bool cameraLive() const { return m_cameraLive; }
    bool yoloLive() const { return m_yoloLive; }
    int frameCount() const { return m_frameCount; }
    QVariantList boxes() const { return m_boxes; }
    int boxWidth() const { return m_boxWidth; }
    int boxHeight() const { return m_boxHeight; }
    QString error() const { return m_error; }
    std::shared_ptr<CameraFrameStore> store() const { return m_store; }

signals:
    void changed();

private:
    void sendControl(const QByteArray &message);
    void readPending();
    void tick();
    QUdpSocket m_socket;
    QTimer m_timer;
    QHostAddress m_host;
    QElapsedTimer m_cameraAge, m_yoloAge;
    std::shared_ptr<CameraFrameStore> m_store;
    QVariantList m_boxes;
    QString m_error;
    int m_frameCount = 0, m_boxWidth = 0, m_boxHeight = 0;
    bool m_active = false, m_cameraLive = false, m_yoloLive = false;
};
