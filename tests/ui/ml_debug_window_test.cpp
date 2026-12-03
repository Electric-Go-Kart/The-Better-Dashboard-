#include "Backend/ml_debug_feed.h"
#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QBuffer>
#include <QElapsedTimer>
#include <QGuiApplication>
#include <QQmlComponent>
#include <QQmlContext>
#include <QQmlEngine>
#include <QNetworkDatagram>
#include <QQuickItem>
#include <QQuickWindow>
#include <QThread>

static void wait(int ms)
{
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < ms) {
        QCoreApplication::processEvents();
        QThread::msleep(5);
    }
}

static bool hasItem(QQuickItem *item, const QString &name)
{
    if (item->objectName() == name)
        return true;
    for (QQuickItem *child : item->childItems())
        if (hasItem(child, name))
            return true;
    return false;
}

int main(int argc, char **argv)
{
    QGuiApplication app(argc, argv);
    qmlRegisterModule("QMLCDash", 1, 0);
    QUdpSocket camera, yolo;
    if (!camera.bind(QHostAddress::LocalHost, quint16(5620))
        || !yolo.bind(QHostAddress::LocalHost, quint16(5622)))
        qFatal("debug test ports unavailable");
    MlDebugFeed debug;
    PlannerFeed planner;
    LidarFeed lidar;
    QQmlEngine engine;
    engine.addImageProvider("mldebug", new CameraImageProvider(debug.store()));
    engine.rootContext()->setContextProperty("mlDebugFeed", &debug);
    engine.rootContext()->setContextProperty("plannerFeed", &planner);
    engine.rootContext()->setContextProperty("lidarFeed", &lidar);
    bool qmlError = false;
    QObject::connect(&engine, &QQmlEngine::warnings, [&qmlError](const QList<QQmlError> &errors) {
        for (const QQmlError &error : errors)
            qWarning() << error;
        qmlError = true;
    });
    QQmlComponent component(&engine, QUrl::fromLocalFile(QStringLiteral(DEBUG_PAGE_PATH)));
    QObject *object = component.create();
    if (!object) {
        qWarning() << component.errors();
        qFatal("debug window failed to load");
    }
    QQuickWindow window;
    window.resize(800, 480);
    window.show();
    QQuickItem *page = qobject_cast<QQuickItem *>(object);
    if (!page) qFatal("debug page is not an item");
    page->setParentItem(window.contentItem());
    QObject *host = page->findChild<QObject *>("mlDebugPiHost");
    if (!host) qFatal("Pi host field not found");
    if (host->property("text").toString() != "192.168.77.2")
        qFatal("incorrect default sensor Pi address");
    host->setProperty("text", "127.0.0.1");
    page->setVisible(true);
    wait(100);
    if (!camera.hasPendingDatagrams() || !yolo.hasPendingDatagrams())
        qFatal("debug subscriptions not sent");
    const QNetworkDatagram request = camera.receiveDatagram();
    yolo.receiveDatagram();
    if (request.data() != "KART_DEBUG_V1") qFatal("wrong subscription");
    QImage image(100, 50, QImage::Format_RGB32);
    image.fill(Qt::green);
    QByteArray jpeg;
    QBuffer buffer(&jpeg);
    buffer.open(QIODevice::WriteOnly);
    if (!image.save(&buffer, "JPEG")) qFatal("JPEG encoding failed");
    camera.writeDatagram("I" + jpeg, request.senderAddress(), request.senderPort());
    yolo.writeDatagram(R"(J{"w":100,"h":50,"boxes":[{"u0":10,"v0":10,"u1":30,"v1":30,"cls":"person","conf":0.9}]})",
                       request.senderAddress(), request.senderPort());
    wait(100);
    if (!debug.cameraLive() || !debug.yoloLive() || debug.boxes().size() != 1)
        qFatal("debug frames not received");
    if (!hasItem(window.contentItem(), "yoloDebugBox"))
        qFatal("YOLO box was not rendered");
    auto *lidarCanvas = page->findChild<QQuickItem *>("mlDebugLidarCanvas");
    if (!lidarCanvas) qFatal("debug lidar canvas not found");
    lidar.setScan({QPointF(5, 0)});
    wait(100);
    const QPointF origin = lidarCanvas->mapToScene(QPointF(lidarCanvas->width() / 2,
                                                            lidarCanvas->height() / 2));
    const double scale = qMin(lidarCanvas->width(), lidarCanvas->height()) / 40;
    const QImage rendered = window.grabWindow().scaled(window.size(), Qt::IgnoreAspectRatio,
                                                        Qt::FastTransformation);
    const QColor pointColor = rendered.pixelColor(qRound(origin.x()), qRound(origin.y() - 5 * scale));
    if (pointColor.green() < 180 || pointColor.red() > 130)
        qFatal("incoming lidar point was not rendered without a planner feed");
    wait(2100);
    if (debug.cameraLive() || debug.yoloLive() || !debug.boxes().isEmpty())
        qFatal("stale debug data did not expire");
    camera.writeDatagram("I" + jpeg, request.senderAddress(), request.senderPort());
    yolo.writeDatagram(R"(J{"w":100,"h":50,"boxes":[]})", request.senderAddress(), request.senderPort());
    wait(100);
    if (!debug.cameraLive() || !debug.yoloLive())
        qFatal("debug data did not recover after going stale");
    QObject *close = page->findChild<QObject *>("closeMlDebug");
    if (!close || !QMetaObject::invokeMethod(close, "clicked")) qFatal("could not close debug page");
    wait(100);
    bool cameraStop = false, yoloStop = false;
    while (camera.hasPendingDatagrams())
        cameraStop |= camera.receiveDatagram().data() == "KART_DEBUG_STOP_V1";
    while (yolo.hasPendingDatagrams())
        yoloStop |= yolo.receiveDatagram().data() == "KART_DEBUG_STOP_V1";
    if (!cameraStop || !yoloStop || debug.cameraLive() || debug.yoloLive())
        qFatal("debug stream did not stop");
    delete object;
    engine.rootContext()->setContextProperty("dashboardController",
        QVariantMap{{"uiBrightness", 1.0}, {"unitsSystem", "Metric"}, {"driveMode", "Normal"},
                    {"canStatus", "offline"}, {"canOnline", false}});
    engine.rootContext()->setContextProperty("canController",
        QVariantMap{{"debugFramesEnabled", false}, {"debugFrameLog", ""}});
    QQmlComponent settings(&engine, QUrl::fromLocalFile(QStringLiteral(SETTINGS_PATH)));
    QObject *settingsObject = settings.create();
    if (!settingsObject) {
        qWarning() << settings.errors();
        qFatal("settings failed to load");
    }
    QQuickItem *settingsItem = qobject_cast<QQuickItem *>(settingsObject);
    if (!settingsItem) qFatal("settings page is not an item");
    settingsItem->setParentItem(window.contentItem());
    QObject *button = settingsObject->findChild<QObject *>("openMlDebug");
    QObject *settingsWindow = settingsObject->findChild<QObject *>("mlDebugWindow");
    if (!button || !settingsWindow) qFatal("settings debug controls not found");
    QObject *settingsHost = settingsWindow->findChild<QObject *>("mlDebugPiHost");
    if (!settingsHost) qFatal("settings debug host not found");
    settingsHost->setProperty("text", "127.0.0.1");
    if (!QMetaObject::invokeMethod(button, "clicked")) qFatal("could not click debug button");
    wait(100);
    if (!settingsWindow->property("visible").toBool() || !debug.active())
        qFatal("settings button did not open and subscribe");
    QQuickItem *settingsPanel = qobject_cast<QQuickItem *>(settingsWindow);
    if (!settingsPanel || settingsPanel->window() != &window
        || settingsPanel->width() != settingsItem->width() || settingsPanel->height() != settingsItem->height())
        qFatal("debug panel is not embedded in the settings window");
    settingsWindow->setProperty("visible", false);
    wait(100);
    if (debug.active()) qFatal("closing settings window did not stop debug");
    delete settingsObject;
    if (qmlError) qFatal("QML emitted runtime errors");
    return 0;
}
