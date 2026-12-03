#include "Backend/dashboardcontroller.h"
#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"
#include "Backend/latencyfeed.h"

#include <QAbstractListModel>
#include <QGuiApplication>
#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QQmlComponent>
#include <QQmlContext>
#include <QQmlEngine>
#include <QQuickItem>
#include <QQuickView>
#include <QTest>
#include <QUdpSocket>

class EmptyDetections : public QAbstractListModel
{
    Q_OBJECT
    Q_PROPERTY(double closestDistance READ closestDistance CONSTANT)
    Q_PROPERTY(bool demo READ demo CONSTANT)
public:
    int rowCount(const QModelIndex & = QModelIndex()) const override { return 0; }
    QVariant data(const QModelIndex &, int) const override { return {}; }
    double closestDistance() const { return -1; }
    bool demo() const { return false; }
};

static QQuickItem *findVisualItem(QQuickItem *item, const QString &name)
{
    if (item->objectName() == name)
        return item;
    for (auto *child : item->childItems())
        if (auto *found = findVisualItem(child, name))
            return found;
    return nullptr;
}

int main(int argc, char **argv)
{
    QGuiApplication app(argc, argv);
    qmlRegisterModule("QMLCDash", 1, 0);
    DashboardController controller;
    controller.updateLeftRpm(1000);
    if (controller.settingsAccessAllowed()) qFatal("settings should be unavailable at speed");
    LidarFeed lidar;
    PlannerFeed planner;
    LatencyFeed latency(false, 10, 20);
    QUdpSocket reservation;
    if (!reservation.bind(QHostAddress::LocalHost, quint16(0))) qFatal("port reservation failed");
    const quint16 latencyPort = reservation.localPort();
    reservation.close();
    if (!latency.listen(latencyPort)) qFatal("latency bind failed");
    EmptyDetections detections;
    QQuickView view;
    view.rootContext()->setContextProperty("dashboardController", &controller);
    view.rootContext()->setContextProperty("lidarFeed", &lidar);
    view.rootContext()->setContextProperty("plannerFeed", &planner);
    view.rootContext()->setContextProperty("latencyFeed", &latency);
    view.rootContext()->setContextProperty("detectionModel", &detections);
    view.rootContext()->setContextProperty("uiSweepTestEnabled", false);
    const QUrl appUrl = QUrl::fromLocalFile(QStringLiteral(APP_PATH));
    QQmlComponent component(view.engine());
    component.setData(R"(
        import QtQuick
        import QtQuick.Controls
        import "." as Dashboard
        StackView {
            id: stack
            width: 800
            height: 480
            initialItem: Dashboard.App { stackView: stack }
        }
    )", appUrl);
    QObject *root = component.create();
    if (!root) {
        qWarning() << component.errors();
        qFatal("dashboard failed to load");
    }
    view.setContent(appUrl, &component, root);
    view.show();
    QTest::qWait(300);
    auto *button = view.rootObject()->findChild<QQuickItem *>("openKartSees");
    if (!button) qFatal("kart view button not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      button->mapToScene(QPointF(button->width() / 2, button->height() / 2)).toPoint());
    QTest::qWait(500);
    if (view.rootObject()->property("depth").toInt() != 2)
        qFatal("main dash button did not open full page");
    auto *page = view.rootObject()->findChild<QQuickItem *>("kartSeesPage");
    if (!page || page->width() != view.width() || page->height() != view.height()
        || qAbs(page->property("fovDeg").toDouble() - 70.4) > 0.001)
        qFatal("full-page kart view or centre camera field of view is incorrect");
    auto *latencyButton = page->findChild<QQuickItem *>("openLatency");
    if (!latencyButton) qFatal("latency button not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      latencyButton->mapToScene(QPointF(latencyButton->width() / 2, latencyButton->height() / 2)).toPoint());
    QTest::qWait(100);
    auto *panel = page->findChild<QQuickItem *>("latencyPanel");
    if (!panel) qFatal("latency panel did not open");
    auto *gauge = panel->findChild<QQuickItem *>("latencyTotalGauge");
    auto *gaugeFill = panel->findChild<QQuickItem *>("latencyGaugeFill");
    auto *gaugeLabel = panel->findChild<QObject *>("latencyGaugeLabel");
    auto *producerText = panel->findChild<QObject *>("latencyProducerText");
    if (!gauge || !gauge->isVisible() || !gaugeFill || !gaugeLabel || !producerText)
        qFatal("latency gauge not visible");
    latency.detectionApplied("ui-test", 1, QDateTime::currentMSecsSinceEpoch());
    QJsonObject stage{{"name", "YOLO"}, {"start_ms", 5}, {"end_ms", 20},
                      {"details_ms", QJsonObject{{"preprocess", 2}, {"ncnn_extract", 8}}}};
    QJsonObject telemetry{{"version", 1}, {"session", "ui-test"}, {"seq", 1},
                          {"producer_ms", 30}, {"sent_unix_ms", double(QDateTime::currentMSecsSinceEpoch())},
                          {"lidar_used", false}, {"stages", QJsonArray{stage}}};
    QUdpSocket sender;
    sender.writeDatagram(QJsonDocument(telemetry).toJson(QJsonDocument::Compact),
                         QHostAddress::LocalHost, latencyPort);
    QTest::qWait(100);
    auto *details = findVisualItem(panel, "latencyStageDetails");
    if (!details || !details->property("text").toString().contains("preprocess: 2.0 ms"))
        qFatal("latency stage details not displayed");
    if (gauge->property("valueAvailable").toBool() || gauge->property("fraction").toDouble() != 0
        || gaugeLabel->property("text").toString() != "TOTAL UNAVAILABLE"
        || !producerText->property("text").toString().contains("30.0 ms"))
        qFatal("unsynced gauge must be unavailable with producer timing separate");

    LatencyFeed synced(true, 10, 20);
    if (!reservation.bind(QHostAddress::LocalHost, quint16(0))) qFatal("port reservation failed");
    const quint16 syncedPort = reservation.localPort();
    reservation.close();
    if (!synced.listen(syncedPort)) qFatal("synced latency bind failed");
    view.rootContext()->setContextProperty("latencyFeed", &synced);
    synced.detectionApplied("ui-test", 2, 1005);
    telemetry["seq"] = 2;
    telemetry["producer_ms"] = 10;
    telemetry["sent_unix_ms"] = 1000;
    telemetry["stages"] = QJsonArray{};
    sender.writeDatagram(QJsonDocument(telemetry).toJson(QJsonDocument::Compact),
                         QHostAddress::LocalHost, syncedPort);
    QTest::qWait(100);
    if (!gauge->property("valueAvailable").toBool()
        || qAbs(gauge->property("fraction").toDouble() - 0.5) > 0.001
        || gaugeFill->property("color").value<QColor>() != QColor("#f2bf63")
        || gaugeLabel->property("text").toString() != "TOTAL 15.0 ms")
        qFatal("synced gauge did not use configured yellow threshold");

    synced.detectionApplied("ui-test", 3, 1200);
    telemetry["seq"] = 3;
    sender.writeDatagram(QJsonDocument(telemetry).toJson(QJsonDocument::Compact),
                         QHostAddress::LocalHost, syncedPort);
    QTest::qWait(100);
    if (gauge->property("fraction").toDouble() != 1
        || gaugeFill->property("color").value<QColor>() != QColor("#ff7b7b")
        || gaugeLabel->property("text").toString() != "TOTAL 210.0 ms")
        qFatal("gauge must saturate and use configured red threshold");
    auto *latencyClose = panel->findChild<QQuickItem *>("closeLatency");
    if (!latencyClose) qFatal("latency close button not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      latencyClose->mapToScene(QPointF(latencyClose->width() / 2, latencyClose->height() / 2)).toPoint());
    QTest::qWait(100);
    if (page->findChild<QQuickItem *>("latencyPanel")) qFatal("latency panel did not close");
    auto *close = page->findChild<QQuickItem *>("kartSeesClose");
    if (!close || close->property("text").toString() != "Back")
        qFatal("page back button not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      close->mapToScene(QPointF(close->width() / 2, close->height() / 2)).toPoint());
    QTest::qWait(500);
    if (view.rootObject()->property("depth").toInt() != 1) qFatal("kart page did not close");
    return 0;
}

#include "dashboard_drawer_test.moc"
