#include "Backend/dashboardcontroller.h"
#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QAbstractListModel>
#include <QGuiApplication>
#include <QQmlComponent>
#include <QQmlContext>
#include <QQmlEngine>
#include <QQuickItem>
#include <QQuickView>
#include <QTest>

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

class EmptyDebug : public QObject
{
    Q_OBJECT
public:
    Q_INVOKABLE void stop() {}
};

int main(int argc, char **argv)
{
    QGuiApplication app(argc, argv);
    qmlRegisterModule("QMLCDash", 1, 0);
    DashboardController controller;
    controller.updateLeftRpm(1000);
    if (controller.settingsAccessAllowed()) qFatal("settings should be unavailable at speed");
    LidarFeed lidar;
    PlannerFeed planner;
    EmptyDetections detections;
    EmptyDebug debug;
    QQuickView view;
    view.rootContext()->setContextProperty("dashboardController", &controller);
    view.rootContext()->setContextProperty("lidarFeed", &lidar);
    view.rootContext()->setContextProperty("plannerFeed", &planner);
    view.rootContext()->setContextProperty("detectionModel", &detections);
    view.rootContext()->setContextProperty("canController",
        QVariantMap{{"debugFramesEnabled", false}, {"debugFrameLog", ""}});
    view.rootContext()->setContextProperty("mlDebugFeed", &debug);
    view.rootContext()->setContextProperty("simulationSettingsUnlocked", false);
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
    auto *mainDashboard = view.rootObject()->findChild<QObject *>("mainDashboard");
    if (!mainDashboard || !QMetaObject::invokeMethod(mainDashboard, "settingsRequested"))
        qFatal("settings request failed");
    QTest::qWait(100);
    if (view.rootObject()->property("depth").toInt() != 1)
        qFatal("settings should remain locked at speed");
    view.rootContext()->setContextProperty("simulationSettingsUnlocked", true);
    if (!QMetaObject::invokeMethod(mainDashboard, "settingsRequested"))
        qFatal("simulation settings request failed");
    QTest::qWait(500);
    if (view.rootObject()->property("depth").toInt() != 2
        || !view.rootObject()->findChild<QObject *>("openLatency"))
        qFatal("simulation override did not open settings at speed");
    if (controller.settingsAccessAllowed())
        qFatal("simulation override changed the real speed restriction");
    auto *settingsReturn = view.rootObject()->findChild<QObject *>("returnToMainDash");
    if (!settingsReturn || !QMetaObject::invokeMethod(settingsReturn, "clicked"))
        qFatal("could not return from settings");
    QTest::qWait(500);
    if (view.rootObject()->property("depth").toInt() != 1)
        qFatal("settings did not close");
    view.rootContext()->setContextProperty("simulationSettingsUnlocked", false);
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
    if (page->findChild<QQuickItem *>("openLatency")) qFatal("latency button still on kart page");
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
