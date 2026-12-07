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
    QQuickView view;
    view.rootContext()->setContextProperty("dashboardController", &controller);
    view.rootContext()->setContextProperty("lidarFeed", &lidar);
    view.rootContext()->setContextProperty("plannerFeed", &planner);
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
