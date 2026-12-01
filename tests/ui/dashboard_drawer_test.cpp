#include "Backend/dashboardcontroller.h"
#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QAbstractListModel>
#include <QGuiApplication>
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
    view.setSource(QUrl::fromLocalFile(QStringLiteral(APP_PATH)));
    if (view.status() != QQuickView::Ready) qFatal("dashboard failed to load");
    view.show();
    QTest::qWait(300);
    auto *button = view.rootObject()->findChild<QQuickItem *>("openKartSees");
    auto *drawer = view.rootObject()->findChild<QObject *>("kartSeesDrawer");
    if (!button || !drawer) qFatal("drawer controls not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      button->mapToScene(QPointF(button->width() / 2, button->height() / 2)).toPoint());
    QTest::qWait(500);
    if (!drawer->property("opened").toBool()) qFatal("main dash button did not open drawer");
    auto *close = drawer->findChild<QQuickItem *>("kartSeesClose");
    if (!close) qFatal("drawer close button not found");
    QTest::mouseClick(&view, Qt::LeftButton, Qt::NoModifier,
                      close->mapToScene(QPointF(close->width() / 2, close->height() / 2)).toPoint());
    QTest::qWait(500);
    if (drawer->property("visible").toBool()) qFatal("drawer did not close");
    return 0;
}

#include "dashboard_drawer_test.moc"
