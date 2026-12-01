#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QAbstractListModel>
#include <QElapsedTimer>
#include <QGuiApplication>
#include <QImage>
#include <QQmlContext>
#include <QQmlEngine>
#include <QQuickItem>
#include <QQuickView>
#include <QThread>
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

static void wait(int ms)
{
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < ms) {
        QCoreApplication::processEvents();
        QThread::msleep(5);
    }
}

static bool hasText(QQuickItem *item, const QString &text)
{
    if (item->property("text").toString() == text)
        return true;
    for (QQuickItem *child : item->childItems())
        if (hasText(child, text))
            return true;
    return false;
}

static bool hasLidarDot(const QImage &image, int x, int y)
{
    for (int dy = -3; dy <= 3; ++dy)
        for (int dx = -3; dx <= 3; ++dx)
            if (image.pixelColor(x + dx, y + dy) == QColor("#4d6f62"))
                return true;
    return false;
}

int main(int argc, char **argv)
{
    QGuiApplication app(argc, argv);
    QUdpSocket reservation;
    if (!reservation.bind(QHostAddress::LocalHost, quint16(0))) qFatal("port reservation failed");
    const quint16 port = reservation.localPort();
    reservation.close();
    PlannerFeed planner;
    if (!planner.listen(port)) qFatal("planner bind failed");
    LidarFeed lidar;
    EmptyDetections detections;
    QQuickView view;
    bool qmlError = false;
    QObject::connect(view.engine(), &QQmlEngine::warnings, [&qmlError](const QList<QQmlError> &errors) {
        for (const QQmlError &error : errors) {
            qWarning() << error;
            qmlError = true;
        }
    });
    view.rootContext()->setContextProperty("plannerFeed", &planner);
    view.rootContext()->setContextProperty("lidarFeed", &lidar);
    view.rootContext()->setContextProperty("detectionModel", &detections);
    view.rootContext()->setContextProperty("dashboardController", QVariantMap{{"unitsSystem", "Metric"}});
    view.setSource(QUrl::fromLocalFile(QStringLiteral(PAGE_PATH)));
    if (view.status() != QQuickView::Ready) qFatal("page failed to load");
    view.show();
    lidar.setScan({QPointF(10, 8)});
    QUdpSocket sender;
    sender.writeDatagram(R"({"state":"CRUISE","v":1,"v_target":2,"a_req":null,"gap":null,"nudge":0,"lane":{"valid":true,"offset":0,"heading":0,"curv":0,"width":3.5},"kart":[1.1,0.7,1.2,0.3],"pts":[[10,-8]]})",
                         QHostAddress::LocalHost, port);
    wait(250);
    if (!planner.streaming()) qFatal("planner packet not received");
    if (!hasText(view.rootObject(), "State  CRUISE")) qFatal("planner metrics were not rendered");
    const QImage image = view.grabWindow();
    if (image.isNull()) qFatal("page rendering failed");
    const double kartY = (image.height() - 72) * 0.62;
    const double scale = (kartY - 12) / 20;
    const int pointY = qRound(72 + kartY - 10 * scale);
    if (!hasLidarDot(image, qRound(image.width() / 2.0 + 8 * scale), pointY))
        qFatal("dashboard lidar point was not rendered while planner was live");
    if (hasLidarDot(image, qRound(image.width() / 2.0 - 8 * scale), pointY))
        qFatal("planner point replaced dashboard lidar data");
    int greenPixels = 0;
    for (int y = 80; y < image.height(); ++y)
        for (int x = 200; x < image.width() - 200; ++x) {
            const QColor c = image.pixelColor(x, y);
            if (c.green() > 190 && c.red() > 70 && c.red() < 140 && c.blue() > 80 && c.blue() < 150)
                ++greenPixels;
        }
    if (greenPixels < 20) qFatal("lane path was not rendered");
    wait(1100);
    if (planner.streaming()) qFatal("planner state did not expire");
    if (qmlError) qFatal("QML emitted runtime errors");
    return 0;
}

#include "planner_page_test.moc"
