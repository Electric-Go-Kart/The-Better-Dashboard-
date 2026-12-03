#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QAbstractListModel>
#include <QElapsedTimer>
#include <QGuiApplication>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QQmlContext>
#include <QQmlEngine>
#include <QQuickItem>
#include <QQuickView>
#include <QThread>
#include <QUdpSocket>
#include <algorithm>
#include <cmath>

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
    lidar.setScan({QPointF(10, 8), QPointF(19, 3), QPointF(-0.5, 6)});
    QUdpSocket sender;
    sender.writeDatagram(R"({"state":"CRUISE","v":1,"v_target":2,"a_req":null,"gap":null,"nudge":0,"lane":{"valid":true,"offset":0,"heading":0,"curv":0,"width":3.5},"kart":[1.1,0.7,1.2,0.3],"pts":[[10,-8]]})",
                         QHostAddress::LocalHost, port);
    wait(250);
    if (!planner.streaming()) qFatal("planner packet not received");
    if (!hasText(view.rootObject(), "State  CRUISE")) qFatal("planner metrics were not rendered");
    const QImage screenshot = view.grabWindow();
    if (screenshot.isNull()) qFatal("page rendering failed");
    const QImage image = screenshot.scaled(view.size(), Qt::IgnoreAspectRatio, Qt::FastTransformation);
    const double kartY = view.rootObject()->property("kartY").toDouble();
    const double scale = view.rootObject()->property("pxPerM").toDouble();
    const double originalScale = std::min((image.height() - 72.0 - 20.0) / 21.0,
                                          (image.width() / 2.0 - 12.0) / 20.0);
    if (qAbs(scale - 0.7 * originalScale) > 0.001)
        qFatal("BEV scale was not reduced by 30 percent");
    if (qAbs(view.rootObject()->property("rangeM").toDouble() - 20) > 0.001
        || qAbs(view.rootObject()->property("laneProjectionM").toDouble() - 15) > 0.001)
        qFatal("unexpected display or lane reference range");
    if (kartY < (image.height() - 72) * 0.85
        || 72 + kartY + scale > image.height())
        qFatal("kart was not positioned near the bottom with its body visible: y=%g scale=%g image=%dx%d view=%dx%d",
               kartY, scale, image.width(), image.height(), view.width(), view.height());
    const int pointY = qRound(72 + kartY - 10 * scale);
    if (!hasLidarDot(image, qRound(image.width() / 2.0 + 8 * scale), pointY))
        qFatal("dashboard lidar point was not rendered while planner was live");
    if (hasLidarDot(image, qRound(image.width() / 2.0 - 8 * scale), pointY))
        qFatal("planner point replaced dashboard lidar data");
    if (!hasLidarDot(image, qRound(image.width() / 2.0 + 3 * scale),
                     qRound(72 + kartY - 19 * scale)))
        qFatal("forward lidar point beyond the lane reference was not rendered");
    if (hasLidarDot(image, qRound(image.width() / 2.0 + 6 * scale),
                    qRound(72 + kartY + 0.5 * scale)))
        qFatal("rear lidar point was rendered");
    int greenPixels = 0;
    for (int y = 80; y < image.height(); ++y)
        for (int x = 200; x < image.width() - 200; ++x) {
            const QColor c = image.pixelColor(x, y);
            if (c.green() > 190 && c.red() > 70 && c.red() < 140 && c.blue() > 80 && c.blue() < 150)
                ++greenPixels;
        }
    if (greenPixels < 20) qFatal("lane path was not rendered");

    auto *indicator = view.rootObject()->findChild<QQuickItem *>("plannerControlIndicator");
    auto *dot = view.rootObject()->findChild<QQuickItem *>("plannerSteeringLine");
    auto *metrics = view.rootObject()->findChild<QQuickItem *>("plannerMetrics");
    if (!indicator || !dot || !metrics) qFatal("planner control indicator or metrics not found");
    if (metrics->width() > 190) qFatal("planner metrics panel was not reduced");
    QJsonObject lane{{"valid", true}, {"offset", 0}, {"heading", 0}, {"curv", 0}, {"width", 3.5}};
    QJsonObject packet{{"state", "CRUISE"}, {"v", 1}, {"v_target", 2}, {"nudge", 0},
                       {"a_req", QJsonValue::Null}, {"gap", QJsonValue::Null}, {"lane", lane},
                       {"kart", QJsonArray{1.1, 0.7, 1.2, 0.3}}, {"pts", QJsonArray{}}};
    auto send = [&]() {
        const QByteArray data = QJsonDocument(packet).toJson(QJsonDocument::Compact);
        if (sender.writeDatagram(data, QHostAddress::LocalHost, port) != data.size())
            qFatal("failed to send test planner packet");
        wait(30);
    };
    const double pi = std::acos(-1.0);
    for (double steer : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
        for (double pedal : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            for (bool braking : {false, true}) {
                packet["steer"] = steer;
                packet["throttle"] = braking ? 0.0 : pedal;
                packet["brake"] = braking ? pedal : 0.0;
                send();
                if (!dot->isVisible() || indicator->property("status").toString() != "PLANNED CONTROL")
                    qFatal("valid control data was not displayed");
                const double angle = -pi / 2 + steer * 35 * pi / 180;
                const double radius = indicator->property("radius").toDouble();
                if (qAbs(dot->x() + dot->width() / 2 - (image.width() / 2.0 + radius * std::cos(angle))) > 0.01
                    || qAbs(dot->y() + dot->height() / 2 - (kartY + radius * std::sin(angle))) > 0.01)
                    qFatal("steering dot was not positioned correctly for %g", steer);
                const QColor color = indicator->property("stripColor").value<QColor>();
                const QColor base = braking ? QColor("#c1121f") : QColor("#2f8b61");
                if (qAbs(color.red() - qRound(pedal * base.red())) > 1
                    || qAbs(color.green() - qRound(pedal * base.green())) > 1
                    || qAbs(color.blue() - qRound(pedal * base.blue())) > 1)
                    qFatal("incorrect indicator colour at pedal %g", pedal);
            }
        }
    }
    packet["throttle"] = 1.0;
    packet["brake"] = 0.5;
    send();
    if (indicator->property("stripColor").value<QColor>().red() < 90
        || indicator->property("stripColor").value<QColor>().green() > 12)
        qFatal("brake did not take priority over throttle");
    const double radius = indicator->property("radius").toDouble();
    const double thickness = indicator->property("thickness").toDouble();
    if (qAbs(radius - 23.75 * scale) > 0.01 || qAbs(thickness - 2.5 * scale) > 0.01)
        qFatal("control strip does not match the ring spacing");
    if (qAbs(dot->width() - 30) > 0.01 || qAbs(dot->height() - thickness) > 0.01)
        qFatal("steering line is not 30 px wide and strip-height long");
    const QImage controls = view.grabWindow().scaled(view.size(), Qt::IgnoreAspectRatio, Qt::FastTransformation);
    const double sampleAngle = -pi / 2 + 20 * pi / 180;
    const QColor renderedStrip = controls.pixelColor(qRound(image.width() / 2.0 + radius * std::cos(sampleAngle)),
                                                      qRound(72 + kartY + radius * std::sin(sampleAngle)));
    if (renderedStrip.red() < 90 || renderedStrip.green() > 14)
        qFatal("braking colour was not painted on the strip");
    const QColor renderedDot = controls.pixelColor(qRound(dot->x() + dot->width() / 2),
                                                    qRound(72 + dot->y() + dot->height() / 2));
    if (qAbs(renderedDot.red() - 200) > 12 || qAbs(renderedDot.green() - 178) > 12 || qAbs(renderedDot.blue() - 115) > 12)
        qFatal("steering line was not painted on the strip");
    packet["brake"] = 0;
    packet["steer"] = 0;
    send();
    const QImage greenControls = view.grabWindow().scaled(view.size(), Qt::IgnoreAspectRatio, Qt::FastTransformation);
    const QColor renderedGreen = greenControls.pixelColor(qRound(image.width() / 2.0 + radius * std::cos(sampleAngle)),
                                                          qRound(72 + kartY + radius * std::sin(sampleAngle)));
    if (renderedGreen.green() < 137 || renderedGreen.red() > 49 || renderedGreen.blue() > 99)
        qFatal("throttle colour was not painted on the strip");
    const double endAngle = -pi / 2 + 35 * pi / 180;
    const QColor endCap = greenControls.pixelColor(
        qRound(image.width() / 2.0 + radius * std::cos(endAngle) - thickness * 0.25 * std::sin(endAngle)),
        qRound(72 + kartY + radius * std::sin(endAngle) + thickness * 0.25 * std::cos(endAngle)));
    if (endCap.green() < 137 || endCap.red() > 49 || endCap.blue() > 99)
        qFatal("control strip did not render a rounded end cap");
    const double borderRadius = radius + thickness / 2 - 1;
    const QColor renderedBorder = greenControls.pixelColor(
        qRound(image.width() / 2.0 + borderRadius * std::cos(sampleAngle)),
        qRound(72 + kartY + borderRadius * std::sin(sampleAngle)));
    if (qAbs(renderedBorder.red() - 200) > 12 || qAbs(renderedBorder.green() - 178) > 12 || qAbs(renderedBorder.blue() - 115) > 12)
        qFatal("gold inward strip border was not painted");
    packet["steer"] = 1.1;
    send();
    if (dot->isVisible() || indicator->property("status").toString() != "STEERING UNAVAILABLE")
        qFatal("invalid steering should not show a dot");
    packet["steer"] = 0;
    packet["brake"] = -0.1;
    send();
    if (indicator->property("status").toString() != "PEDAL DATA UNAVAILABLE"
        || indicator->property("stripColor").value<QColor>() != QColor(Qt::black))
        qFatal("invalid pedal data was not marked unavailable");
    packet["brake"] = 0;
    lane["valid"] = false;
    packet["lane"] = lane;
    send();
    if (dot->isVisible() || indicator->property("status").toString() != "STEERING UNAVAILABLE")
        qFatal("steering must be unavailable without a valid lane");
    packet.remove("throttle");
    send();
    if (indicator->property("status").toString() != "CONTROL DATA UNAVAILABLE"
        || !hasText(view.rootObject(), "CONTROL DATA UNAVAILABLE"))
        qFatal("missing controls were not marked unavailable");
    wait(1100);
    if (planner.streaming()) qFatal("planner state did not expire");
    if (dot->isVisible() || indicator->property("status").toString() != "PLANNER OFFLINE"
        || indicator->property("stripColor").value<QColor>() != QColor(Qt::black)
        || !hasText(view.rootObject(), "PLANNER OFFLINE"))
        qFatal("stale indicator was not cleared");
    if (qmlError) qFatal("QML emitted runtime errors");
    return 0;
}

#include "planner_page_test.moc"
