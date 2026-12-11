#include "Backend/lidarfeed.h"
#include "Backend/plannerfeed.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QHostAddress>
#include <QJsonDocument>
#include <QJsonObject>
#include <QThread>
#include <QUdpSocket>
#include <cstdlib>

namespace {
void require(bool condition, const char *message)
{
    if (!condition)
        qFatal("%s", message);
}

void wait(int ms)
{
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
        QThread::msleep(5);
    }
}

quint16 freePort()
{
    QUdpSocket socket;
    require(socket.bind(QHostAddress::LocalHost, quint16(0)), "port reservation failed");
    return socket.localPort();
}
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    const quint16 lidarPort = freePort();
    LidarFeed lidar;
    require(lidar.listen(lidarPort), "lidar bind failed");
    QList<QPointF> denseScan;
    for (int i = 0; i < 30; ++i)
        denseScan.append(QPointF(1.0 + i * 0.01, 0));
    lidar.setScan(denseScan);
    require(lidar.rawPoints() == denseScan && lidar.points().size() == 16,
            "raw scan should retain points removed by sector limiting");
    lidar.setScan({QPointF(1, 0)});
    require(lidar.rawPoints() == QList<QPointF>{QPointF(1, 0)},
            "raw scan should be replaced on each update");
    wait(100);
    lidar.setScan({QPointF(0, 2)});
    require(lidar.points().size() == 2, "unrefreshed sectors were not retained");
    lidar.setScan({QPointF(3, 0)});
    require(lidar.points().size() == 2 && !lidar.points().contains(QPointF(1, 0))
                && lidar.points().contains(QPointF(3, 0)), "sector was not replaced on refresh");
    wait(300);
    require(lidar.points().size() == 2, "points expired during a normal rotation");
    lidar.setScan({QPointF(4, 0)});
    wait(250);
    require(lidar.points().size() == 1 && lidar.points().first() == QPointF(4, 0),
            "unrefreshed sector did not expire independently");
    wait(350);
    require(lidar.points().isEmpty(), "old returns were not cleared");
    require(lidar.rawPoints().isEmpty(), "old raw scan was not cleared");

    QUdpSocket sender;
    sender.writeDatagram(QByteArray("abc"), QHostAddress::LocalHost, lidarPort);
    wait(30);
    require(lidar.points().isEmpty(), "malformed lidar packet accepted");

    const quint16 plannerPort = freePort();
    PlannerFeed planner;
    require(planner.listen(plannerPort), "planner bind failed");
    const QByteArray packet = R"({"state":"CRUISE","v":1,"v_target":2,"a_req":null,"gap":null,"nudge":0,"lane":{"valid":true,"offset":0.2,"heading":0.1,"curv":0,"width":3.5},"kart":[1.1,0.7,1.2,0.3],"pts":[[4,1],[5,2]]})";
    sender.writeDatagram(packet, QHostAddress::LocalHost, plannerPort);
    wait(30);
    require(planner.streaming() && planner.points().size() == 2, "planner packet not received");
    sender.writeDatagram(QByteArray("{\"state\":\"bad\"}"), QHostAddress::LocalHost, plannerPort);
    wait(30);
    require(planner.state().value("state").toString() == "CRUISE", "invalid packet replaced state");
    wait(1150);
    require(!planner.streaming() && planner.points().isEmpty() && planner.state().isEmpty(),
            "stale planner data was not cleared");
    return 0;
}
