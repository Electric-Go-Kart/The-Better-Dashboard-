#include "Backend/detectionfeed.h"
#include "Backend/detectionmodel.h"
#include "Backend/latencyfeed.h"

#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSignalSpy>
#include <QTest>
#include <QUdpSocket>

class LatencyFeedTest : public QObject
{
    Q_OBJECT
    QUdpSocket sender;

    static quint16 freePort()
    {
        QUdpSocket socket;
        if (!socket.bind(QHostAddress::LocalHost, quint16(0))) qFatal("port reservation failed");
        return socket.localPort();
    }
    void send(quint16 port, const QJsonObject &object)
    {
        const QByteArray data = QJsonDocument(object).toJson(QJsonDocument::Compact);
        QCOMPARE(sender.writeDatagram(data, QHostAddress::LocalHost, port), qint64(data.size()));
        QTest::qWait(30);
    }
    static QJsonObject telemetry(int seq, qint64 sent, QString session = "run")
    {
        return {{"version", 1}, {"session", session}, {"seq", seq}, {"producer_ms", 40},
                {"sent_unix_ms", double(sent)}, {"lidar_used", true},
                {"stages", QJsonArray{QJsonObject{{"name", "seg"}, {"start_ms", 5}, {"end_ms", 20}},
                                      QJsonObject{{"name", "lidar"}, {"start_ms", 0}, {"end_ms", 25}}}}};
    }
    static QJsonObject detection(int seq, QString session = "run")
    {
        return {{"objects", QJsonArray{}},
                {"latency_id", QJsonObject{{"session", session}, {"seq", seq}}}};
    }
private slots:
    void actualPacketsAndOrders()
    {
        const auto detectionPort = freePort();
        const auto latencyPort = freePort();
        DetectionModel model;
        DetectionFeed detections(&model);
        LatencyFeed feed;
        QVERIFY(detections.listen(detectionPort));
        QVERIFY(feed.listen(latencyPort));
        connect(&detections, &DetectionFeed::detectionApplied, &feed, &LatencyFeed::detectionApplied);
        QSignalSpy spy(&detections, &DetectionFeed::detectionApplied);

        auto sent = QDateTime::currentMSecsSinceEpoch() - 50;
        send(latencyPort, telemetry(1, sent));
        QVERIFY(!feed.available());
        send(detectionPort, detection(1));
        QCOMPARE(spy.size(), 1);
        QCOMPARE(spy.at(0).at(0).toString(), QString("run"));
        QVERIFY(feed.available());
        QCOMPARE(feed.producerMs(), 40.0);
        QCOMPARE(feed.p95ProducerMs(), 40.0);
        QCOMPARE(feed.stages().size(), 2);
        QVERIFY(feed.lidarUsed());

        send(detectionPort, detection(2));
        auto secondPacket = telemetry(2, QDateTime::currentMSecsSinceEpoch() + 86400000);
        secondPacket["producer_ms"] = 80;
        send(latencyPort, secondPacket);
        QCOMPARE(feed.producerMs(), 80.0);
        QCOMPARE(feed.p95ProducerMs(), 80.0);
        const double latest = feed.producerMs();
        send(latencyPort, telemetry(2, 0));
        send(detectionPort, detection(2));
        QCOMPARE(feed.producerMs(), latest);

        model.setDetections({Detection{}});
        QCOMPARE(model.rowCount(), 1);
        send(detectionPort, QJsonObject{{"latency_id", QJsonObject{{"session", "run"}, {"seq", 3}}}});
        QCOMPARE(model.rowCount(), 0);
        QCOMPARE(spy.size(), 3); // no timing signal without an objects array
        model.setDetections({Detection{}});
        send(detectionPort, QJsonObject{{"objects", "invalid"},
                                        {"latency_id", QJsonObject{{"session", "run"}, {"seq", 3}}}});
        QCOMPARE(model.rowCount(), 0);
        QCOMPARE(spy.size(), 3);
        send(detectionPort, detection(3, "other"));
        send(latencyPort, telemetry(3, sent, "run"));
        QCOMPARE(feed.producerMs(), latest);
        send(detectionPort, detection(3, "run"));
        QCOMPARE(feed.producerMs(), 40.0);

        feed.detectionApplied("run", 4);
        feed.detectionApplied("run", 5);
        send(latencyPort, telemetry(5, 1000));
        QCOMPARE(feed.producerMs(), 40.0);
        auto late = telemetry(4, 1000);
        late["producer_ms"] = 900;
        send(latencyPort, late);
        QCOMPARE(feed.producerMs(), 40.0);
        QCOMPARE(feed.p95ProducerMs(), 80.0);

        const int before = spy.size();
        const QByteArray first = QJsonDocument(detection(8)).toJson(QJsonDocument::Compact);
        const QByteArray second = QJsonDocument(detection(9)).toJson(QJsonDocument::Compact);
        sender.writeDatagram(first, QHostAddress::LocalHost, detectionPort);
        sender.writeDatagram(second, QHostAddress::LocalHost, detectionPort);
        QTest::qWait(30);
        QCOMPARE(spy.size(), before + 1);
        QCOMPARE(spy.last().at(1).toLongLong(), 9);
    }

    void invalidPackets()
    {
        const auto port = freePort();
        LatencyFeed feed(-1, 0);
        QCOMPARE(feed.yellowMs(), 100.0);
        QCOMPARE(feed.redMs(), 200.0);
        QVERIFY(feed.listen(port));
        auto packet = telemetry(1, QDateTime::currentMSecsSinceEpoch());
        packet["producer_ms"] = -1;
        send(port, packet);
        feed.detectionApplied("run", 1);
        QVERIFY(!feed.available());
        packet = telemetry(1, QDateTime::currentMSecsSinceEpoch());
        packet["stages"] = QJsonArray{QJsonObject{{"name", "bad"}, {"start_ms", 10}, {"end_ms", 9}}};
        send(port, packet);
        QVERIFY(!feed.available());
        packet = telemetry(1, QDateTime::currentMSecsSinceEpoch());
        packet["seq"] = 1.5;
        send(port, packet);
        QVERIFY(!feed.available());
        packet = telemetry(1, QDateTime::currentMSecsSinceEpoch());
        auto stages = packet["stages"].toArray();
        auto stage = stages[0].toObject();
        stage["details_ms"] = QJsonObject{{"preprocess", -1}};
        stages[0] = stage;
        packet["stages"] = stages;
        send(port, packet);
        QVERIFY(!feed.available());
        stage["details_ms"] = QJsonObject{{"preprocess", 2}, {"ncnn_extract", 8}};
        stages[0] = stage;
        packet["stages"] = stages;
        send(port, packet);
        QVERIFY(feed.available());
        QCOMPARE(feed.producerMs(), 40.0);
        QCOMPARE(feed.p95ProducerMs(), 40.0);
        QCOMPARE(feed.stages().first().toMap().value("details_ms").toMap().value("preprocess").toDouble(), 2.0);
    }

    void sensorPercentile()
    {
        const auto port = freePort();
        LatencyFeed feed;
        QVERIFY(feed.listen(port));
        for (int seq = 1; seq <= 20; ++seq) {
            feed.detectionApplied("run", seq);
            auto packet = telemetry(seq, QDateTime::currentMSecsSinceEpoch() + 86400000);
            packet["producer_ms"] = 29 + seq;
            send(port, packet);
        }
        QCOMPARE(feed.producerMs(), 49.0);
        QCOMPARE(feed.p95ProducerMs(), 48.0);
    }

    void stale()
    {
        const auto port = freePort();
        LatencyFeed feed;
        QVERIFY(feed.listen(port));
        send(port, telemetry(1, 1000));
        QTest::qWait(2100);
        feed.detectionApplied("run", 1);
        QVERIFY(!feed.available());
        feed.detectionApplied("run", 3);
        QTest::qWait(2100);
        send(port, telemetry(3, 1000));
        QVERIFY(!feed.available());
        send(port, telemetry(2, 1000));
        feed.detectionApplied("run", 2);
        QVERIFY(feed.available());
        QTest::qWait(2300);
        QVERIFY(!feed.available());
        QCOMPARE(feed.p95ProducerMs(), 0.0);
        QVERIFY(feed.stages().isEmpty());
    }
};

QTEST_GUILESS_MAIN(LatencyFeedTest)
#include "latency_feed_test.moc"
