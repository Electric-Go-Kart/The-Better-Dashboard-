import QtQuick
import QtQuick.Controls
import "./dashboard/Theme.js" as Theme

Rectangle {
    id: root
    objectName: "latencyPanel"
    signal closeRequested()
    color: "#f211211b"
    border.color: Theme.csuGold

    function ms(value) { return Number(value).toFixed(1) + " ms" }
    function diagnosticColor(value) {
        return value >= latencyFeed.redMs ? "#ff7b7b"
             : value >= latencyFeed.yellowMs ? "#f2bf63" : "#7fdaa5"
    }
    function details(values) {
        return Object.keys(values).map(function(key) { return key + ": " + root.ms(values[key]) }).join("  ·  ")
    }

    Column {
        anchors.fill: parent
        anchors.margins: 14
        spacing: 6
        Row {
            width: parent.width
            spacing: 12
            Text {
                width: parent.width - closeButton.width - 12
                text: "Fusion latency (diagnostic)"
                color: Theme.textPrimary
                font.pixelSize: 20
                font.bold: true
            }
            Button { id: closeButton; objectName: "closeLatency"; text: "Close"; onClicked: root.closeRequested() }
        }
        Text {
            width: parent.width
            text: latencyFeed.available ? "Latest matched detection · LiDAR " + (latencyFeed.lidarUsed ? "used" : "not used")
                                        : "Waiting for matched detection and telemetry"
            color: Theme.textPrimary
            font.pixelSize: 14
        }
        Text {
            objectName: "latencyProducerText"
            text: latencyFeed.available ? "Sensor producer: " + root.ms(latencyFeed.producerMs) : "Sensor producer: unavailable"
            color: latencyFeed.available ? root.diagnosticColor(latencyFeed.producerMs) : Theme.textMuted
            font.pixelSize: 15
        }
        Text {
            text: latencyFeed.totalAvailable
                  ? "Software receipt-to-dashboard: " + root.ms(latencyFeed.totalMs) + "  ·  p95: " + root.ms(latencyFeed.p95TotalMs)
                  : "Software receipt-to-dashboard / p95: unavailable"
            color: latencyFeed.totalAvailable ? root.diagnosticColor(latencyFeed.totalMs) : Theme.textMuted
            font.pixelSize: 15
        }
        Item {
            id: totalGauge
            objectName: "latencyTotalGauge"
            readonly property bool valueAvailable: latencyFeed.totalAvailable
            readonly property real fraction: valueAvailable
                                             ? Math.min(1, (latencyFeed.totalMs / latencyFeed.redMs) / 1.5) : 0
            width: parent.width
            height: 36
            Text {
                text: "Total gauge: 0 → 1.5× red (clips)  ·  yellow " + root.ms(latencyFeed.yellowMs)
                      + " / red " + root.ms(latencyFeed.redMs)
                color: Theme.textMuted
                font.pixelSize: 11
            }
            Rectangle {
                id: gaugeTrack
                objectName: "latencyGaugeTrack"
                y: 17
                width: parent.width
                height: 17
                radius: 3
                color: "#33443b"
                border.color: "#91a59a"
                clip: true
                Rectangle {
                    objectName: "latencyGaugeFill"
                    width: parent.width * totalGauge.fraction
                    height: parent.height
                    color: totalGauge.valueAvailable ? root.diagnosticColor(latencyFeed.totalMs) : "transparent"
                }
                Rectangle {
                    x: parent.width * (latencyFeed.yellowMs / latencyFeed.redMs) / 1.5
                    width: 1
                    height: parent.height
                    color: "#f2bf63"
                }
                Rectangle {
                    x: parent.width / 1.5
                    width: 1
                    height: parent.height
                    color: "#ff7b7b"
                }
                Text {
                    objectName: "latencyGaugeLabel"
                    anchors.centerIn: parent
                    text: totalGauge.valueAvailable ? "TOTAL " + root.ms(latencyFeed.totalMs) : "TOTAL UNAVAILABLE"
                    color: totalGauge.valueAvailable ? "#102018" : Theme.textPrimary
                    font.pixelSize: 11
                    font.bold: true
                    style: Text.Outline
                    styleColor: totalGauge.valueAvailable ? "#eeeeee" : "#102018"
                }
            }
        }
        Text {
            text: latencyFeed.totalAvailable ? "Network + receive queue: " + root.ms(latencyFeed.networkMs)
                                            : "Network + receive queue: unavailable (unsynced or invalid clock delta)"
            color: Theme.textMuted
            font.pixelSize: 13
        }
        Text {
            width: parent.width
            text: "Latest input age starts at camera software receipt or fresh LiDAR scan completion; ends at Qt datagram dequeue for an applied packet. The network estimate includes receive queue/event-loop delay. p95 uses up to 100 recent synced matches. No physical capture or display timing. Colors are not a safety guarantee."
            color: Theme.textMuted
            wrapMode: Text.WordWrap
            font.pixelSize: 12
        }
        Text {
            text: "Sensor stages (overlapping bars share the same time origin)"
            color: Theme.textPrimary
            font.pixelSize: 13
        }
        ListView {
            objectName: "latencyStages"
            width: parent.width
            height: Math.max(0, parent.height - y)
            clip: true
            model: latencyFeed.available ? latencyFeed.stages : []
            delegate: Item {
                required property var modelData
                width: ListView.view.width
                height: Object.keys(modelData.details_ms).length ? 27 + detailsText.implicitHeight : 27
                Text {
                    width: Math.min(140, parent.width * 0.3)
                    y: 4
                    text: modelData.name
                    elide: Text.ElideRight
                    color: Theme.textPrimary
                    font.pixelSize: 12
                }
                Rectangle {
                    id: track
                    x: Math.min(145, parent.width * 0.3 + 5)
                    width: Math.max(0, parent.width - x - 76)
                    height: 12
                    y: 6
                    color: "#33443b"
                    Rectangle {
                        x: latencyFeed.producerMs > 0 ? parent.width * modelData.start_ms / latencyFeed.producerMs : 0
                        width: latencyFeed.producerMs > 0 ? Math.max(1, parent.width * (modelData.end_ms - modelData.start_ms) / latencyFeed.producerMs) : 0
                        height: parent.height
                        color: "#dfbc64"
                    }
                }
                Text {
                    anchors.right: parent.right
                    y: 4
                    text: root.ms(modelData.end_ms - modelData.start_ms)
                    color: Theme.textPrimary
                    font.pixelSize: 12
                }
                Text {
                    id: detailsText
                    objectName: "latencyStageDetails"
                    x: Math.min(145, parent.width * 0.3 + 5)
                    y: 24
                    width: parent.width - x
                    text: root.details(modelData.details_ms)
                    wrapMode: Text.Wrap
                    color: Theme.textMuted
                    font.pixelSize: 11
                }
            }
        }
    }
}
