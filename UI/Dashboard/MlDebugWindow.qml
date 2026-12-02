import QtQuick
import QtQuick.Controls
import "./dashboard/Theme.js" as Theme

Item {
    id: root
    width: 800
    height: 480
    visible: false

    onVisibleChanged: {
        if (visible)
            mlDebugFeed.start(piHost.text)
        else
            mlDebugFeed.stop()
    }
    Component.onDestruction: mlDebugFeed.stop()

    Rectangle {
        anchors.fill: parent
        color: Theme.surface
        MouseArea {
            anchors.fill: parent
        }
    }

    Column {
        anchors.fill: parent
        anchors.margins: 12
        spacing: 8
        Row {
            spacing: 10
            height: 38
            Text {
                text: "Pi:"
                color: Theme.textPrimary
                anchors.verticalCenter: parent.verticalCenter
            }
            TextField {
                id: piHost
                objectName: "mlDebugPiHost"
                width: 180
                text: "192.168.77.2"
                placeholderText: "Pi hostname or IPv4"
            }
            Button {
                text: "Connect"
                onClicked: mlDebugFeed.start(piHost.text)
            }
            Button {
                objectName: "closeMlDebug"
                text: "Close"
                onClicked: root.visible = false
            }
            Text {
                text: mlDebugFeed.error
                color: Theme.danger
                anchors.verticalCenter: parent.verticalCenter
            }
        }
        Row {
            width: parent.width
            height: parent.height - 46
            spacing: 12
            Column {
                width: parent.width * 0.62 - 6
                height: parent.height
                spacing: 5
                Text {
                    text: "Camera: " + (mlDebugFeed.cameraLive ? "LIVE" : "WAITING")
                          + "   YOLO: " + (mlDebugFeed.yoloLive ? "LIVE" : "WAITING")
                    color: Theme.textPrimary
                }
                Text {
                    text: "Green: drivable  Red: lane  Boxes: YOLO (latest, not synchronized)"
                    color: Theme.textMuted
                    font.pixelSize: 12
                }
                Item {
                    id: cameraArea
                    width: parent.width
                    height: parent.height - 50
                    Rectangle { anchors.fill: parent; color: "#101010" }
                    Image {
                        id: cameraImage
                        anchors.fill: parent
                        visible: mlDebugFeed.cameraLive
                        source: mlDebugFeed.cameraLive ? "image://mldebug/frame?" + mlDebugFeed.frameCount : ""
                        cache: false
                        fillMode: Image.PreserveAspectFit
                    }
                    Item {
                        visible: mlDebugFeed.cameraLive && mlDebugFeed.yoloLive
                        width: cameraImage.paintedWidth
                        height: cameraImage.paintedHeight
                        anchors.centerIn: parent
                        clip: true
                        Repeater {
                            model: mlDebugFeed.boxes
                            delegate: Rectangle {
                                objectName: "yoloDebugBox"
                                required property var modelData
                                x: modelData.u0 * parent.width / Math.max(1, mlDebugFeed.boxWidth)
                                y: modelData.v0 * parent.height / Math.max(1, mlDebugFeed.boxHeight)
                                width: Math.max(0, (modelData.u1 - modelData.u0) * parent.width / Math.max(1, mlDebugFeed.boxWidth))
                                height: Math.max(0, (modelData.v1 - modelData.v0) * parent.height / Math.max(1, mlDebugFeed.boxHeight))
                                color: "transparent"
                                border.color: "#ffcf33"
                                border.width: 2
                                Text {
                                    text: modelData.cls + " " + Math.round(modelData.conf * 100) + "%"
                                    color: "#ffcf33"
                                    font.pixelSize: 12
                                    style: Text.Outline
                                    styleColor: "black"
                                }
                            }
                        }
                    }
                    Text {
                        anchors.centerIn: parent
                        visible: !mlDebugFeed.cameraLive
                        text: "Waiting for segmentation camera stream"
                        color: Theme.textMuted
                    }
                }
            }
            Column {
                width: parent.width * 0.38 - 6
                height: parent.height
                spacing: 5
                Text {
                    text: "Lidar: " + (lidarFeed.streaming ? "LIVE" : "WAITING")
                    color: Theme.textPrimary
                }
                Text {
                    text: "Incoming scan; forward is up, 20 m range"
                    color: Theme.textMuted
                    font.pixelSize: 12
                }
                Canvas {
                    id: lidarCanvas
                    objectName: "mlDebugLidarCanvas"
                    width: parent.width
                    height: parent.height - 50
                    onPaint: {
                        const ctx = getContext("2d")
                        ctx.reset()
                        ctx.fillStyle = "#101b17"
                        ctx.fillRect(0, 0, width, height)
                        const scale = Math.min(width / 40, height / 40)
                        const cx = width / 2, cy = height / 2
                        ctx.strokeStyle = "#537064"
                        ctx.beginPath()
                        ctx.arc(cx, cy, 20 * scale, 0, 2 * Math.PI)
                        ctx.stroke()
                        ctx.fillStyle = "#ffffff"
                        ctx.fillRect(cx - 3, cy - 3, 6, 6)
                        if (lidarFeed.streaming) {
                            ctx.fillStyle = "#5ee1a0"
                            const pts = lidarFeed.rawPoints
                            for (let i = 0; i < pts.length; ++i) {
                                const px = cx + pts[i].y * scale
                                const py = cy - pts[i].x * scale
                                if (isFinite(px) && isFinite(py) && px >= 0 && px < width && py >= 0 && py < height)
                                    ctx.fillRect(px - 1, py - 1, 3, 3)
                            }
                        }
                    }
                    onWidthChanged: requestPaint()
                    onHeightChanged: requestPaint()
                    Connections {
                        target: lidarFeed
                        function onRawPointsChanged() { lidarCanvas.requestPaint() }
                        function onStreamingChanged() { lidarCanvas.requestPaint() }
                    }
                }
            }
        }
    }
}
