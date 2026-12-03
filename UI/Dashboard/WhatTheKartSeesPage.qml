import QtQuick
import QtQuick.Controls
import "./dashboard/Theme.js" as Theme
import "./dashboard/KartGeometry.js" as Geo

Item {
    id: root
    objectName: "kartSeesPage"
    width: 800
    height: 480

    readonly property real rangeM: Geo.rangeM
    readonly property real laneProjectionM: Geo.laneProjectionM
    readonly property real dangerM: Geo.dangerM
    readonly property real cautionM: Geo.cautionM
    readonly property real fovDeg: Geo.cameraFovDeg
    readonly property bool imperial: dashboardController.unitsSystem === "Imperial"

    function fmt(metres, approximate) {
        return Geo.formatDistance(metres, imperial, approximate)
    }

    // Keep the rear of the kart visible while giving the forward scan the most space.
    readonly property real kartX: bev.width / 2
    readonly property real kartY: bev.height - 8 - Geo.kartRearM() * pxPerM
    readonly property real pxPerM: 0.7 * Math.max(0, Math.min(
        (bev.height - 20) / (rangeM + Geo.kartRearM()),
        (bev.width / 2 - 12) / rangeM))

    function goBack() {
        const stack = StackView.view
        if (stack && stack.depth > 1) {
            stack.pop()
        }
    }

    function zoneColor(distance) {
        if (distance < dangerM) return Theme.danger
        if (distance < cautionM) return Theme.warning
        return Theme.success
    }

    Rectangle {
        anchors.fill: parent
        color: Theme.surface
    }

    Rectangle {
        id: banner
        x: 0
        y: 0
        width: parent.width
        height: 72
        color: Theme.surfaceRaised
        border.width: 2
        border.color: Theme.csuGold

        Text {
            anchors.left: parent.left
            anchors.leftMargin: 24
            anchors.verticalCenter: parent.verticalCenter
            text: "What The Kart Sees"
            color: Theme.textPrimary
            font.pixelSize: 34
            font.bold: true
        }

        Rectangle {
            id: closestBadge
            anchors.right: backButton.left
            anchors.rightMargin: 16
            anchors.verticalCenter: parent.verticalCenter
            width: 170
            height: 46
            radius: 10
            color: "#0f1c18"
            border.width: 2
            border.color: detectionModel.closestDistance >= 0 ? root.zoneColor(detectionModel.closestDistance) : Theme.csuGold

            Text {
                anchors.centerIn: parent
                text: detectionModel.closestDistance >= 0
                      ? "Closest " + root.fmt(detectionModel.closestDistance, false)
                      : "Clear"
                color: Theme.textPrimary
                font.pixelSize: 20
                font.bold: true
            }
        }

        Button {
            id: backButton
            objectName: "kartSeesClose"
            anchors.right: parent.right
            anchors.rightMargin: 24
            anchors.verticalCenter: parent.verticalCenter
            width: 136
            height: 46
            text: "Back"
            onClicked: root.goBack()

            background: Rectangle {
                radius: 10
                color: backButton.down ? Theme.csuGreenBright : Theme.csuGreen
                border.width: 2
                border.color: Theme.csuGold
            }

            contentItem: Text {
                text: backButton.text
                color: Theme.textPrimary
                font.pixelSize: 20
                font.bold: true
                horizontalAlignment: Text.AlignHCenter
                verticalAlignment: Text.AlignVCenter
            }
        }
    }

    Item {
        id: bev
        x: 0
        y: banner.height
        width: parent.width
        height: parent.height - banner.height
        clip: true

        Button {
            objectName: "openLatency"
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            anchors.margins: 12
            z: 10
            text: "Latency"
            onClicked: latencyLoader.active = true
        }

        Loader {
            id: latencyLoader
            anchors.fill: parent
            z: 20
            active: false
            source: "LatencyPanel.qml"
            onLoaded: item.closeRequested.connect(function() { latencyLoader.active = false })
        }

        // Static backdrop: camera field of view, range rings, zone colours.
        Canvas {
            anchors.fill: parent
            onPaint: {
                const ctx = getContext("2d")
                ctx.reset()
                const cx = root.kartX
                const cy = root.kartY
                const s = root.pxPerM

                ctx.fillStyle = "#12221d"
                ctx.beginPath()
                ctx.moveTo(cx, cy)
                const half = root.fovDeg / 2 * Math.PI / 180
                ctx.arc(cx, cy, root.rangeM * s, -Math.PI / 2 - half, -Math.PI / 2 + half)
                ctx.closePath()
                ctx.fill()

                const rings = [root.dangerM, root.cautionM, root.laneProjectionM, root.rangeM]
                const colors = ["#ff7b7b", "#f2bf63", "#82a9a0", "#3b524a"]
                ctx.lineWidth = 1
                for (let i = 0; i < rings.length; ++i) {
                    ctx.strokeStyle = colors[i]
                    ctx.globalAlpha = i < 2 ? 0.55 : 1.0
                    ctx.beginPath()
                    ctx.arc(cx, cy, rings[i] * s, Math.PI, 2 * Math.PI)
                    ctx.stroke()
                }
                ctx.globalAlpha = 1.0

                ctx.strokeStyle = "#5f7f72"
                ctx.lineWidth = 1.5
                const reach = root.rangeM * s
                ctx.beginPath()
                ctx.moveTo(cx + Math.sin(half) * reach, cy - Math.cos(half) * reach)
                ctx.lineTo(cx, cy)
                ctx.lineTo(cx - Math.sin(half) * reach, cy - Math.cos(half) * reach)
                ctx.stroke()

                ctx.fillStyle = "#87a396"
                ctx.font = "12px sans-serif"
                ctx.fillText(root.fmt(root.dangerM, false), cx + 4, cy - root.dangerM * s - 3)
                ctx.fillText(root.fmt(root.cautionM, false), cx + 4, cy - root.cautionM * s - 3)
                ctx.fillText(root.fmt(root.laneProjectionM, false) + " lane reference",
                             cx + 4, cy - root.laneProjectionM * s - 3)
                ctx.fillText(root.fmt(root.rangeM, false), cx + 4, cy - root.rangeM * s - 3)
                ctx.font = "bold 13px sans-serif"
                ctx.fillText("CAM", cx - 14, cy - reach + 14)
            }

            Connections {
                target: root
                function onImperialChanged() { requestPaint() }
            }
        }

        // The planner's estimated path, swept corridor and lane edges.
        Canvas {
            id: pathCanvas
            anchors.fill: parent

            Connections {
                target: plannerFeed
                function onChanged() { pathCanvas.requestPaint() }
            }

            onPaint: {
                const ctx = getContext("2d")
                ctx.reset()
                if (!plannerFeed.streaming) return
                const data = plannerFeed.state
                const lane = data.lane
                if (!lane || !lane.valid) return
                const half = data.kart[0] / 2 + data.kart[3]
                const curvature = lane.curv || 0
                const left = []
                const right = []
                const center = []
                const edgeLeft = []
                const edgeRight = []
                for (let i = 0; i < 60; ++i) {
                    const x = root.rangeM * i / 59
                    const y = (lane.offset + Math.tan(lane.heading) * x + 0.5 * curvature * x * x)
                              * Math.min(x / 6, 1)
                    const py = root.kartY - x * root.pxPerM
                    function point(yOffset) {
                        return [root.kartX + (y + yOffset) * root.pxPerM, py]
                    }
                    left.push(point(-half))
                    right.push(point(half))
                    center.push(point(0))
                    if (lane.width > 0) {
                        edgeLeft.push(point(-lane.width / 2))
                        edgeRight.push(point(lane.width / 2))
                    }
                }
                function line(points) {
                    if (!points.length) return
                    ctx.beginPath()
                    ctx.moveTo(points[0][0], points[0][1])
                    for (let i = 1; i < points.length; ++i)
                        ctx.lineTo(points[i][0], points[i][1])
                    ctx.stroke()
                }
                ctx.beginPath()
                ctx.moveTo(left[0][0], left[0][1])
                for (let i = 1; i < left.length; ++i) ctx.lineTo(left[i][0], left[i][1])
                for (let i = right.length - 1; i >= 0; --i) ctx.lineTo(right[i][0], right[i][1])
                ctx.closePath()
                ctx.fillStyle = "rgba(102, 144, 90, 0.3)"
                ctx.fill()
                ctx.lineWidth = 2
                ctx.strokeStyle = "#69df7a"
                line(center)
                ctx.strokeStyle = "#c8d4cd"
                ctx.lineWidth = 1
                line(edgeLeft)
                line(edgeRight)
            }
        }

        // Dim raw lidar returns behind the icons.
        Canvas {
            id: lidarCanvas
            anchors.fill: parent

            Connections {
                target: lidarFeed
                function onPointsChanged() { lidarCanvas.requestPaint() }
            }
            onPaint: {
                const ctx = getContext("2d")
                ctx.reset()
                ctx.fillStyle = "#4d6f62"
                const pts = lidarFeed.points
                const s = root.pxPerM
                for (let i = 0; i < pts.length; ++i) {
                    if (pts[i].x >= 0)
                        ctx.fillRect(root.kartX + pts[i].y * s - 1, root.kartY - pts[i].x * s - 1, 2, 2)
                }
            }
        }

        Item {
            id: controlIndicator
            objectName: "plannerControlIndicator"
            anchors.fill: parent
            z: 1

            readonly property var state: plannerFeed.state
            readonly property bool steeringAvailable: plannerFeed.streaming && !!state.lane
                && state.lane.valid === true && typeof state.steer === "number"
                && isFinite(state.steer) && state.steer >= -1 && state.steer <= 1
            readonly property bool pedalsAvailable: plannerFeed.streaming
                && typeof state.throttle === "number" && isFinite(state.throttle)
                && state.throttle >= 0 && state.throttle <= 1
                && typeof state.brake === "number" && isFinite(state.brake)
                && state.brake >= 0 && state.brake <= 1
            readonly property real gapM: (root.rangeM - root.laneProjectionM) / 2
            readonly property real radius: (root.rangeM + 1.5 * gapM) * root.pxPerM
            readonly property real thickness: gapM * root.pxPerM
            readonly property real dotAngle: -Math.PI / 2
                + (steeringAvailable ? state.steer : 0) * 35 * Math.PI / 180
            readonly property color throttleColor: Theme.csuGreenBright
            readonly property color brakeColor: "#c1121f"
            readonly property color stripColor: {
                if (!pedalsAvailable) return "#000000"
                const color = state.brake > 0 ? brakeColor : throttleColor
                const level = state.brake > 0 ? state.brake : state.throttle
                return Qt.rgba(color.r * level, color.g * level, color.b * level, 1)
            }
            readonly property string status: !plannerFeed.streaming ? "PLANNER OFFLINE"
                : !steeringAvailable && !pedalsAvailable ? "CONTROL DATA UNAVAILABLE"
                : !steeringAvailable ? "STEERING UNAVAILABLE"
                : !pedalsAvailable ? "PEDAL DATA UNAVAILABLE" : "PLANNED CONTROL"

            Canvas {
                id: controlArc
                anchors.fill: parent
                onPaint: {
                    const ctx = getContext("2d")
                    ctx.reset()
                    if (controlIndicator.thickness <= 0) return
                    ctx.beginPath()
                    ctx.arc(root.kartX, root.kartY, controlIndicator.radius,
                            -Math.PI / 2 - 35 * Math.PI / 180,
                            -Math.PI / 2 + 35 * Math.PI / 180)
                    ctx.strokeStyle = Theme.csuGold
                    ctx.lineWidth = controlIndicator.thickness
                    ctx.lineCap = "round"
                    ctx.stroke()
                    if (controlIndicator.thickness > 4) {
                        ctx.strokeStyle = controlIndicator.stripColor
                        ctx.lineWidth = controlIndicator.thickness - 4
                        ctx.stroke()
                    }
                    if (controlIndicator.steeringAvailable) {
                        // source-atop clips the gold line to the strip, including its rounded ends
                        const half = 15 / controlIndicator.radius
                        ctx.globalCompositeOperation = "source-atop"
                        ctx.beginPath()
                        ctx.arc(root.kartX, root.kartY, controlIndicator.radius,
                                controlIndicator.dotAngle - half, controlIndicator.dotAngle + half)
                        ctx.strokeStyle = Theme.csuGold
                        ctx.lineWidth = controlIndicator.thickness + 4
                        ctx.lineCap = "butt"
                        ctx.stroke()
                    }
                }
                Connections {
                    target: controlIndicator
                    function onStripColorChanged() { controlArc.requestPaint() }
                    function onDotAngleChanged() { controlArc.requestPaint() }
                    function onSteeringAvailableChanged() { controlArc.requestPaint() }
                }
            }

            Rectangle {
                objectName: "plannerSteeringLine"
                visible: controlIndicator.steeringAvailable
                width: 30
                height: controlIndicator.thickness
                color: "transparent"
                x: root.kartX + controlIndicator.radius * Math.cos(controlIndicator.dotAngle) - width / 2
                y: root.kartY + controlIndicator.radius * Math.sin(controlIndicator.dotAngle) - height / 2
                rotation: (controlIndicator.dotAngle + Math.PI / 2) * 180 / Math.PI

            }
        }

        // The kart body, sized from KartGeometry.js; the lidar origin is (kartX, kartY).
        Rectangle {
            x: root.kartX - Geo.kartWidthM / 2 * root.pxPerM
            y: root.kartY - Geo.kartFrontM() * root.pxPerM
            width: Geo.kartWidthM * root.pxPerM
            height: Geo.kartLengthM * root.pxPerM
            radius: 4
            color: Theme.csuGold
            opacity: 0.9
        }

        Repeater {
            model: detectionModel

            delegate: Item {
                id: marker
                required property int objectId
                required property string objectClass
                required property real posX
                required property real posY
                required property real distance
                required property string source
                required property real velX
                required property real velY

                readonly property bool unknown: objectClass === "unknown"
                readonly property color tint: unknown ? "#cfd8d4" : root.zoneColor(distance)

                x: root.kartX + posY * root.pxPerM - 14
                y: root.kartY - posX * root.pxPerM - 14
                width: 28
                height: 28
                visible: distance <= root.rangeM

                Behavior on x { NumberAnimation { duration: 40 } }
                Behavior on y { NumberAnimation { duration: 40 } }

                readonly property real speed: Math.hypot(velX, velY)
                readonly property bool seenByCamera: source === "fused" || source === "camera"

                // Motion arrow: points the way the object is moving, longer when faster.
                Item {
                    anchors.centerIn: parent
                    width: 1
                    height: 1
                    visible: marker.speed > 0.3
                    rotation: Math.atan2(marker.velY, marker.velX) * 180 / Math.PI

                    Rectangle {
                        readonly property real len: 6 + Math.min(marker.speed, 8) * 3
                        x: -1.5
                        y: -(16 + len)
                        width: 3
                        height: len
                        color: marker.tint
                    }
                    Rectangle {
                        x: -5
                        y: -(16 + 6 + Math.min(marker.speed, 8) * 3) - 4
                        width: 10
                        height: 10
                        rotation: 45
                        color: marker.tint
                    }
                }

                // Pulse when close
                Rectangle {
                    anchors.centerIn: parent
                    width: 28
                    height: 28
                    radius: 14
                    color: "transparent"
                    border.width: 2
                    border.color: Theme.danger
                    visible: marker.distance < root.dangerM
                    SequentialAnimation on scale {
                        running: marker.distance < root.dangerM
                        loops: Animation.Infinite
                        NumberAnimation { from: 1.0; to: 1.8; duration: 700 }
                    }
                    SequentialAnimation on opacity {
                        running: marker.distance < root.dangerM
                        loops: Animation.Infinite
                        NumberAnimation { from: 0.9; to: 0.0; duration: 700 }
                    }
                }

                DetectionIcon {
                    anchors.fill: parent
                    objectClass: marker.objectClass
                    tint: marker.tint
                }

                // Camera badge: classified by the camera, not lidar-only.
                Rectangle {
                    visible: marker.seenByCamera
                    x: parent.width - 8
                    y: -4
                    width: 12
                    height: 9
                    radius: 2
                    color: Theme.csuGold
                    border.width: 1
                    border.color: "#0f1c18"
                    Rectangle {
                        anchors.centerIn: parent
                        width: 4
                        height: 4
                        radius: 2
                        color: "#0f1c18"
                    }
                }

                Text {
                    anchors.horizontalCenter: parent.horizontalCenter
                    anchors.top: parent.bottom
                    anchors.topMargin: 1
                    text: root.fmt(marker.distance, marker.source === "camera")
                    color: Theme.textPrimary
                    font.pixelSize: 12
                    font.bold: true
                    style: Text.Outline
                    styleColor: "#0f1c18"
                }
            }
        }

        Text {
            anchors.left: parent.left
            anchors.leftMargin: 14
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 10
            visible: !lidarFeed.streaming && !detectionModel.demo
            text: "No sensor data"
            color: Theme.textMuted
            font.pixelSize: 18
        }

        Rectangle {
            id: plannerPanel
            objectName: "plannerMetrics"
            property bool expanded: false
            anchors.left: parent.left
            anchors.leftMargin: 12
            anchors.top: parent.top
            anchors.topMargin: 12
            width: 190
            height: metrics.implicitHeight + 16
            radius: 8
            color: Theme.panelDark
            border.color: Theme.csuGold

            Column {
                id: metrics
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.margins: 8
                anchors.verticalCenter: parent.verticalCenter
                spacing: 1
                Row {
                    spacing: 5
                    Text {
                        text: plannerPanel.expanded ? "▾" : "▸"
                        color: Theme.csuGold
                        font.pixelSize: 12
                    }
                    Text {
                        text: plannerFeed.streaming ? "PLANNER LIVE" : "PLANNER OFFLINE"
                        color: plannerFeed.streaming ? Theme.success : Theme.textMuted
                        font.pixelSize: 12
                        font.bold: true
                    }
                }
                Text {
                    visible: plannerFeed.streaming && controlIndicator.status !== "PLANNED CONTROL"
                    text: visible ? controlIndicator.status : ""
                    color: Theme.textMuted
                    font.pixelSize: 11
                }
                Repeater {
                    model: {
                        const state = plannerFeed.state
                        if (!plannerFeed.streaming || typeof state.nudge !== "number")
                            return ["Lane estimate unavailable"]
                        return [
                            "State  " + state.state,
                            "Speed  " + Number(state.v).toFixed(1) + " / "
                                      + Number(state.v_target).toFixed(1) + " m/s",
                            "Decel  " + (state.a_req == null ? "-" : Number(state.a_req).toFixed(1) + " m/s²"),
                            "Gap  " + (state.gap == null ? "-" : root.fmt(state.gap, false)),
                            "Nudge  " + root.fmt(state.nudge, false),
                            "Steer  " + (typeof state.steer === "number" ? state.steer.toFixed(2) : "-"),
                            "Throttle  " + (typeof state.throttle === "number" ? state.throttle.toFixed(2) : "-"),
                            "Brake  " + (typeof state.brake === "number" ? state.brake.toFixed(2) : "-")
                        ].concat(state.lane && state.lane.valid ? [
                            "Lane offset  " + Number(state.lane.offset).toFixed(2) + " m",
                            "Lane heading  " + (Number(state.lane.heading) * 180 / Math.PI).toFixed(1) + "°",
                            "Lane curv  " + Number(state.lane.curv || 0).toFixed(3) + " 1/m",
                            "Lane width  " + (typeof state.lane.width === "number" ? state.lane.width.toFixed(2) + " m" : "-")
                        ] : ["Lane unavailable"])
                    }
                    delegate: Text {
                        required property string modelData
                        visible: plannerPanel.expanded
                        text: modelData
                        color: Theme.textPrimary
                        font.pixelSize: 11
                    }
                }
            }

            MouseArea {
                anchors.fill: parent
                onClicked: plannerPanel.expanded = !plannerPanel.expanded
            }
        }
    }
}
