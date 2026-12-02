# Dashboard Data Interfaces

This is the canonical reference for data entering and leaving the dashboard.
The dashboard process is a consumer for telemetry and sensor feeds; producers
can be the CARLA bridge, kart hardware, or separate sensor software. Use one
producer per feed at a time so that simulated and real measurements are not
mixed.

## Inputs

| Feed | Direction and default | Wire format | Dashboard configuration |
|---|---|---|---|
| Motor telemetry | CAN bus into dashboard; interface defaults to `can0` | VESC extended STATUS frames, packet ID 9; arbitration ID `(9 << 8) | controller_id`. Payload is 8 bytes: big-endian signed int32 ERPM, signed int16 current in 0.1 A units, signed int16 voltage in 0.1 V units. Controller IDs default to 1 (left) and 2 (right). | `DASH_CAN_INTERFACE`, `DASH_LEFT_CONTROLLER_ID`, `DASH_RIGHT_CONTROLLER_ID` |
| Camera | UDP to `127.0.0.1:5600` | One JPEG image per UDP datagram. The receiver decodes the datagram as JPEG. | `DASH_CAMERA_PORT`, `DASH_CAMERA_BIND` |
| LiDAR | UDP to `127.0.0.1:5601` by default | One scan per UDP datagram: repeated little-endian signed int16 pairs `(x, y)` in centimetres. `x` is forward and `y` is right, in the kart frame. Datagram length must be divisible by 4. | `DASH_LIDAR_PORT`, `DASH_LIDAR_BIND`; see serial source below |
| Detections | UDP to `127.0.0.1:5602` | One JSON object per datagram, shaped as `{"objects":[...]}`. Object positions and velocities are relative to the LiDAR: `x`/`y` in metres, `vx`/`vy` in m/s. `id`, `class`, `src`, `d`, and `conf` are also supported; `d` is optional. | `DASH_DETECTION_PORT`, `DASH_DETECTION_BIND` |
| Planner debug | UDP to port `5609`, bound on all IPv4 interfaces | JSON debug packet consumed by the experimental planner overlay. | `DASH_PLANNER_PORT` |
| Fusion latency | UDP to `127.0.0.1:5630` by default | Optional JSON timing record, matched to a detection using `latency_id` (`session`, `seq`). | `DASH_LATENCY_PORT`, `DASH_LATENCY_BIND`, `DASH_LATENCY_CLOCK_SYNCED` |

The detection `class` values used by the UI include `person`, `vehicle`,
`cone`, `bike`, `pole/barrier`, and `unknown`. `src` distinguishes `fused`,
`camera`, and `lidar` results: `fused` combines a camera class with LiDAR
distance, `camera` is a camera-only class/distance estimate, and `lidar` is a
LiDAR-only result (normally `unknown`). The UI marks camera-classified objects
accordingly. `d` defaults to the distance calculated from `x` and `y`; absent
`src` defaults to `lidar`, and absent `class` defaults to `unknown`. See
[the view specification](what-the-kart-sees-spec.md) for UI behavior and
[DetectionFeed](../Backend/detectionfeed.cpp) for parsing details.

Fusion timing records use `version: 1`, a session ID and sequence number,
`producer_ms`, `sent_unix_ms`, `lidar_used`, and `stages` containing names and
start/end offsets in milliseconds. The fusion sender uses software camera
frame receipt and latest LiDAR scan completion as its input timing reference;
these are not exposure or individual point timestamps. A matched detection is
required to calculate timing to dashboard receipt. Enable
`DASH_LATENCY_CLOCK_SYNCED=1` only when the sensor and dashboard clocks are
synchronized; otherwise network and end-to-end timing are unavailable.
Telemetry is optional and its absence does not prevent detection processing.
The network estimate includes time queued until the dashboard handles the
detection datagram; it is not a hardware network timestamp.
Segmentation and YOLO stages also include NCNN preprocessing, extraction and
postprocessing duration totals in `details_ms`; these are aggregates, not
necessarily contiguous spans.

## Sources and modes

- **CARLA:** `ml-tools/ingest/simulated/carla/carla_vesc_bridge.py` sends VESC-style telemetry on
  `vcan0`, plus camera, LiDAR, and detections over UDP. The detection feed is
  based on CARLA world/actor ground truth, not the real perception pipeline.
  The bridge does not translate dashboard CAN commands into CARLA controls.
- **Kart hardware:** CAN telemetry normally arrives on `can0`. The STL-27L can
  be read directly over serial by setting `DASH_LIDAR_SOURCE=serial`,
  `DASH_LIDAR_DEVICE` (default `/dev/ttyUSB0`), and `DASH_LIDAR_BAUD` (default
  `921600`). Otherwise LiDAR scans arrive through the UDP contract above.
- **Other sensor software:** Camera, LiDAR, and detection producers can send
  to the same UDP listeners if they implement the formats above. For remote
  producers, bind the dashboard to a reachable interface and set the sender's
  destination to the dashboard host.

CAN command frames are a separate, outgoing path from the dashboard to the
configured CAN interface. The CARLA bridge currently provides telemetry only;
using `vcan0` does not make the simulated vehicle respond to dashboard controls.

## Binding, ports, and network notes

Camera, LiDAR, and detection listeners default to `127.0.0.1`. Set
`DASH_SENSOR_BIND_ADDRESS` to a numeric local address to change their shared
default, or set `DASH_CAMERA_BIND`, `DASH_LIDAR_BIND`, or
`DASH_DETECTION_BIND` individually. Their default ports are 5600, 5601, and
5602, respectively. A producer can use matching `DASH_*_PORT` settings on the
dashboard and its own port option.

The planner listener binds all IPv4 interfaces by default. These UDP feeds
have no authentication; expose them only on a trusted network and restrict
access as appropriate. For operational setup and network warnings, see the
[deployment guide](boot2qt-can-deployment.md).
