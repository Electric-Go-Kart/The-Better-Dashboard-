# Simulated ingest

CARLA is intentionally represented as one multi-output source in
[`carla/`](carla/). It supplies virtual CAN telemetry plus camera, LiDAR,
odometry, and detections from the same simulated vehicle state. Do not start a
second producer for a feed already emitted by the CARLA bridge.

See the [tools workflow index](../../README.md) and
[data-interface contract](../../../docs/data-interfaces.md).
