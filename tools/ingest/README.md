# Ingest

Ingest is the source boundary for sensor and vehicle data.

- [`simulated/carla/`](simulated/carla/) contains the single CARLA source. It
  emits CAN telemetry and the related camera, LiDAR, odometry, and detection
  feeds together.
- Real hardware is grouped by sensor under `camera/real/`, `can/real/`, and
  `lidar/real/`. See each folder's README for the producer/consumer boundary.

The dashboard feed formats and ports are defined in
[`docs/data-interfaces.md`](../../docs/data-interfaces.md). Only use one
producer per feed at a time; don't mix simulated and real measurements.
