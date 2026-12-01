# Tools pipeline

The tools are organized by data flow: sensor inputs enter through `ingest/`,
processing nodes transform or fuse them in `process/`, and test harnesses and
viewers live in `visualization/`. Start here to find the appropriate workflow;
the detailed command reference is in [WORKFLOWS.md](WORKFLOWS.md).

> **Scope:** These tools support CARLA simulation, dashboard integration, and
> stationary test-bench work. Lane-assist and emergency-braking outputs are
> not validated for vehicle safety and must not be used to test actuators on a
> moving kart.

## Pipeline map

| Stage | Location | Purpose |
|---|---|---|
| Simulated input | [`ingest/simulated/carla/`](ingest/simulated/carla/) | One CARLA bridge produces virtual CAN telemetry and camera, LiDAR, odometry, and detection feeds. Keep the simulator as one source because it owns the shared vehicle and sensor state. |
| Real camera input | [`ingest/camera/real/`](ingest/camera/real/) | Camera and stationary bench sensor bridge. |
| Real CAN input | [`ingest/can/real/`](ingest/can/real/) | Documents the dashboard's CAN telemetry consumer and real-feed boundary. |
| Real LiDAR input | [`ingest/lidar/real/`](ingest/lidar/real/) | STL-27L packet decoder and physical-sensor checks. |
| Sensor fusion | [`process/sensor_fusion/`](process/sensor_fusion/) | Observation-only camera, LiDAR, and optional CAN fusion. |
| Lane assist | [`process/lane_assist/`](process/lane_assist/) | Lane geometry and CARLA controller experiments. |
| Emergency braking/following | [`process/emergency_braking_following/`](process/emergency_braking_following/) | CARLA and stationary-bench perception/planning workflow. |
| Visualization | [`visualization/`](visualization/) | Camera, LiDAR, and debug-stream harnesses. |

Real feeds are grouped by sensor; simulated feeds share the single CARLA
producer. This avoids pretending that the CARLA sensors are independent
processes while keeping hardware-specific ingest discoverable.

## Key references

- [Data interfaces](../docs/data-interfaces.md): canonical dashboard ports and payloads.
- [Workflow runbook](WORKFLOWS.md): setup and commands for CARLA, ML, LiDAR, and bench workflows.
- [Lane-assist workflow](process/lane_assist/README.md)
- [Emergency-braking/following workflow](process/emergency_braking_following/README.md)
- Python dependencies are managed by [`pyproject.toml`](pyproject.toml) and [`uv.lock`](uv.lock) at this directory root.
