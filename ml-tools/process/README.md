# Processing

Processing nodes consume feeds from [`../ingest/`](../ingest/) and produce
dashboard telemetry, perception results, or planner/debug output.

> **Safety boundary:** Lane-assist and emergency-braking/following workflows
> are for CARLA, dashboard display, and stationary test benches only. Their
> outputs are not safety-validated and are not for actuator testing on a
> moving kart.

- [`sensor_fusion/`](sensor_fusion/) combines camera, LiDAR, and optional CAN
  observations.
- [`lane_assist/`](lane_assist/) estimates lane geometry and provides steering
  controllers.
- [`emergency_braking_following/`](emergency_braking_following/) contains
  perception and planning workflows and stationary bench entry points.
- [`simulated/`](simulated/) contains CARLA-specific drivers,
  controller tuning and split-protocol helpers for these workflows.
