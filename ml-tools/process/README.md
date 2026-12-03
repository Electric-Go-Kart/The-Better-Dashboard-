# Processing

Processing nodes consume feeds from [`../ingest/`](../ingest/) and produce
dashboard telemetry, perception results, or planner/debug output.

> **Safety boundary:** Lane-assist and emergency-braking/following workflows
> are for CARLA, dashboard display, and stationary test benches only. Their
> outputs are not safety-validated and are not for actuator testing on a
> moving kart.

- [`sensor_fusion/`](sensor_fusion/) combines camera, LiDAR, and optional CAN
  observations.
- [`camera_models.py`](camera_models.py) provides the shared YOLO and
  TwinLiteNet inference backends used by processing and test harnesses.
- [`optional_debug.py`](optional_debug.py) connects the nodes to the optional
  visualization debug publisher. The nodes warn and continue their normal output
  if it is unavailable; streaming begins when the dashboard window subscribes.
- [`lane_assist/`](lane_assist/) estimates lane geometry and provides steering
  controllers.
- [`emergency_braking_following/`](emergency_braking_following/) contains
  perception and planning workflows and stationary bench entry points.
- [`simulated/`](simulated/) contains CARLA-specific drivers,
  controller tuning and split-protocol helpers for these workflows.

Run the shared processing, emergency-braking and simulation tests from `ml-tools/`:

```sh
uv run python -m unittest discover -s process -p 'test_*.py'
uv run python -m unittest discover -s process/emergency_braking_following -p 'test_*.py'
uv run python -m unittest discover -s process/simulated -p 'test_*.py'
```
