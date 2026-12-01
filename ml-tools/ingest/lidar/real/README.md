# Real LiDAR input

This folder contains the STL-27L packet decoder, physical-sensor checks, and
[`lidar_bridge.py`](lidar_bridge.py), which sends scans to the planner and
optionally the dashboard. For stationary bench workflows,
[`../../bench_setup.py`](../../bench_setup.py) launches this producer alongside
the camera producer and publishes fixed bench state.

See the [data-interface reference](../../../../docs/data-interfaces.md) for
the dashboard UDP payload and serial-source configuration. The serial check
validates packet reception, not sensor calibration or vehicle safety.
