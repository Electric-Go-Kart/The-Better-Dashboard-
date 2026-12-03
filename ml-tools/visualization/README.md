# Visualization and harnesses

This stage contains tools for inspecting source feeds, model output, and
pipeline behavior. It does not own sensor ingestion or control the vehicle.

- [`camera/`](camera/): standalone camera and ML inference harness.
- [`debug_stream/`](debug_stream/): optional debug publisher used by processing
  nodes when the dashboard's ML Sensor Debug window subscribes.
- [`lidar/`](lidar/): C++/Python LiDAR pipeline harness.
- [`latency/`](latency/): optional non-blocking fusion timing publisher for the
  dashboard latency view.

Build the LiDAR CLI from the repository root with
`cmake -S ml-tools/visualization/lidar -B build/ml-tools/lidar_harness`; see the
[workflow runbook](../WORKFLOWS.md) for Qt setup and execution details.
