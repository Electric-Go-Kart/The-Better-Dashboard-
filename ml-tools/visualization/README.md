# Visualization and harnesses

This stage contains tools for inspecting source feeds, model output, and
pipeline behavior. It does not own sensor ingestion or drive the dashboard.

- [`camera/`](camera/): standalone camera and ML inference harness.
- [`debug_stream/`](debug_stream/): opt-in debug image publisher.
- [`lidar/`](lidar/): C++/Python LiDAR pipeline harness.

Build the LiDAR CLI from the repository root with
`cmake -S ml-tools/visualization/lidar -B build/ml-tools/lidar_harness`; see the
[workflow runbook](../WORKFLOWS.md) for Qt setup and execution details.
