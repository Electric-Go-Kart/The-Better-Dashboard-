# Real camera input

[`pi_sensor_bridge.py`](pi_sensor_bridge.py) captures camera frames on the
sensor Pi and forwards the dashboard-compatible JPEG feed. The same bench
bridge also reads the STL-27L and forwards its scans; the LiDAR packet decoder
is shared from [`../../lidar/real/`](../../lidar/real/).

Use this bridge for stationary test-bench workflows only. For the physical
LiDAR decoder and serial test, see [`../../lidar/real/`](../../lidar/real/).
