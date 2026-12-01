# Real LiDAR input

This folder contains the STL-27L packet decoder and physical-sensor checks.
The stationary bench bridge that reads both camera and LiDAR devices lives in
[`../../camera/real/`](../../camera/real/); this folder owns the shared LiDAR
packet format and decoding logic.

See the [data-interface reference](../../../../docs/data-interfaces.md) for
the dashboard UDP payload and serial-source configuration. The serial check
validates packet reception, not sensor calibration or vehicle safety.
