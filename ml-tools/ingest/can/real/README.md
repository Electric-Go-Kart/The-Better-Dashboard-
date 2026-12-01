# Real CAN telemetry

The dashboard consumes real VESC telemetry through its CAN backend, normally
on `can0`; the CAN feed and configurable controller IDs are documented in the
[data-interface reference](../../../../docs/data-interfaces.md). The CARLA
bridge supplies the corresponding simulated telemetry through `vcan0`.

This folder documents the real-source boundary rather than adding a second CAN
reader. The optional CAN observation path used by sensor fusion is described
in [`process/sensor_fusion/`](../../../process/sensor_fusion/). Neither path is
an actuator test procedure.
