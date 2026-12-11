# The Better Dashboard

Qt Quick dashboard for the electric go-kart. The current application is built
from `main.cpp`, the C++ services in `Backend/`, and the QML UI in
`UI/Dashboard/`. The active app target and its source list are in
`CMakeLists.txt`.

## Build

Requires Qt 6.8 or newer with Quick, SerialBus, SerialPort, and Network.
Configure with the Qt kit available on your machine, then build:

```sh
cmake -S . -B build/dashboard
cmake --build build/dashboard
```

The build also includes `vescCanSim`, a standalone single-motor VESC simulator.
Its status-frame format and default controller ID differ from the dashboard's
dual-motor CAN interface, so it is not a drop-in dashboard telemetry source.

If CMake cannot locate Qt, set `CMAKE_PREFIX_PATH` to the Qt installation for
your compiler and platform.

The C++ backend and UI tests have their own CMake project:

```sh
cmake -S tests -B build/tests -G Ninja \
  -DCMAKE_PREFIX_PATH=/path/to/your/Qt/kit
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
```

## Data sources

The dashboard consumes vehicle telemetry over CAN and sensor/planner feeds over
UDP (with an optional serial LiDAR input). CARLA is an external producer that
can supply simulated telemetry and sensor feeds; it does not replace the
dashboard or the real-kart sensor pipeline. The canonical ports, payloads,
configuration, and producer differences are documented in
[docs/data-interfaces.md](docs/data-interfaces.md).

Lane-assist and emergency-braking tools are for CARLA, dashboard display, and
stationary test-bench work only. They are not safety-validated and must not be
used to test actuators on a moving kart.

## Project map

- `main.cpp`, `Backend/`, `UI/Dashboard/`: active Qt application.
- `ml-tools/`: ingest, processing, visualization, and model utilities; start at [ml-tools/README.md](ml-tools/README.md).
- `tests/`: C++ backend and UI test targets.
- `deploy/`: CAN startup script and systemd service.
- `ml-tools/models/`: model conversion/evaluation utilities and selected model artifacts.

## Guides

- [Tools pipeline and workflows](ml-tools/README.md)
- [CAN deployment and network setup](docs/boot2qt-can-deployment.md)
- [What The Kart Sees behavior and design](docs/what-the-kart-sees-spec.md)
- [ML integration notes](docs/ml-integration-spec.md)
- [Validation checklist](docs/validation-checklist.md)
