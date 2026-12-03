# Boot2Qt CAN Deployment

This project now defaults to production CAN on `can0` and keeps `vcan0` for explicit bench testing.

## Runtime configuration

Set these environment variables before launching the app:

- `DASH_CAN_INTERFACE` (default: `can0`)
- `DASH_CAN_TEST_MODE` (`0` by default, set to `1` for `vcan0` loopback fake traffic)
- `DASH_LEFT_CONTROLLER_ID` (default: `1`)
- `DASH_RIGHT_CONTROLLER_ID` (default: `2`)
- `DASH_PARK_BRAKE_CURRENT_A` (default: `12.0`)
- `DASH_SENSOR_BIND_ADDRESS` (default: `127.0.0.1`; set to `0.0.0.0` to bind all IPv4 interfaces, or a specific numeric address)
- `DASH_CAMERA_BIND`, `DASH_LIDAR_BIND`, `DASH_DETECTION_BIND` (optional per-feed overrides of `DASH_SENSOR_BIND_ADDRESS`)

Example:

```sh
export DASH_CAN_INTERFACE=can0
export DASH_CAN_TEST_MODE=0
export DASH_LEFT_CONTROLLER_ID=1
export DASH_RIGHT_CONTROLLER_ID=2
export DASH_PARK_BRAKE_CURRENT_A=15
```

### Receiving feeds from a sensor Pi

The camera, LiDAR, and detection UDP feeds listen on localhost by default.
Their default ports and packet formats are defined in the
[dashboard data-interface reference](data-interfaces.md).
For a sensor Pi connected over a trusted private Ethernet link, set
`DASH_SENSOR_BIND_ADDRESS=0.0.0.0` in the dashboard app's run environment.
The sensor sender must target the dashboard Pi's address or mDNS hostname on
the configured feed ports.

For example, if the dashboard Pi advertises `dashboard.local`, use
`--cam-host dashboard.local` with
`ml-tools/ingest/simulated/carla/carla_vesc_bridge.py`; that option is
the destination for all three feeds. The sensor Pi must have an mDNS resolver
such as Avahi configured. The dashboard's network must allow inbound UDP on
these ports. Binding to `0.0.0.0` exposes the listeners on every IPv4
interface, so use it only on a trusted network and restrict access with the
network/firewall if other interfaces are connected.

The bind address variables accept numeric IP addresses, not hostnames. mDNS is
used by the sender to resolve `dashboard.local`; it does not change the address
on which the dashboard listens.

## Boot2Qt image prerequisites

1. Keep `Qt6::SerialBus` linked in CMake (already enabled in this repo).
2. Ensure the `socketcan` plugin is available on target:
   - `plugins/canbus/libqtsocketcanbus.so`
3. Ensure Linux CAN modules are available in image/kernel:
   - `can`, `can_raw`, and controller driver module.

## Bring up CAN at startup

Use the provided startup script and systemd unit:

- Script: `deploy/can0-setup.sh`
- Unit: `deploy/systemd/dash-can0.service`

Install on target:

```sh
sudo install -m 0755 deploy/can0-setup.sh /usr/local/bin/can0-setup.sh
sudo install -m 0644 deploy/systemd/dash-can0.service /etc/systemd/system/dash-can0.service
sudo systemctl daemon-reload
sudo systemctl enable --now dash-can0.service
```

## Qt Creator / Boot2Qt note

Do not rely on user-local `CMakeLists.txt.user` for deployment assumptions. Keep deployment behavior documented in this file and controlled by environment variables + systemd configuration on target.
