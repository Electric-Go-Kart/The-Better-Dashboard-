# Sensor Pi Ethernet link

Connect the sensor Pi directly to the Boot2Qt dashboard Pi over Ethernet. This
example uses a separate subnet, so the link does not require shared Wi-Fi:

| Device | Ethernet address |
| --- | --- |
| Sensor Pi | `192.168.77.2/24` |
| Dashboard Pi | `192.168.77.1/24` |

Choose another subnet if `192.168.77.0/24` conflicts with an existing network.
These instructions assume `eth0`, NetworkManager on the sensor Pi, and ConnMan
on the dashboard Pi.

## One-time setup

On the **sensor Pi**:

```sh
sudo nmcli connection add type ethernet ifname eth0 con-name kart-link ipv4.method manual ipv4.addresses 192.168.77.2/24 ipv4.never-default yes connection.autoconnect yes connection.autoconnect-priority 100
sudo nmcli connection up kart-link
```

On the **dashboard Pi**, run `connmanctl services` and replace
`ETHERNET_SERVICE` below with the wired service name (for example,
`ethernet_e45f0119e441_cable`). The Boot2Qt root shell does not need `sudo`.

```sh
connmanctl config ETHERNET_SERVICE --ipv4 manual 192.168.77.1 255.255.255.0
connmanctl config ETHERNET_SERVICE --autoconnect yes
```

Reboot both Pis to verify the settings persist. With the cable connected, run
`ping -c 4 192.168.77.1` on the sensor Pi and `ping -c 4 192.168.77.2` on the
dashboard. Use `ip -br addr` to check the addresses if ping fails. Boot2Qt
must have writable persistent storage for ConnMan's configuration.

## Dashboard feeds

Set `DASH_SENSOR_BIND_ADDRESS=0.0.0.0` in the dashboard application's launch
environment to receive camera, LiDAR and detections over Ethernet. The
planner feed listens on all IPv4 interfaces separately. Use the trusted
Ethernet link and firewall other interfaces: the UDP feeds are unauthenticated.
See [Boot2Qt deployment](boot2qt-can-deployment.md) for bind settings.

Start the sensor launcher with `--dashboard-host 192.168.77.1` and use
`192.168.77.2` as the ML Debug host. The launcher, boot service and model setup are documented
in [Pi bench setup](../tools/experimental_emergency_braking_following/README.md#pi-bench-test-with-the-real-lidar-and-camera-no-carla).
Ethernet configuration alone does not automatically start the sensor launcher.
