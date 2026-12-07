# ROS 2 CAN rover

A differential-drive rover maps a workshop and patrols three waypoints in Gazebo. A C++ SocketCAN bridge provides the motor interface for a hardware build.

![Gazebo workshop patrol with waypoint errors and localization results](docs/media/workshop-patrol.png)

## Quick start

Run from the checkout on an ARM64 Docker host. The tests require Linux vcan support.

```sh
make demo
make test
```

In the pictured run, Nav2 reached all three goals within 0.155 m. On virtual CAN, the motor watchdog sent its first zero command 254 to 284 ms after publisher silence. [Measurements and recording](docs/RESULTS.md)

[Design](docs/DESIGN.md) · [Bench guide](docs/HARDWARE.md) · [Foxglove layout](tooling/foxglove.layout.json) · [MIT](LICENSE)

I used AI coding tools. The tests compare localization with Gazebo ground truth and exercise the watchdog over vcan.
