# Networking and device checks

For Gazebo or MuJoCo on one machine, use the [Cyclone DDS examples](dds_files/README.md).
Simulation needs no changes to Ethernet, USB permissions or kernel buffers.

The checks below are optional references for a separate Linux hardware setup.
This repository supports simulation only. Keep addresses, device IDs, credentials
and command output local. Redact logs and screenshots before sharing them.

## Ethernet and web interfaces

Use `ip -br link` and `ip -br addr` to identify the wired interface. If you use
Netplan, back up the current configuration and confirm the interface, subnet and
routes locally. From a local console, validate with `sudo netplan generate` and
test with [`sudo netplan try`](https://netplan.readthedocs.io/en/stable/netplan-try/).
Verify connectivity and check the active configuration after any rollback.

Get the Husky and xArm web URLs separately from their controller settings.
Set `HUSKY_WEB_URL` and `XARM_WEB_URL` in your own shell, including each
service's scheme and port. Check each service independently.

```bash
curl --head --max-time 5 "${HUSKY_WEB_URL:?Set the Husky URL locally}"
curl --head --max-time 5 "${XARM_WEB_URL:?Set the xArm URL locally}"
```

A server can decline HEAD requests. Check the URL in a browser if needed.

## USB and input devices

| Device | First check |
| --- | --- |
| Husky serial adapter | Use `ls -lL /dev/serial/by-id/` to check the device's group. Use vendor rules scoped to the adapter. |
| Phidgets IMU | Check `libphidget22` loading and USB permissions separately. Follow the [Linux setup guide](https://www.phidgets.com/docs/OS_-_Linux) for the installed driver. |
| Joystick | List `/dev/input/js*` and run `jstest` on the selected device with teleoperation stopped. |

Avoid world-writable device rules. Keep local udev and Netplan files outside the checkout.

## Ouster and dropped scans

On the sensor network, use `ouster-cli discover` and confirm the sensor identity
locally. Review the [SDK options](https://github.com/ouster-lidar/ouster-sdk/blob/1aee82d70eecf3a31094a2b8ad4bed76480a6380/docs/cli/getting-started.rst)
before opening a live visualizer. It can redirect packets away from a running driver.

Compare equal capture intervals with the driver alone and then one subscriber.
Check `ip -s link` for interface drops and `nstat -asz UdpRcvbufErrors IpReasmFails`
for host-wide UDP buffer and fragment reassembly failures. If only the driver's
scan queue fills, check processing load, DDS QoS and subscriber throughput.
Measure before changing system-wide buffers and record the original settings.
