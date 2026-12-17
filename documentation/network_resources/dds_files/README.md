# Single-host Cyclone DDS examples for Humble

The [simulation shell](../../scripts/README.md#local-simulation-dds-profile)
works without XML. These optional profiles use unicast discovery on loopback.
Use them only for nodes on the same host or inside the same WSL instance.
See [network and device checks](../README.md) for separate hardware setups.

- [cyclonedds_simulation.xml](cyclonedds_simulation.xml) disables multicast and allows participant indices through 100.
- [cyclonedds_wsl.xml](cyclonedds_wsl.xml) uses the [MuJoCo WSL settings](../../../ros2_ws/src/mybotshop/hsky_mujoco/INSTALL.md#local-simulation-on-wsl) for message and fragment sizes and participant indices through 60.

After [installing Humble and Cyclone DDS](../../installation_scripts/README.md),
run this from the checkout root in **each fresh terminal**. Use the same
profile and an unused domain for all nodes in one simulation.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source documentation/bashrc_examples/bashrc_example_ros
export CYCLONEDDS_URI="file://$HUSKY_ROOT/documentation/network_resources/dds_files/cyclonedds_simulation.xml"
```

For WSL, substitute `cyclonedds_wsl.xml` in the last line. Keep
`ROS_LOCALHOST_ONLY=1` with both profiles. The [Humble Cyclone RMW](https://github.com/ros2/rmw_cyclonedds/blob/1.3.6/rmw_cyclonedds_cpp/src/rmw_node.cpp)
selects the loopback interface when this flag is set. The XML alone does
not enforce that restriction.

To check discovery before launching the simulator, run
`ros2 run demo_nodes_cpp talker` in one configured terminal and
`ros2 run demo_nodes_cpp listener` in another. Check that the listener
receives increasing counters, then stop both with Ctrl+C. Load the matching
build with `husky_source --backend gazebo` or `husky_source --backend mujoco`
before launching. Use `--backend all` for a combined build.

When changing profiles, restart the nodes and run `ros2 daemon stop` once
in the affected domain to clear the CLI daemon's previous settings. To
return to the shell defaults, unset `CYCLONEDDS_URI` in every terminal.
