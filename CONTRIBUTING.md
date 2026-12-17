# Contributing to Husky ROS 2

We welcome reproducible bug reports, documentation fixes and code changes.
For vulnerabilities, use the [private reporting instructions](SECURITY.md).

## Report a bug

Include the commit (`git rev-parse HEAD`), OS, ROS 2 distribution, affected
package and simulator (Gazebo Fortress or MuJoCo 4). Give the shortest
sequence of commands that reproduces the problem, then describe what you
expected and what happened. Include only relevant, redacted logs.

## Prepare a pull request

1. Start a focused branch from current `main`. For a change to shared
   interfaces or default behavior, discuss the proposal in an issue first.
2. Follow the [build instructions](README.md#quick-start) for the affected
   backend. Keep ROS 2 Humble compatibility and follow the package’s existing
   Python, C++ and YAML conventions.
3. Run the affected tests and `git diff --check`. For a launch or controller
   change, try the relevant simulation demo and record the command and result.
4. Explain the problem, the change and how you verified it. List untested
   simulators explicitly. This release covers simulation only.

For changes to navigation or traversability, include the map or scenario,
parameter changes and a baseline comparison under the same conditions.
For a cross-simulator comparison, report the world, spawn pose, robot
configuration and goal. The [paired layouts](ros2_ws/src/mybotshop/hsky_worlds/README.md)
provide matching geometry.
Matching geometry alone does not ensure identical contact behavior.
Document any changes to topic names, TF frames, units, QoS or launch arguments.

## Keep the workspace portable

Use placeholders for hostnames, addresses and machine-specific paths.
Exclude credentials, build products, logs and recorded sensor data.
Keep upstream changes separate where practical and preserve third-party
licenses and attribution. Update [third-party notices](THIRD_PARTY_NOTICES.md)
when adding or replacing a dependency.
