# Security policy

## Report a vulnerability privately

If a bug could expose credentials, allow unauthorized ROS 2 commands or
alter simulated robot behavior without the operator’s consent, please report it
privately. Keep technical details out of public issues and pull requests.

1. Open the repository’s **Security** tab and select **Report a vulnerability**
   if available.
2. If the option is missing, use a private contact listed on the
   [maintainer’s profile](https://github.com/PetropoulakisPanagiotis).
   If none is listed, open an issue titled **Request for private security
   contact** with no vulnerability details.

Include the commit or release, affected package, ROS distribution, simulator
and observed impact. Describe the minimum steps needed to reproduce the
problem in an isolated environment. Remove credentials, device identifiers
and private network details from logs and configuration snippets.

This release covers Gazebo Fortress and MuJoCo 4 simulations. A code-level
report is sufficient. Keep reproduction isolated from live robots and shared
networks. If credentials were exposed, revoke or rotate them promptly.

## Scope and disclosure

Please identify whether the issue affects this workspace, an upstream
dependency or their integration. For an upstream issue, follow that
project’s reporting policy as well. Coordinate publication with the
affected maintainers so users can apply a fix or mitigation.

For ordinary build failures and simulation bugs, follow the
[contribution guide](CONTRIBUTING.md).
