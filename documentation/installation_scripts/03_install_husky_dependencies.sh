#!/usr/bin/env bash
set -euo pipefail

usage="Usage: $0 --backend gazebo|mujoco|all"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    echo "$usage"
    exit 0
fi
if [[ $# != 2 || "${1:-}" != --backend ]]; then
    echo "$usage" >&2
    exit 2
fi
backend="$2"
case "$backend" in
    gazebo|mujoco|all) ;;
    *) echo "Invalid backend: $backend" >&2; exit 2 ;;
esac

# ------------------------------------------------------------
# Safety / prerequisite checks
# ------------------------------------------------------------

if (( EUID == 0 )); then
    echo "ERROR: Run this script as a normal user, not with sudo."
    echo "The script will request sudo only where needed."
    exit 1
fi

if [[ -n "${CONDA_PREFIX:-}" ]]; then
    echo "ERROR: Conda is active: $CONDA_PREFIX"
    echo "Run: conda deactivate"
    exit 1
fi

source /etc/os-release

if [[ "${VERSION_CODENAME:-}" != "jammy" ]]; then
    echo "ERROR: This script requires Ubuntu 22.04 Jammy."
    echo "Detected: ${PRETTY_NAME:-unknown}"
    exit 1
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: ROS 2 Humble was not found at /opt/ros/humble."
    echo "Install ROS 2 Humble before running this dependency script."
    exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

echo "Ubuntu codename: ${VERSION_CODENAME}"
echo "ROS distribution: ${ROS_DISTRO:-not detected}"

# All simulators use the same build tools. Script 04 asks rosdep to
# resolve just the selected simulator and optional packages.
sudo apt update
PACKAGES=(python3-rosdep python3-colcon-common-extensions python3-vcstool ros-humble-launch)

# ------------------------------------------------------------
# Check package availability before installing
# ------------------------------------------------------------

MISSING_PACKAGES=()

for package in "${PACKAGES[@]}"; do
    if ! apt-cache show "$package" >/dev/null 2>&1; then
        MISSING_PACKAGES+=("$package")
    fi
done

if (( ${#MISSING_PACKAGES[@]} > 0 )); then
    echo
    echo "ERROR: The following packages are not available:"
    printf '  - %s\n' "${MISSING_PACKAGES[@]}"
    echo
    echo "Check the configured Ubuntu and ROS 2 APT repositories."
    exit 1
fi

# ------------------------------------------------------------
# Install ROS build tools
# ------------------------------------------------------------

sudo apt install -y "${PACKAGES[@]}"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update

# ------------------------------------------------------------
# Verification
# ------------------------------------------------------------

echo
echo "Installed package checks:"

for package in "${PACKAGES[@]}"; do
    dpkg-query -W \
        -f='  ${binary:Package}: ${Version}\n' \
        "$package"
done

echo

python3 -c 'from launch.substitutions import LaunchLogDir' || { echo "ERROR: ROS Humble launch >= 1.0.13 is required." >&2; exit 1; }
echo "Run script 04 with --backend $backend to resolve selected ROS dependencies."
echo "ROS distribution: ${ROS_DISTRO:-not detected}"

echo
echo "Common build tools installed successfully."
