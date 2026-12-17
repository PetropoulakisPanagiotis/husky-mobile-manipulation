#!/usr/bin/env bash
set -euo pipefail

# Gazebo Fortress is the supported Gazebo release for ROS 2 Humble / Ubuntu 22.04.
source /etc/os-release

if [[ "${VERSION_ID}" != "22.04" ]]; then
    echo "ERROR: This script expects Ubuntu 22.04 (Jammy)."
    echo "Detected Ubuntu: ${VERSION_ID}"
    exit 1
fi

# Install tools required to configure the Gazebo package repository.
sudo apt update
sudo apt install -y \
    ca-certificates \
    curl \
    gnupg \
    lsb-release

# Add the official OSRF Gazebo repository.
sudo curl -fsSL \
    https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg

echo \
    "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null

sudo apt update

# Install the bridges used by fortress_united.launch.py, including the
# separate image bridge for the simulated wrist and basket RGB-D cameras.
ros_packages=(ros_gz_bridge ros_gz_image ros_gz_interfaces ros_gz_sim ign_ros2_control)
apt_packages=(ignition-fortress)
for package in "${ros_packages[@]}"; do
    apt_packages+=("ros-humble-${package//_/-}")
done
sudo apt install -y "${apt_packages[@]}"

# Load ROS 2 and verify the installation.
set +u
source /opt/ros/humble/setup.bash
set -u

if ! command -v ign >/dev/null 2>&1; then
    echo "ERROR: Ignition CLI was not found."
    exit 1
fi

for package in "${ros_packages[@]}"; do
    if ! ros2 pkg prefix "$package" >/dev/null; then
        echo "ERROR: ROS 2 package $package was not found." >&2
        exit 1
    fi
done

echo
echo "Gazebo Fortress and ROS 2 simulation integration installed successfully."
echo "Ignition CLI: $(command -v ign)"
