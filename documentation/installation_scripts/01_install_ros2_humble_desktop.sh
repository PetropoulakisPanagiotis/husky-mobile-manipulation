#!/usr/bin/env bash
set -euo pipefail

# Make sure Conda is not active
if [[ -n "${CONDA_PREFIX:-}" ]]; then
    echo "ERROR: Conda is active: $CONDA_PREFIX"
    echo "Run: conda deactivate"
    exit 1
fi

# Verify Ubuntu version
source /etc/os-release

if [[ "${VERSION_ID}" != "22.04" ]]; then
    echo "ERROR: ROS 2 Humble apt packages require Ubuntu 22.04."
    echo "Detected Ubuntu: ${VERSION_ID}"
    exit 1
fi

# Configure UTF-8 locale
sudo apt update
sudo apt install -y locales software-properties-common curl ca-certificates

sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

export LANG=en_US.UTF-8
export LC_ALL=en_US.UTF-8

locale

# Enable Ubuntu Universe repository
sudo add-apt-repository -y universe

# Install official ROS apt repository configuration
export ROS_APT_SOURCE_VERSION="$(
    curl -fsSL \
        https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    grep -F '"tag_name"' |
    awk -F'"' '{print $4}'
)"

if [[ -z "${ROS_APT_SOURCE_VERSION}" ]]; then
    echo "ERROR: Could not determine ros-apt-source version."
    exit 1
fi

UBUNTU_CODENAME="$(
    source /etc/os-release
    echo "${UBUNTU_CODENAME:-${VERSION_CODENAME}}"
)"

apt_source_deb="$(mktemp --suffix=.deb)"
trap 'rm -f -- "$apt_source_deb"' EXIT
curl -fL \
    -o "$apt_source_deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"

sudo dpkg -i "$apt_source_deb"

# Refresh package indexes after adding the ROS repository.
sudo apt update

# Install ROS 2 Humble, development tools, and Cyclone DDS
sudo apt install -y \
    ros-humble-desktop \
    ros-humble-rmw-cyclonedds-cpp \
    ros-dev-tools

# Initialize rosdep
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update

# Load ROS 2 in this script and verify the installation
set +u
source /opt/ros/humble/setup.bash
set -u

if ! command -v ros2 >/dev/null 2>&1; then
    echo "ERROR: ROS 2 CLI was not found after sourcing Humble."
    exit 1
fi

echo
echo "ROS 2 Humble installation completed successfully."
echo "ROS 2 CLI: $(command -v ros2)"
echo
echo "For a new terminal, run:"
echo "source /opt/ros/humble/setup.bash"
