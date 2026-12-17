#!/usr/bin/env bash
set -euo pipefail

# Optional MuJoCo 4 overlay for Ubuntu 22.04 / ROS 2 Humble.
# Run after the common Husky dependencies (scripts 01 and 03).
# This script builds only mujoco4_ws; it does not rebuild ros2_ws.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HUSKY_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
MUJOCO_WS="$HUSKY_ROOT/mujoco4_ws"
MANIFEST="$SCRIPT_DIR/mujoco4.repos"

fail() { echo "ERROR: $*" >&2; exit 1; }

# ------------------------------------------------------------
# Safety / prerequisite checks
# ------------------------------------------------------------

(( EUID != 0 )) || fail "Run as a normal user, not with sudo."
[[ -z "${CONDA_PREFIX:-}${VIRTUAL_ENV:-}" ]] || \
    fail "Deactivate Conda or the Python virtual environment first."
source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_CODENAME:-}" == jammy ]] || \
    fail "Ubuntu 22.04 Jammy is required."
[[ -f /opt/ros/humble/setup.bash ]] || fail "Install ROS 2 Humble first (script 01)."
[[ -d "$HUSKY_ROOT/ros2_ws/src" ]] || fail "Husky source workspace not found."
[[ -f "$MANIFEST" ]] || fail "Missing dependency manifest: $MANIFEST"
[[ -z "${ROS_DISTRO:-}" || "$ROS_DISTRO" == humble ]] || \
    fail "Open a fresh terminal without another ROS distribution sourced."

# Avoid accidentally building against a previously sourced overlay.
for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
    IFS=: read -r -a prefixes <<< "${!variable:-}"
    for prefix in "${prefixes[@]}"; do
        case "$prefix" in ''|/opt/ros/humble|/opt/ros/humble/*) ;; *)
            fail "$variable contains $prefix. Use a fresh Humble-only terminal." ;;
        esac
    done
done

set +u
source /opt/ros/humble/setup.bash
set -u
[[ "${ROS_DISTRO:-}" == humble ]] || fail "ROS 2 Humble was not loaded."

# ------------------------------------------------------------
# Install additional MuJoCo dependencies
# ------------------------------------------------------------

sudo apt update

# Humble 2.52.0 introduced the required namespaced ros2_control CMake
# exports (ros-controls/ros2_control#2480). ament_index_cpp 1.4.1
# introduced the generated version.h header (ament/ament_index#106).
# Check the actual component packages, not just the metapackage.
CONTROL_MIN_VERSION=2.52.0
AMENT_INDEX_MIN_VERSION=1.4.1
CONTROL_PACKAGES=(
    ros-humble-hardware-interface
    ros-humble-controller-interface
    ros-humble-controller-manager
    ros-humble-controller-manager-msgs
    ros-humble-transmission-interface
)

version_at_least() {
    local installed status
    status="$(dpkg-query -W -f='${Status}' "$1" 2>/dev/null)" || return 1
    [[ "$status" == 'install ok installed' ]] || return 1
    installed="$(dpkg-query -W -f='${Version}' "$1" 2>/dev/null)" || return 1
    dpkg --compare-versions "$installed" ge "$2"
}

# Request related core packages together if a component is missing or old.
# Do not automatically approve changes to shared ROS libraries.
upgrade_packages=()
needs_control_upgrade=false
for pkg in "${CONTROL_PACKAGES[@]}"; do
    if ! version_at_least "$pkg" "$CONTROL_MIN_VERSION"; then
        echo "Dependency update required: $pkg (>= $CONTROL_MIN_VERSION)"
        needs_control_upgrade=true
    fi
done
if [[ "$needs_control_upgrade" == true ]]; then
    upgrade_packages+=(ros-humble-ros2-control ros-humble-ros2-controllers "${CONTROL_PACKAGES[@]}")
fi
if ! version_at_least ros-humble-ament-index-cpp "$AMENT_INDEX_MIN_VERSION"; then
    echo "Dependency update required: ros-humble-ament-index-cpp (>= $AMENT_INDEX_MIN_VERSION)"
    upgrade_packages+=(ros-humble-ament-index-cpp)
fi

if (( ${#upgrade_packages[@]} > 0 )); then
    echo "The following targeted ROS dependency changes are required. Review the APT plan."
    echo "These are shared system libraries; rebuild and test affected ROS workspaces afterwards."
    apt-get -s install --no-remove "${upgrade_packages[@]}" || \
        fail "Unable to resolve required ROS dependencies. Check APT candidates and held packages."
    sudo apt-get install --no-remove "${upgrade_packages[@]}" || \
        fail "Required ROS dependency update did not complete."
fi

sudo apt-get install --no-remove -y \
    git python3-vcstool python3-yaml python3-rosdep \
    python3-colcon-common-extensions \
    libassimp-dev libglvnd-dev libglfw3-dev \
    python3-pyqt5 xdotool \
    ros-humble-gripper-controllers \
    ros-humble-tinyxml2-vendor \
    ros-humble-ros2-control-cmake

check_ros_versions() {
    local pkg
    for pkg in "${CONTROL_PACKAGES[@]}"; do
        version_at_least "$pkg" "$CONTROL_MIN_VERSION" || \
            fail "$pkg >= $CONTROL_MIN_VERSION is required. Check APT candidates and held packages."
    done
    version_at_least ros-humble-ament-index-cpp "$AMENT_INDEX_MIN_VERSION" || \
        fail "ros-humble-ament-index-cpp >= $AMENT_INDEX_MIN_VERSION is required."
}
check_ros_versions

# ------------------------------------------------------------
# Import pinned sources; never overwrite existing checkouts
# ------------------------------------------------------------

mkdir -p "$MUJOCO_WS/src"
vcs import --skip-existing "$MUJOCO_WS/src" < "$MANIFEST"

# Verify existing/imported repositories and apply only the expected vendor
# patch. Refuse unexpected revisions, remotes or local edits instead of
# resetting/deleting user work. Already-patched checkouts are accepted.
/usr/bin/python3 - "$MANIFEST" "$MUJOCO_WS/src" <<'PY'
import pathlib
import subprocess
import sys
import yaml

manifest, src = map(pathlib.Path, sys.argv[1:])
repos = yaml.safe_load(manifest.read_text())["repositories"]


def fail(message):
    sys.exit(f"ERROR: {message}")


def git(repo, *args):
    try:
        return subprocess.check_output(["git", "-C", str(repo), *args])
    except subprocess.CalledProcessError:
        fail(f"Git check failed in {repo}")


def canonical_url(url):
    return url.rstrip("/").removesuffix(".git")


# Validate both repositories before changing the vendor file.
patch_file = None
patched = None
for name, spec in repos.items():
    repo = src / name
    if not repo.is_dir() or pathlib.Path(git(repo, "rev-parse", "--show-toplevel").decode().strip()).resolve() != repo.resolve():
        fail(f"Not an independent Git checkout: {repo}")
    actual = git(repo, "rev-parse", "HEAD").decode().strip()
    if actual != spec["version"]:
        fail(f"{name} is at {actual}, expected {spec['version']}. "
             "Preserve your work and move the old checkout aside before rerunning.")
    origin = git(repo, "remote", "get-url", "origin").decode().strip()
    if canonical_url(origin) != canonical_url(spec["url"]):
        fail(f"Unexpected origin for {name}: {origin}")
    status = git(repo, "status", "--porcelain", "--untracked-files=normal").decode().splitlines()
    if name != "mujoco_vendor":
        if status:
            fail(f"Unexpected local changes in {repo}; refusing to overwrite them.")
        continue
    if status not in ([], [" M CMakeLists.txt"]):
        fail(f"Unexpected local changes in {repo}; refusing to overwrite them.")
    patch_file = repo / "CMakeLists.txt"
    original = git(repo, "show", "HEAD:CMakeLists.txt")
    old = b'set(MUJOCO_VERSION "4.0.0")'
    new = b'set(MUJOCO_VERSION "4.0.1")'
    lines = original.splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if line.rstrip(b"\r\n") == old]
    if len(matches) != 1:
        fail("Pinned vendor no longer contains exactly one expected version setting; review the patch.")
    i = matches[0]
    lines[i] = lines[i].replace(old, new, 1)
    patched = b"".join(lines)
    if patch_file.read_bytes() not in (original, patched):
        fail(f"Unexpected edits in {patch_file}; refusing to overwrite them.")

if patch_file is None or patched is None:
    fail("Missing mujoco_vendor in dependency manifest.")
if patch_file.read_bytes() != patched:
    patch_file.write_bytes(patched)
if patch_file.read_bytes() != patched:
    fail("MuJoCo 4.0.1 version patch verification failed.")
print("Pinned Git revisions verified; vendor configured for MuJoCo 4.0.1.")
PY

# Old vendor plugins can load an incompatible second MuJoCo library.
# Never delete existing build/install directories automatically.
if [[ -d "$MUJOCO_WS/install" ]]; then
    stale="$(find "$MUJOCO_WS/install" \( -name 'libmujoco.so.3*' -o -name 'libmujoco.so.4.0.0' -o -name 'libelasticity.so' \) -print -quit)"
    [[ -z "$stale" ]] || fail "Old MuJoCo artifact found: $stale. Move the overlay's build/ and install/ directories aside, then rerun."
fi

# ------------------------------------------------------------
# Resolve dependencies and build the MuJoCo overlay
# ------------------------------------------------------------

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update

cd "$MUJOCO_WS"
rosdep install --from-paths src --ignore-src --rosdistro humble -y
check_ros_versions

# Probe the actual CMake exports and version header before compiling.
# Minimum Debian versions alone cannot detect broken or shadowed installs.
(
    probe_dir="$(mktemp -d)"
    trap 'rm -rf -- "$probe_dir"' EXIT
    cat > "$probe_dir/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(hsky_mujoco_dependency_check LANGUAGES C CXX)
find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(transmission_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)
foreach(dep hardware_interface controller_manager transmission_interface)
  if(NOT TARGET ${dep}::${dep})
    message(FATAL_ERROR "Missing ${dep}::${dep}; update the Humble ros2_control packages.")
  endif()
endforeach()
add_executable(version_header_check main.cpp)
target_link_libraries(version_header_check PRIVATE ament_index_cpp::ament_index_cpp)
CMAKE
    cat > "$probe_dir/main.cpp" <<'CPP'
#include <ament_index_cpp/version.h>
int main() { return 0; }
CPP
    cmake -S "$probe_dir" -B "$probe_dir/build" && \
        cmake --build "$probe_dir/build"
) || fail "ROS CMake compatibility check failed. Verify the Humble package versions and the sourced environment."

echo "MuJoCo ROS 2 dependency versions and CMake interfaces verified."
colcon build \
    --packages-up-to mujoco_vendor mujoco_ros2_control mujoco_ros2_control_msgs \
        mujoco_ros2_control_plugins mujoco_3d_lidar \
    --cmake-clean-cache \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

[[ -f "$MUJOCO_WS/install/local_setup.bash" ]] || fail "Missing overlay setup file after build."

# ------------------------------------------------------------
# Success / next steps
# ------------------------------------------------------------

cat <<NEXT

MuJoCo overlay build completed successfully: $MUJOCO_WS

Next, in a fresh terminal, build the Husky MuJoCo packages:
  cd "$HUSKY_ROOT"
  bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --with-pick-place
  # For both simulators, run script 02 for Fortress and use --backend all.

Use fresh build/install directories if ROS libraries or generated interfaces changed.
For runtime setup, source Humble, mujoco4_ws/install/local_setup.bash,
and ros2_ws/install/mujoco/local_setup.bash (or install/all) in that order.
NEXT
