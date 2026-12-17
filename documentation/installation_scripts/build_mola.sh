#!/usr/bin/env bash
# Build the isolated MOLA overlay for the Husky simulation on Jammy.
set -eo pipefail
usage="Usage: bash $0 [--install-deps]"
case "${1:-}" in
    --help|-h) echo "$usage"; exit 0 ;;
    --install-deps) install_deps=true ;;
    '') install_deps=false ;;
    *) echo "$usage" >&2; exit 2 ;;
esac
(( $# <= 1 )) || { echo "$usage" >&2; exit 2; }
fail() { echo "ERROR: $*" >&2; exit 1; }

source /etc/os-release
[[ $ID == ubuntu && $VERSION_CODENAME == jammy ]] || fail "Expected Ubuntu 22.04."
(( EUID != 0 )) || fail "Run as a normal user."
[[ -z ${CONDA_PREFIX:-} && ${ROS_DISTRO:-humble} == humble ]] || fail "Use a clean Humble shell."
for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
    IFS=: read -r -a prefixes <<< "${!variable:-}"
    for path in "${prefixes[@]}"; do
        case "$path" in ''|/opt/ros/humble|/opt/ros/humble/*) ;;
            *) fail "$variable contains an overlay. Open a clean shell." ;;
        esac
    done
done
source /opt/ros/humble/setup.bash
set -u
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../ros2_ws/src/autonomy/mola"

# MRPT 2 wrapper release. Jammy build timestamps differ by package and architecture.
release=2.15.21-2jammy
libs=(base math poses opengl obs maps gui slam hwdrivers tclap)
bridge=mrpt_ros_bridge
revision=03e471b0be74aebfb6761c254e94e8c5fbfe00fe  # mrpt_libros_bridge 3.5.3
paths=(src "$bridge/ros2bridge")
# Optional offline dataset readers now bring in binary MOLA and MRPT 3.
skip=(mola_test_datasets mrpt_libros_bridge mola_input_kitti_dataset
      mola_input_kitti360_dataset mola_input_mulran_dataset mola_input_paris_luco_dataset)
for lib in "${libs[@]}"; do skip+=("mrpt_lib$lib"); done

check_underlay() {
    local packages name state version
    packages=$(dpkg-query -W -f='${Package} ${db:Status-Status} ${Version}\n')
    while read -r name state version; do
        [[ $state == installed ]] || continue
        case "$name" in
            ros-humble-mrpt-libros-bridge|ros-humble-mrpt-core|ros-humble-mrpt-maps|\
            ros-humble-mrpt-obs|ros-humble-mola-*|ros-humble-mp2p-icp*|libmrpt-*-dev|libmrpt-dev)
                fail "Found $name $version. Use a clean Humble underlay. See mola_build.md." ;;
        esac
    done <<< "$packages"
}
check_underlay

if $install_deps; then
    sudo apt-get update
    pins=()
    for lib in "${libs[@]}"; do
        pkg="ros-humble-mrpt-lib$lib"
        version=$(apt-cache madison "$pkg" | awk -v rev="$release" '
            $3 == rev || index($3, rev ".") == 1 {if (!found++) print $3}')
        [[ -n $version ]] || fail "No $release build of $pkg in APT. Check the Humble repository."
        pins+=("$pkg=$version")
    done
    if [[ ! -e $bridge ]]; then
        git clone --no-checkout https://github.com/MRPT/mrpt_ros_bridge.git "$bridge"
        git -C "$bridge" checkout --detach "$revision"
    fi
fi
[[ -d $bridge/.git ]] || fail "Missing bridge checkout. Run with --install-deps."
head_sha=$(git -C "$bridge" rev-parse HEAD)
changes=$(git -C "$bridge" status --porcelain --untracked-files=all)
[[ $head_sha == "$revision" && -z $changes ]] ||
    fail "Expected clean $bridge at $revision. Preserve local changes and move it aside before reinstalling."

if $install_deps; then
    sudo apt-get --no-remove install -y "${pins[@]}" ros-humble-gtsam
    rosdep update
    rosdep install --from-paths "${paths[@]}" --ignore-src --rosdistro humble \
        --skip-keys "${skip[*]}" -y
    check_underlay
fi
for lib in "${libs[@]}"; do
    pkg="ros-humble-mrpt-lib$lib"
    actual=$(dpkg-query -W -f='${db:Status-Status} ${Version}' "$pkg" 2>/dev/null || true)
    [[ $actual == "installed $release" || $actual == "installed $release."* ]] ||
        fail "$pkg requires $release, found '${actual:-missing}'. Run with --install-deps."
    echo "$pkg $actual"
done

colcon build --base-paths "${paths[@]}" --symlink-install --cmake-clean-cache \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
set +u
source install/local_setup.bash
set -u
# CMake can skip a plugin while colcon still reports a successful configuration.
for module in mola_bridge_ros2 mola_input_rosbag2; do
    plugin="install/$module/lib/lib$module.so"
    [[ -f $plugin ]] || fail "Missing $plugin."
    links=$(ldd "$plugin")
    [[ $links != *"not found"* ]] || fail "Unresolved libraries in $plugin: $links"
    [[ $links == *"libmrpt_libros_bridge.so => $PWD/install/mrpt_libros_bridge/lib/"* ]] ||
        fail "$plugin did not resolve the local bridge: $links"
    [[ $links == *"libmrpt-maps.so."* ]] || fail "Missing MRPT maps in $plugin."
    while read -r library arrow location rest; do
        # MRPT 3 switched the component separator from '-' to '_'.
        [[ $library != libmrpt_*.so.3* ]] || fail "$plugin resolved unexpected $library at $location."
        [[ $library == libmrpt-*.so* ]] || continue
        [[ $location == /opt/ros/humble/* && $library == *.so.2.15 ]] ||
            fail "$plugin resolved unexpected $library at $location."
    done <<< "$links"
done
echo "Verified MOLA plugin linkage with MRPT $release and bridge $revision."
