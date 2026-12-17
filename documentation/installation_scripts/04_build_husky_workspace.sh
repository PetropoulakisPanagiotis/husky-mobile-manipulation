#!/usr/bin/env bash
set -euo pipefail

# ------------------------------------------------------------
# Husky workspace
# ------------------------------------------------------------

HUSKY_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ROS_WS="$HUSKY_ROOT/ros2_ws"

backend=''
with_pick_place=false
with_navigation=false
run_tests=false
plan=false
usage() {
    echo "Usage: $0 --backend gazebo|mujoco|all [--with-pick-place] [--with-navigation] [--test|--plan]"
}
while (( $# )); do
    case "$1" in
        --backend)
            [[ -z "$backend" && $# -ge 2 ]] || { usage >&2; exit 2; }
            backend="$2"; shift 2
            case "$backend" in gazebo|mujoco|all) ;; *) usage >&2; exit 2;; esac ;;
        --with-pick-place) with_pick_place=true; shift ;;
        --with-navigation) with_navigation=true; shift ;;
        --test) run_tests=true; shift ;;
        --plan) plan=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if $plan && $run_tests; then
    echo "ERROR: --plan and --test are mutually exclusive." >&2
    exit 2
fi
if [[ -z "$backend" ]]; then
    usage >&2; exit 2
fi

if (( EUID == 0 )); then
    echo "ERROR: Run this script as a normal user, not with sudo."
    echo "The script will request sudo only where needed."
    exit 1
fi

if [[ -n "${CONDA_PREFIX:-}" ]]; then
    echo "ERROR: Conda is active:"
    echo "  $CONDA_PREFIX"
    echo
    echo "Run:"
    echo "  conda deactivate"
    echo
    echo "Then run this script again."
    exit 1
fi

if [[ ! -d "$ROS_WS" ]]; then
    echo "ERROR: ROS 2 workspace not found:"
    echo "  $ROS_WS"
    exit 1
fi

if [[ ! -d "$ROS_WS/src" ]]; then
    echo "ERROR: Workspace source directory not found:"
    echo "  $ROS_WS/src"
    exit 1
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: ROS 2 Humble was not found at:"
    echo "  /opt/ros/humble"
    exit 1
fi

# Reject inherited libraries or plugins from another workspace.
for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
    IFS=: read -r -a prefixes <<< "${!variable:-}"
    for prefix in "${prefixes[@]}"; do
        case "$prefix" in ''|/opt/ros/humble|/opt/ros/humble/*) ;; *)
            echo "ERROR: $variable contains $prefix. Use a fresh Humble-only terminal." >&2
            exit 1 ;;
        esac
    done
done
export HSKY_ENABLE_GAZEBO=0 HSKY_ENABLE_MUJOCO=0
case "$backend" in
    gazebo) export HSKY_ENABLE_GAZEBO=1; targets=(hsky_gazebo) ;;
    mujoco) export HSKY_ENABLE_MUJOCO=1; targets=(hsky_mujoco) ;;
    all) export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=1; targets=(hsky_gazebo hsky_mujoco) ;;
esac

# ------------------------------------------------------------
# ROS 2 environment
# ------------------------------------------------------------

set +u
source /opt/ros/humble/setup.bash
set -u

if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
    echo "ERROR: ROS 2 Humble environment was not loaded correctly."
    echo "ROS_DISTRO=${ROS_DISTRO:-not set}"
    exit 1
fi

cd "$ROS_WS"

echo
echo "Workspace:        $ROS_WS"
echo "ROS distribution: $ROS_DISTRO"

if ! python3 -c 'from launch.substitutions import LaunchLogDir'; then
    echo "ERROR: ROS Humble launch >= 1.0.13 is required. Run script 03 for this backend." >&2
    exit 1
fi
source_local() {
    [[ -f "$1/local_setup.bash" ]] || { echo "ERROR: missing overlay $1/local_setup.bash" >&2; exit 1; }
    set +u
    source "$1/local_setup.bash"
    set -u
}
# A partial build can leave local_setup.bash without all required packages.
# Accept either a merged install or the package's own isolated install.
require_packages() {
    local install="$1" package prefix
    shift
    for package in "$@"; do
        if ! prefix=$(ros2 pkg prefix "$package") ||
           [[ "$prefix" != "$install" && "$prefix" != "$install/$package" ]]; then
            echo "ERROR: expected $package in $install. Rebuild that workspace first." >&2
            exit 1
        fi
    done
}
if [[ "$HSKY_ENABLE_MUJOCO" == 1 ]]; then
    MUJOCO_INSTALL="$HUSKY_ROOT/mujoco4_ws/install"
    if [[ ! -f "$MUJOCO_INSTALL/local_setup.bash" ]]; then
        echo "ERROR: run documentation/installation_scripts/05_install_mujoco4.sh first." >&2
        exit 1
    fi
    source_local "$MUJOCO_INSTALL"
    require_packages "$MUJOCO_INSTALL" mujoco_vendor mujoco_ros2_control \
        mujoco_ros2_control_msgs mujoco_ros2_control_plugins mujoco_3d_lidar
fi
NAV_ROOT="$ROS_WS/src/autonomy"
NAV_WS="$NAV_ROOT/navigation_demo"
if $with_navigation && [[ ! -f "$NAV_ROOT/mola/install/local_setup.bash" ]]; then
    echo "ERROR: build the MOLA overlay first (see $NAV_ROOT/mola/mola_build.md)." >&2
    exit 1
fi
if $plan && $with_navigation && [[ ! -f "$ROS_WS/install/$backend/local_setup.bash" ]]; then
    echo "ERROR: --plan --with-navigation requires $ROS_WS/install/$backend/local_setup.bash. Build the platform first." >&2
    exit 1
fi
if ! $plan; then
    if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then sudo rosdep init; fi
    rosdep update
fi

# Select paths from the same colcon dependency closure used for build/test.
# Explicit base paths bypass the autonomy parent ignore only in its own workspace.
build_selected() {
    local workspace="$1"; shift
    local -a selection=("$@") paths=() names=()
    local selected_paths selected_names name target
    cd "$workspace"
    selected_names=$(colcon --log-base "log/$backend" list "${selection[@]}" --build-base "build/$backend" --names-only)
    selected_paths=$(colcon --log-base "log/$backend" list "${selection[@]}" --build-base "build/$backend" --paths-only)
    [[ -n "$selected_names" && -n "$selected_paths" ]] || { echo "ERROR: empty package closure" >&2; exit 1; }
    mapfile -t names <<< "$selected_names"
    mapfile -t paths <<< "$selected_paths"
    # Never accept an ignored/missing requested target or a disabled platform.
    for target in "${requested[@]}"; do
        if ! printf '%s\n' "${names[@]}" | grep -Fxq "$target"; then
            echo "ERROR: requested package $target was not discovered" >&2; exit 1
        fi
    done
    for name in "${names[@]}"; do
        case "$name" in
            hsky_gazebo) [[ "$HSKY_ENABLE_GAZEBO" == 1 ]] || { echo "ERROR: disabled Gazebo dependency $name" >&2; exit 1; } ;;
            hsky_mujoco) [[ "$HSKY_ENABLE_MUJOCO" == 1 ]] || { echo "ERROR: disabled MuJoCo dependency $name" >&2; exit 1; } ;;
        esac
    done
    echo "Selected packages ($workspace, backend=$backend):"
    printf '  %s\n' "${names[@]}"
    local -a dep_args=(--from-paths "${paths[@]}" --ignore-src --rosdistro humble)
    # rosdep resolves conditional manifest dependencies using the same flags.
    if $plan; then
        rosdep keys "${dep_args[@]}"
        rosdep install "${dep_args[@]}" --simulate
        return
    fi
    rosdep install "${dep_args[@]}" -y
    colcon --log-base "log/$backend" build "${selection[@]}" \
        --build-base "build/$backend" --install-base "install/$backend" \
        --symlink-install --cmake-force-configure \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
    if $run_tests; then
        local test_status=0 report_status=0 results
        source_local "$workspace/install/$backend"
        # Keep each workspace and run separate, including optional package selections.
        mkdir -p "$workspace/log/$backend"
        results=$(mktemp -d "$workspace/log/$backend/test-results.XXXXXXXX")
        echo "Test results: $results"
        colcon --log-base "log/$backend" test "${selection[@]}" \
            --build-base "build/$backend" --install-base "install/$backend" \
            --test-result-base "$results" --return-code-on-test-failure || test_status=$?
        colcon --log-base "log/$backend" test-result --test-result-base "$results" --verbose || report_status=$?
        # Keep the original test failure even when generating the report also fails.
        if (( test_status != 0 )); then return "$test_status"; fi
        return "$report_status"
    fi
}
echo "Backend: $backend (Gazebo=$HSKY_ENABLE_GAZEBO, MuJoCo=$HSKY_ENABLE_MUJOCO)"
requested=("${targets[@]}")
if $with_pick_place; then requested+=(hsky_pick_place); fi
build_selected "$ROS_WS" --base-paths src --packages-up-to "${requested[@]}"
if $with_navigation; then
    platform_install="$ROS_WS/install/$backend"
    source_local "$platform_install"
    require_packages "$platform_install" "${targets[@]}"
    source_local "$NAV_ROOT/mola/install"
    require_packages "$NAV_ROOT/mola/install" mola_lidar_odometry
    requested=(navigation_demo simple_astar_planner husky_state_lattice_planner octomap_server)
    build_selected "$NAV_WS" --base-paths src ../simple_astar_planner/src \
        ../husky_state_lattice_planner ../octomap_mapping-ros2 \
        --packages-up-to "${requested[@]}"
fi
if ! $plan; then
    echo "Build complete. In each fresh runtime terminal:"
    echo "  source /opt/ros/humble/setup.bash"
    if [[ "$HSKY_ENABLE_MUJOCO" == 1 ]]; then echo "  source \"$MUJOCO_INSTALL/local_setup.bash\""; fi
    echo "  source \"$ROS_WS/install/$backend/local_setup.bash\""
    if $with_navigation; then
        echo "  source \"$NAV_ROOT/mola/install/local_setup.bash\""
        echo "  source \"$NAV_WS/install/$backend/local_setup.bash\""
    fi
fi
