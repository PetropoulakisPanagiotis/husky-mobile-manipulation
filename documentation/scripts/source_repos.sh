#!/usr/bin/env bash
# Source this file in the current Bash terminal, not as a subprocess.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    printf 'Usage: source %s --backend gazebo|mujoco|all [--with-mola] [--with-navigation]\n' "$0" >&2
    exit 1
fi

_husky_source_workspace() {
    local root humble="/opt/ros/humble" backend="" with_mola=false with_navigation=false
    local usage='source documentation/scripts/source_repos.sh --backend gazebo|mujoco|all [--with-mola] [--with-navigation]'
    local -a installs=() targets=() setups=() prefixes=()
    local variable prefix install setup allowed
    root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)" || return 1

    while (( $# )); do
        case "$1" in
            --backend)
                [[ -z "$backend" && $# -ge 2 ]] || { echo "$usage" >&2; return 2; }
                backend="$2"; shift 2
                case "$backend" in gazebo|mujoco|all) ;; *) echo "$usage" >&2; return 2;; esac ;;
            --with-mola) with_mola=true; shift ;;
            --with-navigation) with_navigation=true; with_mola=true; shift ;;
            -h|--help) echo "$usage"; return 0 ;;
            *) echo "$usage" >&2; return 2 ;;
        esac
    done

    if [[ -z "$backend" ]]; then echo "$usage" >&2; return 2; fi
    if [[ -n "${CONDA_PREFIX:-}" || ( -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ) ]]; then
        echo 'ERROR: Use a fresh Bash terminal without Conda or another ROS distribution.' >&2
        return 1
    fi
    if [[ "$backend" == mujoco || "$backend" == all ]]; then
        installs+=("$root/mujoco4_ws/install")
        targets+=("mujoco_vendor mujoco_ros2_control mujoco_ros2_control_msgs mujoco_ros2_control_plugins mujoco_3d_lidar")
    fi
    installs+=("$root/ros2_ws/install/$backend")
    case "$backend" in
        all) targets+=("hsky_gazebo hsky_mujoco") ;;
        *) targets+=("hsky_$backend") ;;
    esac
    if $with_mola; then
        installs+=("$root/ros2_ws/src/autonomy/mola/install")
        targets+=("mola_lidar_odometry")
    fi
    if $with_navigation; then
        installs+=("$root/ros2_ws/src/autonomy/navigation_demo/install/$backend")
        targets+=("navigation_demo simple_astar_planner husky_state_lattice_planner octomap_server")
    fi
    setups=("$humble/setup.bash")
    for install in "${installs[@]}"; do setups+=("$install/local_setup.bash"); done

    # Reject a different platform/underlay instead of silently mixing installs.
    # Re-sourcing the same requested stack is allowed. A fresh shell is still
    # needed when changing modes or removing an optional overlay.
    for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
        IFS=: read -r -a prefixes <<< "${!variable:-}"
        for prefix in "${prefixes[@]}"; do
            case "$prefix" in ''|"$humble"|"$humble"/*) continue ;; esac
            allowed=false
            for install in "${installs[@]}"; do
                case "$prefix" in "$install"|"$install"/*) allowed=true; break ;; esac
            done
            if ! $allowed; then
                printf 'ERROR: %s contains %s. Open a fresh Humble-only terminal.\n' "$variable" "$prefix" >&2
                return 1
            fi
        done
    done

    # Check every required setup before changing the current environment.
    for setup in "${setups[@]}"; do
        if [[ ! -f "$setup" ]]; then
            printf 'ERROR: Missing workspace setup: %s\nSee documentation/installation_scripts/README.md and the navigation build guide.\n' "$setup" >&2
            return 1
        fi
    done
    # Humble and colcon read optional variables. Restore shell options on every return.
    local -
    set +u
    for setup in "${setups[@]}"; do source "$setup" || return; done

    # Check the final search order once, including packages shadowed by later overlays.
    python3 - "${installs[@]}" -- "${targets[@]}" <<'PY' || return 1
from pathlib import Path
import sys

try:
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
except ImportError as exc:
    sys.exit(f'ERROR: Cannot read the ROS package index. {exc}')

split = sys.argv.index('--')
for root, names in zip(sys.argv[1:split], sys.argv[split + 1:], strict=True):
    install = Path(root).resolve()
    for name in names.split():
        try:
            prefix = Path(get_package_prefix(name)).resolve()
        except (PackageNotFoundError, OSError):
            sys.exit(f'ERROR: Missing {name} from {install}. Rebuild the selected workspace.')
        if prefix not in (install, install / name):
            sys.exit(f'ERROR: Expected {name} in {install}, found it in {prefix}.')
        manifest = prefix / 'share' / name / 'package.xml'
        if not manifest.is_file():
            sys.exit(f'ERROR: Incomplete installation. Missing {manifest}.')
PY
    printf 'Husky environment: %s (MOLA=%s, navigation=%s)\n' "$backend" "$with_mola" "$with_navigation"
}

_husky_source_workspace "$@"
