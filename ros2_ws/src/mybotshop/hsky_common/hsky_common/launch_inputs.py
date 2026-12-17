"""File arguments, platform profiles and namespaced RViz layouts for Husky launches."""

from pathlib import Path
from shlex import quote
from tempfile import NamedTemporaryFile

from ament_index_python import packages
from launch.substitutions import LaunchConfiguration, LaunchLogDir
import yaml


def relative_robot_namespace(value: str) -> str:
    """Keep the robot under its parent launch namespace, with or without a leading slash."""
    from rclpy.exceptions import InvalidNamespaceException
    from rclpy.validate_namespace import validate_namespace

    relative = value.strip('/')
    try:
        validate_namespace('/' + relative)
    except InvalidNamespaceException as error:
        raise RuntimeError(f'Invalid robot namespace {value!r}: {error}') from error
    return relative


def read_launch_profile(path: str | Path) -> dict[str, str]:
    """Convert YAML scalars to the strings expected by ROS launch arguments."""
    with Path(path).open(encoding='utf-8') as stream:
        values = yaml.safe_load(stream)
    if not isinstance(values, dict):
        raise RuntimeError(f'Launch profile must be a YAML mapping: {path}')

    arguments = {}
    for name, value in values.items():
        if not isinstance(name, str) or not name:
            raise RuntimeError(f'Launch profile argument names must be nonempty strings: {path}')
        if not isinstance(value, (str, int, float, bool)):
            raise RuntimeError(f'Launch profile argument {name!r} must be a scalar: {path}')
        if isinstance(value, bool):
            value = 'true' if value else 'false'
        arguments[name] = str(value)
    return arguments


def resolve_platform_file(value: str, argument: str) -> str:
    """Resolve one selected launch file. Ordinary relative paths use the launch CWD."""
    if not value:
        raise RuntimeError(f'{argument} must name a file; got {value!r}')
    try:
        if value.startswith('package:'):
            if not value.startswith('package://'):
                raise RuntimeError(f'{argument}: invalid package URI {value!r}')
            package, _, relative = value.removeprefix('package://').partition('/')
            if not package or not relative or Path(relative).is_absolute():
                raise RuntimeError(f'{argument}: invalid package URI {value!r}')
            path = Path(packages.get_package_share_directory(package)) / relative
        else:
            path = Path(value).expanduser()
        path = path.resolve()
    except (OSError, packages.PackageNotFoundError, ValueError) as error:
        raise RuntimeError(f'{argument}: cannot resolve {value!r}: {error}') from error
    if not path.is_file():
        raise RuntimeError(f'{argument}: expected a file at {path} (from {value!r})')
    return str(path)


def research_world_share() -> Path | None:
    """Keep explicit world paths usable without the optional paired world catalog."""
    try:
        return Path(packages.get_package_share_directory('hsky_worlds'))
    except packages.PackageNotFoundError:
        return None


def resolve_world_alias(value: str, backend: str) -> str:
    """Resolve bare research aliases only; preserve existing file/URI arguments."""
    if backend not in ('gazebo', 'mujoco'):
        raise ValueError(f'Unsupported world backend {backend!r}')
    if not value or not value.isidentifier() or Path(value).is_file():
        return value
    share = research_world_share()
    if share is None:
        return value
    relative = 'gazebo/worlds' if backend == 'gazebo' else 'mujoco/scenes'
    suffix = '.sdf' if backend == 'gazebo' else '.xml'
    path = share / relative / (value + suffix)
    return str(path) if path.is_file() else value


class PlatformFile(LaunchConfiguration):
    """Resolve an effective Launch argument only when an action consumes it."""

    def __init__(self, argument, *, quote_for_command=False):
        super().__init__(argument)
        self.argument = argument
        self.quote_for_command = quote_for_command

    def perform(self, context):
        path = resolve_platform_file(super().perform(context), self.argument)
        return quote(path) if self.quote_for_command else path


def rviz_config(context, view: Path, namespace: str) -> Path:
    """Humble stores the Move Group namespace inside the MotionPlanning display."""
    settings = yaml.safe_load(view.read_text(encoding='utf-8'))
    changed = False
    for display in settings['Visualization Manager']['Displays']:
        if display['Class'] == 'moveit_rviz_plugin/MotionPlanning' and display.get('Move Group Namespace') != namespace:
            display['Move Group Namespace'] = namespace
            changed = True
    if not changed:
        return view
    # Keep the original layout usable for other robots in this launch.
    with NamedTemporaryFile(mode='w', dir=LaunchLogDir().perform(context),
                            prefix='robot-', suffix='.rviz', delete=False) as resolved:
        yaml.safe_dump(settings, resolved, sort_keys=False)
        return Path(resolved.name)
