"""Read MuJoCo worlds and assemble reusable robot assets with the selected scene."""

import fcntl
import hashlib
import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from typing import NamedTuple
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file, resolve_world_alias


DEFAULT_SPAWN = (0.0, 0.0, 0.145, 0.0)


def parse_spawn(values):
    """Finite world x/y/z (m) and yaw (rad) of the free-joint body."""
    pose = []
    for name in ('x', 'y', 'z', 'yaw'):
        try:
            value = float(values[name])
        except (TypeError, ValueError) as error:
            raise ValueError(f'{name} must be finite') from error
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        pose.append(value if value != 0.0 else 0.0)
    return tuple(pose)


def parse_lidar_noise(values):
    """Finite nonnegative Gaussian sigma (m) and unsigned 32-bit seed."""
    try:
        sigma = float(values['lidar_noise_stddev'])
    except (TypeError, ValueError) as error:
        raise ValueError('lidar_noise_stddev must be finite and nonnegative') from error
    if not math.isfinite(sigma) or sigma < 0.0:
        raise ValueError('lidar_noise_stddev must be finite and nonnegative')
    try:
        seed = int(str(values['lidar_noise_seed']), 10)
    except (TypeError, ValueError) as error:
        raise ValueError('lidar_noise_seed must be an integer in [0, 4294967295]') from error
    if not 0 <= seed <= 0xffffffff:
        raise ValueError('lidar_noise_seed must be an integer in [0, 4294967295]')
    return sigma, seed


LIDAR_TOPICS = {
    'ouster': ('os_lidar', 'sensors/lidar/ouster/points_raw'),
    'hokuyo': ('front_hokuyo_link', 'sensors/lidar/hokuyo/scan_raw'),
}


class _LidarBackend(NamedTuple):
    sensor_plugin: str
    sensor_file: str
    ros_instance: str
    ros_publisher: str


LIDAR_BACKENDS = {
    'gpu': _LidarBackend('hsky.sensor.gpu_lidar', 'lidars_gpu.xml',
                         'gpu_lidars', 'hsky_mujoco/GpuLidarPublisher'),
    'cpu': _LidarBackend('mujoco.plugin.lidar', 'lidars.xml',
                         'lidars', 'mujoco_ros2_control_plugins/Mujoco3dLidarPlugin'),
}


class World(NamedTuple):
    path: Path
    is_fragment: bool
    pick_plugin: str
    arm_profile: str
    lidars: dict[str, str]


def read_world(value: str, package_dir: Path) -> World:
    """Read included XML as well as the root so fixtures can request plugins."""
    if value in ('', 'ground', 'tabletop', 'cafe', 'cafe_pick_place'):
        path = package_dir / 'worlds' / ((value or 'ground') + '.xml')
    else:
        path = Path(resolve_platform_file(resolve_world_alias(value, 'mujoco'), 'world'))
    # The simulation also accepts precompiled standalone models.
    if path.suffix == '.mjb':
        return World(path, False, '', '', {})
    is_fragment = False
    documents = [path]
    visited = set()
    options = {}
    lidar_instances = {}
    declared_sensors = []
    while documents:
        current = documents.pop()
        if current in visited:
            continue
        visited.add(current)
        try:
            root = ET.parse(current).getroot()
        except (OSError, ET.ParseError) as error:
            raise RuntimeError(f'Cannot read MuJoCo world XML {current}: {error}') from error
        if current == path:
            is_fragment = root.tag == 'mujocoinclude'
        for plugin in root.findall('.//extension/plugin'):
            for instance in plugin.findall('instance'):
                lidar_instances[instance.get('name')] = plugin.get('plugin')
        declared_sensors.extend(root.findall('.//sensor/plugin'))
        for item in root.iter('text'):
            name = item.get('name')
            if name in ('hsky_pick_scene_plugin', 'hsky_arm_profile'):
                if name in options:
                    raise RuntimeError(f'MuJoCo world {path} declares {name} twice')
                if not item.get('data'):
                    raise RuntimeError(f'MuJoCo world setting {name} has no data in {current}')
                options[name] = item.attrib['data']
        for include in root.iter('include'):
            filename = include.get('file')
            if not filename:
                raise RuntimeError(f'MJCF include is missing a filename in {current}')
            # MuJoCo searches the main file's directory before the including file's.
            target = path.parent / filename
            if not target.is_file():
                target = current.parent / filename
            documents.append(target.resolve())
    backend_by_plugin = {driver.sensor_plugin: name for name, driver in LIDAR_BACKENDS.items()}
    lidars = {}
    for sensor in declared_sensors:
        plugin = sensor.get('plugin') or lidar_instances.get(sensor.get('instance'))
        if sensor.get('name') in LIDAR_TOPICS and plugin in backend_by_plugin:
            lidars[sensor.get('name')] = backend_by_plugin[plugin]
    return World(path, is_fragment, options.get('hsky_pick_scene_plugin', ''),
                  options.get('hsky_arm_profile', ''), lidars)


def _robot_inputs(urdf, source_dir, generator, arm_profile, spawn):
    # Hash the expanded model and the actual mesh contents from this overlay.
    # Absolute input paths also let a temporary URDF resolve relative mesh URIs.
    sources = {}
    for mesh in urdf.findall('./link/*/geometry/mesh'):
        filename = mesh.attrib['filename']
        if filename not in sources:
            if filename.startswith('package://'):
                source = Path(resolve_platform_file(filename, 'mesh'))
            else:
                source = (source_dir / filename.removeprefix('file://')).resolve(strict=True)
            sources[filename] = source
        mesh.set('filename', str(sources[filename]))

    xml = ET.tostring(urdf, encoding='utf-8')
    digest = hashlib.sha256(xml)
    digest.update(arm_profile.encode())
    digest.update(repr(spawn).encode())
    tire_contact = Path(get_package_share_directory('hsky_mujoco')) / 'config/tire_contact.xml'
    for path in [generator, tire_contact, *sorted(set(sources.values()))]:
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    # Other mesh formats may reference sidecar files outside the URDF.
    reusable = all(path.suffix.lower() in ('.stl', '.msh') for path in sources.values())
    return xml, digest.hexdigest(), reusable


def compose_scene(robot, source_dir, world, arm_profile, sensors_file=None, spawn=DEFAULT_SPAWN):
    """Return the MJCF path and any temporary assets to retain until shutdown."""
    generator = Path(get_package_prefix('hsky_mujoco')) / 'lib/hsky_mujoco/generate_scene'
    if not generator.is_file():
        raise RuntimeError('Build hsky_mujoco with HSKY_ENABLE_MUJOCO=1 to compose a robot and world')
    if arm_profile not in ('', 'precise'):
        raise RuntimeError(f'Unsupported hsky_arm_profile {arm_profile!r} in {world}')
    urdf, key, reusable = _robot_inputs(robot, source_dir, generator, arm_profile, spawn)
    temporary = None
    if reusable:
        cache = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'hsky_mujoco'
        cache.mkdir(parents=True, exist_ok=True)
    else:
        temporary = TemporaryDirectory(prefix='hsky-mujoco-')
        cache = Path(temporary.name)

    robot_dir = cache / key
    robot_file = robot_dir / 'robot.xml'
    # The wrapper refers to the original world so edits and relative includes
    # are picked up directly. World-only changes do not rebuild the robot.
    scene_inputs = [key.encode(), os.fsencode(world)]
    if sensors_file is not None:
        scene_inputs.append(os.fsencode(sensors_file))
    world_key = hashlib.sha256(b'\0'.join(scene_inputs)).hexdigest()
    # MuJoCo looks in the root XML directory first for relative filenames.
    # Keep it free of robot assets that could shadow a custom world's assets.
    scene = cache / 'scenes' / f'{world_key}.xml'
    with (cache / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not robot_file.is_file():
            with TemporaryDirectory(dir=cache) as scratch:
                staging = Path(scratch) / 'robot'
                staging.mkdir()
                input_file = Path(scratch) / 'input.urdf'
                input_file.write_bytes(urdf)
                command = [str(generator), str(input_file), str(staging / robot_file.name)]
                if spawn != DEFAULT_SPAWN:
                    command.extend(['--spawn', *(repr(value) for value in spawn)])
                if arm_profile == 'precise':
                    command.append('--precise-arm')
                subprocess.run(command, check=True)
                # Publish the compiled XML and its assets together.
                staging.rename(robot_dir)
        if not scene.is_file():
            scene.parent.mkdir(exist_ok=True)
            wrapper = ET.Element('mujoco', model='hsky')
            ET.SubElement(wrapper, 'include', file=str(robot_file))
            ET.SubElement(wrapper, 'include', file=str(world))
            if sensors_file is not None:
                ET.SubElement(wrapper, 'include', file=str(sensors_file))
            with TemporaryDirectory(dir=cache) as scratch:
                output = Path(scratch) / 'scene.xml'
                ET.ElementTree(wrapper).write(output, encoding='utf-8')
                output.replace(scene)
    return scene, temporary
