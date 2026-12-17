"""Offline tests for build_mola.sh. No ROS, network, sudo or real checkout needed."""
from pathlib import Path
import subprocess
import tempfile
import unittest


SCRIPT = Path(__file__).with_name('build_mola.sh')
REVISION = '03e471b0be74aebfb6761c254e94e8c5fbfe00fe'
LIBS = 'base math poses opengl obs maps gui slam hwdrivers tclap'.split()
MOCK = r'''#!/bin/bash
set -e
name=${0##*/}
printf '%s %s\n' "$name" "$*" >> "$HOME/calls"
case "$name" in
    apt-cache)
        echo "$2 | 3.8.1-1jammy.1 | mock"
        echo "$2 | 2.15.21-2jammy2.1 | mock"
        if [[ $2 != "$UNAVAILABLE" ]]; then echo "$2 | $VERSION | mock"; fi ;;
    dpkg-query)
        if [[ $3 ]]; then echo "installed $VERSION"; else echo "$UNDERLAY"; fi ;;
    git)
        case "$1 $3" in
            'clone '*) mkdir -p "$4/.git" "$4/ros2bridge" ;;
            '-C rev-parse') echo "$REVISION" ;;
            '-C status') echo "$DIRTY" ;;
            '-C checkout') [[ $5 == "$REVISION" ]] ;;
            *) exit 2 ;;
        esac ;;
    ldd)
        echo "libmrpt_libros_bridge.so => $PWD/install/mrpt_libros_bridge/lib/libmrpt_libros_bridge.so"
        echo "libmrpt-maps.so.2.15 => /opt/ros/humble/lib/libmrpt-maps.so.2.15"
        echo "$EXTRA_LINK" ;;
esac
'''


class MolaBuildTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = root = Path(tmp.name)
        self.script = root / 'documentation/installation_scripts/build_mola.sh'
        self.script.parent.mkdir(parents=True)
        # Substitute the host checks only in the temporary copy.
        script = SCRIPT.read_text().replace('source /etc/os-release', 'ID=ubuntu; VERSION_CODENAME=jammy')
        script = script.replace('(( EUID != 0 ))', 'true').replace('source /opt/ros/humble/setup.bash', ':')
        self.script.write_text(script)
        self.ws = root / 'ros2_ws/src/autonomy/mola'
        (self.ws / 'src').mkdir(parents=True)
        for module in ('mola_bridge_ros2', 'mola_input_rosbag2'):
            plugin = self.ws / 'install' / module / 'lib' / f'lib{module}.so'
            plugin.parent.mkdir(parents=True)
            plugin.touch()
        (self.ws / 'install/local_setup.bash').touch()
        mock = root / 'mock'
        mock.write_text(MOCK)
        mock.chmod(0o755)
        for name in ('sudo', 'apt-get', 'apt-cache', 'dpkg-query', 'git', 'rosdep', 'colcon', 'ldd'):
            (root / name).symlink_to(mock)

    def build(self, *args, **overrides):
        env = dict(HOME=str(self.root), PATH=f'{self.root}:/usr/bin:/bin',
                   REVISION=REVISION, VERSION='2.15.21-2jammy.123')
        log = self.root / 'calls'
        log.write_text('')
        result = subprocess.run(['bash', str(self.script), *args], env=dict(env, **overrides),
                                cwd=self.root, text=True, capture_output=True, timeout=10)
        self.calls = log.read_text().splitlines()
        return result

    def test_pinned_install(self):
        result = self.build('--install-deps')
        self.assertEqual(result.returncode, 0, result.stderr)
        install = next(line for line in self.calls if line.startswith('sudo apt-get ') and 'install' in line)
        self.assertEqual({arg for arg in install.split() if 'mrpt' in arg},
                         {f'ros-humble-mrpt-lib{lib}=2.15.21-2jammy.123' for lib in LIBS})
        self.assertIn(f'git -C mrpt_ros_bridge checkout --detach {REVISION}', self.calls)
        deps = next(line for line in self.calls if line.startswith('rosdep install '))
        self.assertIn('--ignore-src', deps)
        skip = set(deps.split('--skip-keys ')[1].split())
        self.assertTrue({'mrpt_libros_bridge', 'mola_test_datasets', 'mola_input_kitti_dataset',
                         'mola_input_kitti360_dataset', 'mola_input_mulran_dataset',
                         'mola_input_paris_luco_dataset', *('mrpt_lib' + lib for lib in LIBS)} <= skip)
        for command in (deps, next(c for c in self.calls if c.startswith('colcon build '))):
            self.assertIn('mrpt_ros_bridge/ros2bridge', command.split())
        self.assertEqual(sum(c.startswith('ldd ') for c in self.calls), 2)

    def test_missing_pin_stops_before_install(self):
        result = self.build('--install-deps', UNAVAILABLE='ros-humble-mrpt-libslam')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('ros-humble-mrpt-libslam', result.stderr)
        self.assertFalse(any('install' in c or c.startswith('git ') for c in self.calls))

    def test_incompatible_underlay_stops_before_apt(self):
        result = self.build('--install-deps', UNDERLAY='ros-humble-mrpt-core installed 3.8.1')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('ros-humble-mrpt-core', result.stderr)
        self.assertFalse(any(c.startswith('sudo ') for c in self.calls))

    def test_dirty_bridge_is_preserved(self):
        bridge = self.ws / 'mrpt_ros_bridge'
        (bridge / '.git').mkdir(parents=True)
        (bridge / 'local.txt').write_text('keep me')
        result = self.build('--install-deps', DIRTY=' M ros2bridge/package.xml')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('clean', result.stderr)
        self.assertEqual((bridge / 'local.txt').read_text(), 'keep me')
        for call in self.calls:
            if call.startswith('git '):
                self.assertIn(call.split()[3], ('rev-parse', 'status'))
            self.assertNotIn('install', call)

    def test_missing_plugin_after_successful_colcon(self):
        (self.ws / 'mrpt_ros_bridge/.git').mkdir(parents=True)
        (self.ws / 'install/mola_input_rosbag2/lib/libmola_input_rosbag2.so').unlink()
        result = self.build()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('libmola_input_rosbag2.so', result.stderr)

    def test_invalid_plugin_links(self):
        (self.ws / 'mrpt_ros_bridge/.git').mkdir(parents=True)
        for link in ('libmrpt-obs.so.2.15 => not found',
                     'libmrpt-obs.so.2.4 => /usr/lib/libmrpt-obs.so.2.4',
                     'libmrpt_maps.so.3.8 => /opt/ros/humble/lib/libmrpt_maps.so.3.8'):
            with self.subTest(link=link):
                result = self.build(EXTRA_LINK=link)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(link.split()[0], result.stderr)


if __name__ == '__main__':
    unittest.main()
