"""Offline shell-routing tests; no ROS installation, APT or colcon required."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


HELPER = Path(__file__).with_name('source_repos.sh')


class SourceReposTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='husky source ')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.humble = self.root / 'humble'
        self.helper = self.root / 'documentation/scripts/source_repos.sh'
        self.helper.parent.mkdir(parents=True)
        # Substitute only the fixed Humble location in this disposable fixture.
        self.helper.write_text(HELPER.read_text().replace('/opt/ros/humble', str(self.humble)))
        self.trace = self.root / 'trace'
        self.env = {'HOME': str(self.root), 'PATH': os.defpath, 'PYTHONPATH': str(self.humble),
                    'TRACE': str(self.trace), 'ROS_DOMAIN_ID': '42'}
        self.make_setup(self.humble, 'setup.bash', 'humble')
        # Model first-match package resolution without requiring ROS on the test host.
        index = self.humble / 'ament_index_python'
        index.mkdir()
        (index / '__init__.py').touch()
        (index / 'packages.py').write_text('''import os
from pathlib import Path

class PackageNotFoundError(KeyError):
    pass

def get_package_prefix(name):
    for path in os.environ['AMENT_PREFIX_PATH'].split(':'):
        if (Path(path) / 'share/ament_index/resource_index/packages' / name).is_file():
            return path
    raise PackageNotFoundError(name)
''')
        self.make_setup(self.root / 'ros2_ws/install', 'setup.bash', 'legacy')
        self.make_setup(self.root / 'mujoco4_ws/install', 'local_setup.bash', 'mujoco-overlay',
                        ('mujoco_vendor', 'mujoco_ros2_control', 'mujoco_ros2_control_msgs',
                         'mujoco_ros2_control_plugins', 'mujoco_3d_lidar'))
        self.make_setup(self.root / 'ros2_ws/src/autonomy/mola/install', 'local_setup.bash', 'mola',
                        ('mola_lidar_odometry',))
        for mode in ('gazebo', 'mujoco', 'all'):
            targets = ('hsky_gazebo', 'hsky_mujoco') if mode == 'all' else ('hsky_' + mode,)
            self.make_setup(self.root / 'ros2_ws/install' / mode, 'local_setup.bash', mode, targets)
            self.make_setup(self.root / 'ros2_ws/src/autonomy/navigation_demo/install' / mode,
                            'local_setup.bash', 'nav-' + mode,
                            ('navigation_demo', 'simple_astar_planner', 'husky_state_lattice_planner',
                             'octomap_server'))

    def make_setup(self, prefix, filename, label, packages=()):
        prefix.mkdir(parents=True, exist_ok=True)
        for package in packages:
            for path in (prefix / 'share/ament_index/resource_index/packages' / package,
                         prefix / 'share' / package / 'package.xml'):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.touch()
        (prefix / filename).write_text(
            f'printf "%s\\n" {shlex.quote(label)} >> "$TRACE"\n'
            f'export AMENT_PREFIX_PATH={shlex.quote(str(prefix))}${{AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}}\n')

    def run_source(self, *args, extra_env=None, before='', after=''):
        command = before + 'source ' + shlex.join([str(self.helper), *args])
        return subprocess.run(['bash', '--noprofile', '--norc', '-c', command + after],
                              cwd=self.root, env={**self.env, **(extra_env or {})},
                              text=True, capture_output=True, check=False)

    def labels(self):
        return self.trace.read_text().splitlines() if self.trace.exists() else []

    def test_requires_backend_even_with_legacy_install(self):
        result = self.run_source()
        self.assertEqual(result.returncode, 2)
        self.assertIn('--backend', result.stderr)
        self.assertEqual(self.labels(), [])

    def test_no_fallback_to_legacy_install(self):
        (self.root / 'ros2_ws/install/gazebo/local_setup.bash').unlink()
        result = self.run_source('--backend', 'gazebo')
        self.assertEqual(result.returncode, 1)
        self.assertIn('install/gazebo/local_setup.bash', result.stderr)
        self.assertEqual(self.labels(), [])

    def test_modes(self):
        for mode in ('gazebo', 'mujoco', 'all'):
            with self.subTest(mode=mode):
                self.trace.unlink(missing_ok=True)
                self.assertEqual(self.run_source('--backend', mode).returncode, 0)
                expected = ['humble'] + (['mujoco-overlay'] if mode in ('mujoco', 'all') else []) + [mode]
                self.assertEqual(self.labels(), expected)

    def test_navigation(self):
        for mode in ('gazebo', 'mujoco', 'all'):
            with self.subTest(mode=mode):
                self.trace.unlink(missing_ok=True)
                self.assertEqual(self.run_source('--backend', mode, '--with-navigation').returncode, 0)
                expected = ['humble'] + (['mujoco-overlay'] if mode in ('mujoco', 'all') else [])
                self.assertEqual(self.labels(), expected + [mode, 'mola', 'nav-' + mode])

    def test_mola_only_before_navigation_build(self):
        (self.root / 'ros2_ws/src/autonomy/navigation_demo/install/mujoco/local_setup.bash').unlink()
        self.assertEqual(self.run_source('--backend', 'mujoco', '--with-mola').returncode, 0)
        self.assertEqual(self.labels(), ['humble', 'mujoco-overlay', 'mujoco', 'mola'])

    def test_missing_setup_preflight(self):
        (self.root / 'ros2_ws/src/autonomy/navigation_demo/install/mujoco/local_setup.bash').unlink()
        r = self.run_source('--backend', 'mujoco', '--with-navigation')
        self.assertEqual(r.returncode, 1)
        self.assertIn('Missing workspace setup', r.stderr)
        self.assertEqual(self.labels(), [])

    def test_empty_platform_setup_fails_without_exiting_shell(self):
        (self.root / 'ros2_ws/install/gazebo/local_setup.bash').write_text(':\n')
        r = self.run_source('--backend', 'gazebo', before='set -eu; flags=$-; code=0; ',
                            after=' || code=$?; [[ $flags == "$-" ]] || exit 98; exit "$code"')
        self.assertEqual(r.returncode, 1)
        self.assertIn('hsky_gazebo', r.stderr)
        self.assertNotIn('Husky environment', r.stdout)

    def test_incomplete_overlays(self):
        for path, name in (
            ('ros2_ws/install/all', 'hsky_gazebo'),
            ('ros2_ws/install/all', 'hsky_mujoco'),
            ('mujoco4_ws/install', 'mujoco_ros2_control_msgs'),
            ('mujoco4_ws/install', 'mujoco_3d_lidar'),
            ('ros2_ws/src/autonomy/mola/install', 'mola_lidar_odometry'),
            ('ros2_ws/src/autonomy/navigation_demo/install/all', 'simple_astar_planner'),
        ):
            with self.subTest(package=name):
                marker = self.root / path / 'share/ament_index/resource_index/packages' / name
                marker.unlink()
                r = self.run_source('--backend', 'all', '--with-navigation')
                marker.touch()
                self.assertEqual(r.returncode, 1)
                self.assertIn(name, r.stderr)

    def test_navigation_cannot_shadow_platform(self):
        nav = self.root / 'ros2_ws/src/autonomy/navigation_demo/install/gazebo'
        (nav / 'share/ament_index/resource_index/packages/hsky_gazebo').touch()
        r = self.run_source('--backend', 'gazebo', '--with-navigation')
        self.assertEqual(r.returncode, 1)
        self.assertIn('hsky_gazebo', r.stderr)
        self.assertIn(str(nav), r.stderr)

    def test_isolated_package_requires_manifest(self):
        platform = self.root / 'ros2_ws/install/gazebo'
        prefix = platform / 'hsky_gazebo'
        self.make_setup(prefix, 'local_setup.bash', 'gazebo', ('hsky_gazebo',))
        (platform / 'local_setup.bash').write_text((prefix / 'local_setup.bash').read_text())
        self.assertEqual(self.run_source('--backend', 'gazebo').returncode, 0)
        (prefix / 'share/hsky_gazebo/package.xml').unlink()
        r = self.run_source('--backend', 'gazebo')
        self.assertEqual(r.returncode, 1)
        self.assertIn('package.xml', r.stderr)

    def test_missing_mujoco_overlay(self):
        (self.root / 'mujoco4_ws/install/local_setup.bash').unlink()
        self.assertEqual(self.run_source('--backend', 'mujoco').returncode, 1)
        self.assertEqual(self.labels(), [])

    def test_reject_other_prefixes(self):
        for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH'):
            with self.subTest(key=key):
                for path in ('ros2_ws/install/gazebo/pkg', 'ros2_ws/install/legacy_pkg', 'other/install'):
                    r = self.run_source('--backend', 'mujoco', extra_env={key: str(self.root / path)})
                    self.assertEqual(r.returncode, 1)
                    self.assertIn(key, r.stderr)
                    self.assertEqual(self.labels(), [])

    def test_same_stack_can_be_sourced_again(self):
        r = self.run_source('--backend', 'mujoco', '--with-navigation',
                            after=' && source ' + shlex.quote(str(self.helper)) + ' --backend mujoco --with-navigation')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.labels(), ['humble', 'mujoco-overlay', 'mujoco', 'mola', 'nav-mujoco'] * 2)

    def test_reject_conda_other_ros(self):
        for extra in ({'CONDA_PREFIX': '/tmp/conda'}, {'ROS_DISTRO': 'jazzy'}):
            self.assertEqual(self.run_source('--backend', 'gazebo', extra_env=extra).returncode, 1)
            self.assertEqual(self.labels(), [])

    def test_invalid_args_return_without_exiting_shell(self):
        for args in (('--backend',), ('--backend', 'bad'), ('--with-navigation',),
                     ('--backend', 'mujoco', '--backend', 'gazebo'), ('--gazebo',)):
            r = self.run_source(*args, after='; code=$?; echo "still here"; exit "$code"')
            self.assertEqual(r.returncode, 2)
            self.assertIn('still here', r.stdout)
            self.assertEqual(self.labels(), [])

    def test_cwd_dds_and_build_flags_unchanged(self):
        r = self.run_source('--backend', 'all', extra_env={'HSKY_ENABLE_GAZEBO': '0'},
                            after=' && printf "%s\\n" "$PWD" "$ROS_DOMAIN_ID" "$HSKY_ENABLE_GAZEBO"')
        self.assertEqual(r.returncode, 0)
        self.assertEqual(r.stdout.splitlines()[-3:], [str(self.root), '42', '0'])

    def test_help_and_direct_execution(self):
        self.assertEqual(self.run_source('--help').returncode, 0)
        r = subprocess.run(['bash', str(self.helper)], env=self.env, capture_output=True)
        self.assertEqual(r.returncode, 1)
        self.assertEqual(self.labels(), [])

    def test_bashrc_humble_only_and_shortcut(self):
        example = HELPER.parent.parent / 'bashrc_examples/bashrc_example_ros'
        fixture = self.root / 'bashrc_example_ros'
        fixture.write_text(example.read_text().replace('/opt/ros/humble', str(self.humble)).replace(
            f'[[ -f {self.humble}/setup.bash ]]', f'[[ -f "{self.humble}/setup.bash" ]]').replace(
            f'source {self.humble}/setup.bash', f'source "{self.humble}/setup.bash"'))
        command = f'source {shlex.quote(str(fixture))} && declare -F husky_source'
        env = {**self.env, 'HUSKY_ROOT': str(self.root)}
        r = subprocess.run(['bash', '--noprofile', '--norc', '-c', command],
                           cwd='/', env=env, text=True, capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.labels(), ['humble'])
        self.trace.unlink()
        r = subprocess.run(['bash', '--noprofile', '--norc', '-c',
                            command + ' && husky_source --backend mujoco --with-navigation'],
                           cwd='/', env=env, text=True, capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.labels(), ['humble', 'humble', 'mujoco-overlay', 'mujoco', 'mola', 'nav-mujoco'])

    def test_source_failure_propagates(self):
        (self.root / 'mujoco4_ws/install/local_setup.bash').write_text('return 7\n')
        self.assertEqual(self.run_source('--backend', 'mujoco').returncode, 7)
        self.assertEqual(self.labels(), ['humble'])

    def test_setup_handles_unset_variables_and_restores_shell_options(self):
        (self.humble / 'setup.bash').write_text(': "$AMENT_TRACE_SETUP_FILES"\n')
        platform = self.root / 'ros2_ws/install/gazebo/local_setup.bash'
        setup = platform.read_text()
        for status in (0, 7):
            platform.write_text(setup + f': "$COLCON_TRACE"\nreturn {status}\n')
            for option in ('-euo pipefail', '+u'):
                with self.subTest(status=status, option=option):
                    result = self.run_source(
                        '--backend', 'gazebo', before=f'set {option}; flags=$-; code=0; ',
                        after=' || code=$?; [[ $flags == "$-" ]] || exit 98; exit "$code"')
                    self.assertEqual(result.returncode, status, result.stderr)


if __name__ == '__main__':
    unittest.main()
