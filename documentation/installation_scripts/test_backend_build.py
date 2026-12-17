"""Offline shell-routing tests. External ROS/APT commands are mocks, not builds."""
import os
from pathlib import Path
import subprocess

import pytest

SCRIPTS = Path(__file__).parent


@pytest.fixture
def sandbox(tmp_path):
    root = tmp_path / 'repo'
    scripts = root / 'documentation/installation_scripts'
    scripts.mkdir(parents=True)
    humble = tmp_path / 'humble'
    humble.mkdir()
    # Humble reads this optional variable before the user has set it.
    (humble / 'setup.bash').write_text(': "$AMENT_TRACE_SETUP_FILES"\nexport ROS_DISTRO=humble\n')
    os_release = tmp_path / 'os-release'
    os_release.write_text('ID=ubuntu\nVERSION_ID=22.04\nVERSION_CODENAME=jammy\n')
    rosdep_cache = tmp_path / 'rosdep.list'
    rosdep_cache.touch()
    (scripts / 'mujoco4.repos').touch()
    for name in ('01_install_ros2_humble_desktop.sh', '02_install_gazebo_fortress.sh',
                 '03_install_husky_dependencies.sh', '04_build_husky_workspace.sh',
                 '05_install_mujoco4.sh'):
        # Only the test copies use fake system paths and bypass the root guard.
        text = (SCRIPTS / name).read_text().replace('if (( EUID == 0 )); then', 'if false; then')
        text = text.replace('/opt/ros/humble', str(humble)).replace('/etc/os-release', str(os_release))
        text = text.replace('/etc/ros/rosdep/sources.list.d/20-default.list', str(rosdep_cache))
        if name == '05_install_mujoco4.sh':
            # Exercise only the preflight, before APT and the vendor checkout.
            text, marker, _ = text.partition('# Install additional MuJoCo dependencies')
            assert marker
            text = text.replace('(( EUID != 0 ))', 'true')
        (scripts / name).write_text(text)
    for directory in ('ros2_ws/src/autonomy/navigation_demo/src', 'mujoco4_ws/install',
                      'ros2_ws/src/autonomy/mola/install'):
        (root / directory).mkdir(parents=True)
    for directory in ('mujoco4_ws/install', 'ros2_ws/src/autonomy/mola/install'):
        (root / directory / 'local_setup.bash').write_text(':\n')
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    log = tmp_path / 'calls.jsonl'
    mock = bin_dir / 'mock'
    mock.write_text(r'''#!/bin/bash
name="${0##*/}"
# Pipeline commands can be concurrent. Append one record per mock invocation.
printf -v record '%s\t%s\t%s\t%s' "$name" "${HSKY_ENABLE_GAZEBO:-}" "${HSKY_ENABLE_MUJOCO:-}" "$PWD"
printf -v arguments '\t%s' "$@"
printf '%s%s\n' "$record" "$arguments" >> "$MOCK_LOG"
case "$name" in
    colcon)
        if [[ " $* " == *" list "* ]]; then
            take=false
            targets=()
            for arg in "$@"; do
                if $take; then
                    [[ "$arg" != --* ]] || break
                    targets+=("$arg")
                elif [[ "$arg" == --packages-up-to ]]; then take=true; fi
            done
            targets+=(hsky_common)
            if [[ -n "${MOCK_EXTRA_PACKAGE:-}" ]]; then targets+=("$MOCK_EXTRA_PACKAGE"); fi
            for package in "${targets[@]}"; do
                if [[ " $* " == *" --paths-only "* ]]; then echo "src/$package"; else echo "$package"; fi
            done
        elif [[ " $* " == *" build "* && " $* " == *" --install-base "* ]]; then
            while [[ "$1" != --install-base ]]; do shift; done
            mkdir -p "$2"
            printf 'export MOCK_PLATFORM=%q\n' "$PWD/$2" > "$2/local_setup.bash"
        elif [[ " $* " == *" test "* ]]; then
            exit "${MOCK_TEST_STATUS:-0}"
        elif [[ " $* " == *" test-result "* ]]; then
            exit "${MOCK_REPORT_STATUS:-0}"
        fi ;;
    ros2)
        [[ $# == 3 && "$1 $2" == 'pkg prefix' ]] || exit 2
        package="$3"
        [[ "$package" != "${MOCK_MISSING_PACKAGE:-}" ]] || exit 1
        if [[ "$package" == hsky_* ]]; then
            [[ -n "${MOCK_PLATFORM:-}" ]] || exit 1
            echo "$MOCK_PLATFORM/$package"
        elif [[ "$package" == mola_lidar_odometry ]]; then
            echo "$MOCK_ROOT/ros2_ws/src/autonomy/mola/install/$package"
        else echo "$MOCK_ROOT/mujoco4_ws/install/$package"; fi ;;
    sudo) if [[ "$1" == tee ]]; then cat >/dev/null; fi ;;
    curl) if [[ "$*" == *releases/latest* ]]; then echo '{"tag_name":"mock"}'; fi ;;
    dpkg) echo amd64 ;;
    lsb_release) echo jammy ;;
esac
exit 0
''')
    mock.chmod(0o755)
    for name in ('colcon', 'rosdep', 'ros2', 'python3', 'sudo', 'apt-cache', 'dpkg',
                 'dpkg-query', 'curl', 'lsb_release', 'ign', 'locale'):
        (bin_dir / name).symlink_to(mock)
    env = dict(os.environ, HOME=str(tmp_path), TMPDIR=str(tmp_path), PATH=f'{bin_dir}:/usr/bin:/bin',
               MOCK_ROOT=str(root), MOCK_LOG=str(log))
    for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CONDA_PREFIX', 'VIRTUAL_ENV',
                'ROS_DISTRO', 'MOCK_EXTRA_PACKAGE',
                'HSKY_ENABLE_GAZEBO', 'HSKY_ENABLE_MUJOCO', 'AMENT_TRACE_SETUP_FILES',
                'MOCK_TEST_STATUS', 'MOCK_REPORT_STATUS', 'MOCK_PLATFORM', 'MOCK_MISSING_PACKAGE'):
        env.pop(key, None)

    def run(*args, script='04_build_husky_workspace.sh', extra_env=None):
        log.write_text('')
        result = subprocess.run(['bash', str(scripts / script), *args], env=dict(env, **(extra_env or {})),
                                text=True, capture_output=True, timeout=20)
        calls = []
        for line in log.read_text().splitlines():
            name, gazebo, mujoco, cwd, *argv = line.split("\t")
            calls.append([name, argv, gazebo, mujoco, cwd])
        return result, calls

    return root, run


@pytest.mark.parametrize('script', ['01_install_ros2_humble_desktop.sh', '02_install_gazebo_fortress.sh'])
def test_installers_allow_unset_humble_trace_flag(sandbox, script):
    _, run = sandbox
    result, calls = run(script=script)
    assert result.returncode == 0, result.stderr
    for name, args, *_ in calls:
        if name == 'sudo' and args[0] in ('apt', 'apt-get'):
            assert args[1] in ('update', 'install')


def test_fortress_installs_and_checks_simulation_bridges(sandbox):
    _, run = sandbox
    result, calls = run(script='02_install_gazebo_fortress.sh')
    assert result.returncode == 0, result.stderr
    required = {'ros_gz_bridge', 'ros_gz_image', 'ros_gz_interfaces', 'ros_gz_sim', 'ign_ros2_control'}
    installed = {arg for name, args, *_ in calls if name == 'sudo' and args[:2] == ['apt', 'install']
                 for arg in args}
    assert 'ignition-fortress' in installed
    assert {'ros-humble-' + package.replace('_', '-') for package in required} <= installed
    checked = {args[-1] for name, args, *_ in calls if name == 'ros2' and args[:2] == ['pkg', 'prefix']}
    assert required <= checked


def test_fortress_rejects_missing_image_bridge(sandbox):
    _, run = sandbox
    result, _ = run(script='02_install_gazebo_fortress.sh', extra_env={'MOCK_MISSING_PACKAGE': 'ros_gz_image'})
    assert result.returncode != 0 and 'ros_gz_image' in result.stderr


@pytest.mark.parametrize('mode,g,m,targets', [
    ('gazebo', '1', '0', ['hsky_gazebo']),
    ('mujoco', '0', '1', ['hsky_mujoco']),
    ('all', '1', '1', ['hsky_gazebo', 'hsky_mujoco']),
])
def test_modes(sandbox, mode, g, m, targets):
    _, run = sandbox
    result, calls = run('--backend', mode, '--with-pick-place', '--test')
    assert result.returncode == 0, result.stderr
    selected = targets + ['hsky_pick_place']
    for name, args, gazebo, mujoco, cwd in calls:
        if name in ('colcon', 'rosdep'):
            assert (gazebo, mujoco) == (g, m)
        if name == 'colcon' and any(v in args for v in ('list','build','test')):
            assert args[args.index('--packages-up-to')+1:][:len(selected)] == selected
            assert f'log/{mode}' in args and f'build/{mode}' in args
    install = next(args for name,args,*_ in calls if name == 'rosdep' and args[0]=='install')
    assert set(install[1:install.index('--ignore-src')]) == {'--from-paths', *('src/'+x for x in selected+['hsky_common'])}
    checked = {args[-1] for name, args, *_ in calls if name == 'ros2'}
    expected = {'mujoco_vendor', 'mujoco_ros2_control', 'mujoco_ros2_control_msgs',
                'mujoco_ros2_control_plugins', 'mujoco_3d_lidar'}
    assert checked == (expected if m == '1' else set())


@pytest.mark.parametrize('mode', ['mujoco', 'all'])
def test_require_mujoco_messages_before_resolving_dependencies(sandbox, mode):
    _, run = sandbox
    package = 'mujoco_ros2_control_msgs'
    result, calls = run('--backend', mode, extra_env={'MOCK_MISSING_PACKAGE': package})
    assert result.returncode != 0 and package in result.stderr
    assert not any(name in ('colcon', 'rosdep', 'sudo') for name, *_ in calls)


@pytest.mark.parametrize('script', ['03_install_husky_dependencies.sh', '04_build_husky_workspace.sh'])
@pytest.mark.parametrize('args', [(), ('--backend', 'invalid'), ('--backend', 'gazebo', '--backend', 'all')])
def test_valid_backend_is_required_before_any_work(sandbox, script, args):
    _, run = sandbox
    result, calls = run(*args, script=script)
    assert result.returncode == 2 and result.stderr
    assert not calls


def test_plan(sandbox):
    _, run = sandbox
    result,calls = run('--backend','mujoco','--plan')
    assert result.returncode == 0, result.stderr
    assert any(name=='rosdep' and '--simulate' in args for name,args,*_ in calls)
    assert not any(name=='sudo' or (name=='colcon' and 'build' in args) for name,args,*_ in calls)


def test_plan_and_test_are_mutually_exclusive(sandbox):
    _, run = sandbox
    result, calls = run('--backend', 'gazebo', '--plan', '--test')
    assert result.returncode == 2
    assert '--plan' in result.stderr and '--test' in result.stderr
    assert not calls


def test_navigation_plan_requires_matching_platform(sandbox):
    root, run = sandbox
    args = ('--backend', 'gazebo', '--plan', '--with-navigation')
    install = root / 'ros2_ws/install'
    install.mkdir()
    (install / 'setup.bash').touch()  # A legacy install cannot satisfy this request.
    result, calls = run(*args)
    assert result.returncode != 0 and 'install/gazebo' in result.stderr
    assert not any(name in ('colcon', 'rosdep') for name, *_ in calls)

    (install / 'gazebo').mkdir()
    (install / 'gazebo/local_setup.bash').write_text('export MOCK_PLATFORM="$PWD/install/gazebo"\n')
    result, calls = run(*args)
    assert result.returncode == 0, result.stderr
    assert any(name == 'colcon' and 'navigation_demo' in argv for name, argv, *_ in calls)
    plans = [cwd for name, argv, _, _, cwd in calls if name == 'rosdep' and '--simulate' in argv]
    assert plans == [str(root / 'ros2_ws'), str(root / 'ros2_ws/src/autonomy/navigation_demo')]
    assert not any(name == 'sudo' or (name == 'colcon' and 'build' in argv) for name, argv, *_ in calls)


@pytest.mark.parametrize('prefix', ['', 'gazebo-old'])
def test_navigation_plan_rejects_missing_or_foreign_platform_package(sandbox, prefix):
    root, run = sandbox
    install = root / 'ros2_ws/install/gazebo'
    install.mkdir(parents=True)
    setup = f'export MOCK_PLATFORM="$PWD/install/{prefix}"\n' if prefix else ':\n'
    (install / 'local_setup.bash').write_text(setup)
    result, calls = run('--backend', 'gazebo', '--plan', '--with-navigation')
    assert result.returncode != 0 and 'hsky_gazebo' in result.stderr
    assert not any('navigation_demo' in argv for _, argv, *_ in calls)


def test_navigation_plan_all_requires_all_platforms_but_not_optional_pick_place(sandbox):
    root, run = sandbox
    install = root / 'ros2_ws/install/all'
    install.mkdir(parents=True)
    (install / 'local_setup.bash').write_text('export MOCK_PLATFORM="$PWD/install/all"\n')
    args = ('--backend', 'all', '--plan', '--with-navigation', '--with-pick-place')
    result, calls = run(*args, extra_env={'MOCK_MISSING_PACKAGE': 'hsky_pick_place'})
    assert result.returncode == 0, result.stderr
    checked = {argv[-1] for name, argv, *_ in calls if name == 'ros2' and argv[-1].startswith('hsky_')}
    assert checked == {'hsky_gazebo', 'hsky_mujoco'}
    result, _ = run(*args, extra_env={'MOCK_MISSING_PACKAGE': 'hsky_mujoco'})
    assert result.returncode != 0 and 'hsky_mujoco' in result.stderr


def result_base(argv):
    return Path(argv[argv.index('--test-result-base') + 1])


def test_test_results_are_isolated_by_run_and_workspace(sandbox):
    root, run = sandbox
    args = ('--backend', 'gazebo', '--test')
    first, calls = run(*args, '--with-pick-place', extra_env={'MOCK_TEST_STATUS': '8'})
    assert first.returncode == 8
    prior = next(result_base(argv) for name, argv, *_ in calls if name == 'colcon' and 'test' in argv)
    stale = prior / 'hsky_pick_place/pytest.xml'
    stale.parent.mkdir(parents=True)
    stale.write_text('<testsuite tests="1" failures="1"/>')

    result, calls = run(*args, '--with-navigation')
    assert result.returncode == 0, result.stderr
    tests = [result_base(argv) for name, argv, *_ in calls if name == 'colcon' and 'test' in argv]
    reports = [result_base(argv) for name, argv, *_ in calls if name == 'colcon' and 'test-result' in argv]
    assert len(tests) == 2 and reports == tests
    workspace = root / 'ros2_ws'
    assert tests[0].parent == prior.parent == workspace / 'log/gazebo'
    assert tests[1].parent == workspace / 'src/autonomy/navigation_demo/log/gazebo'
    assert len(set(tests + [prior])) == 3 and stale.exists()
    assert all(path.is_dir() and not list(path.rglob('pytest.xml')) for path in reports)


@pytest.mark.parametrize('test_status,report_status,expected', [(8, 0, 8), (8, 3, 8), (0, 3, 3)])
def test_failure_still_prints_report_and_preserves_status(sandbox, test_status, report_status, expected):
    _, run = sandbox
    env = {'MOCK_TEST_STATUS': str(test_status), 'MOCK_REPORT_STATUS': str(report_status)}
    result, calls = run('--backend', 'gazebo', '--test', '--with-navigation', extra_env=env)
    assert result.returncode == expected
    reports = [argv for name, argv, *_ in calls if name == 'colcon' and 'test-result' in argv]
    assert len(reports) == 1
    tests = [argv for name, argv, *_ in calls if name == 'colcon' and 'test' in argv]
    assert len(tests) == 1 and '--verbose' in reports[0]
    assert result_base(tests[0]) == result_base(reports[0])
    assert not any('navigation_demo' in argv for _, argv, *_ in calls)


def test_navigation_workspace(sandbox):
    root, run = sandbox
    result,calls = run('--backend','mujoco','--with-navigation')
    assert result.returncode == 0, result.stderr
    builds = [(args,cwd) for name,args,_,_,cwd in calls if name=='colcon' and 'build' in args]
    assert len(builds)==2 and builds[1][1]==str(root/'ros2_ws/src/autonomy/navigation_demo')
    assert {'navigation_demo','simple_astar_planner','husky_state_lattice_planner','octomap_server'} <= set(builds[1][0])


def test_fail_closed(sandbox):
    root, run = sandbox
    assert run('--with-navigation')[0].returncode == 2
    result, calls = run('--backend', 'gazebo', extra_env={'AMENT_PREFIX_PATH': '/stale/install'})
    assert result.returncode != 0 and not calls
    (root / 'mujoco4_ws/install/local_setup.bash').unlink()
    assert '05_install_mujoco4' in run('--backend', 'mujoco')[0].stderr


@pytest.mark.parametrize('mode,disabled', [('gazebo', 'hsky_mujoco'), ('mujoco', 'hsky_gazebo')])
def test_reject_disabled_simulator(sandbox, mode, disabled):
    _, run = sandbox
    result, calls = run('--backend', mode, extra_env={'MOCK_EXTRA_PACKAGE': disabled})
    assert result.returncode != 0 and disabled in result.stderr
    assert not any(name == 'rosdep' and args[0] == 'install' for name, args, *_ in calls)


@pytest.mark.parametrize('mode', ['gazebo', 'mujoco', 'all'])
def test_dependency_installer(sandbox, mode):
    _, run = sandbox
    result, calls = run('--backend', mode, script='03_install_husky_dependencies.sh')
    assert result.returncode == 0, result.stderr
    # The initialized fixture only needs common build tools for every selection.
    assert [args for name, args, *_ in calls if name == 'sudo'] == [
        ['apt', 'update'],
        ['apt', 'install', '-y', 'python3-rosdep', 'python3-colcon-common-extensions',
         'python3-vcstool', 'ros-humble-launch'],
    ]
    assert not any(name == 'curl' or 'pip' in args for name, args, *_ in calls)
    assert any(name == 'rosdep' and args == ['update'] for name, args, *_ in calls)


@pytest.mark.parametrize('variable', ['AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH'])
def test_mujoco_install_preflight_rejects_foreign_prefix(sandbox, variable):
    root, run = sandbox
    script = '05_install_mujoco4.sh'
    humble = root.parent / 'humble'
    good = f'{humble}:{humble}/opt/vendor:'
    result, calls = run(script=script, extra_env={variable: good})
    assert result.returncode == 0 and not calls, result.stderr
    result, calls = run(script=script, extra_env={variable: good + str(humble) + '-other'})
    assert result.returncode != 0 and variable in result.stderr
    assert not calls
