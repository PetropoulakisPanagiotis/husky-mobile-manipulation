"""Check MoveIt model consistency for both simulators and the launch entry."""
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('top', ['none', 'basket', 'basket_lid'])
@pytest.mark.parametrize('wrist', ['false', 'true'])
def test_semantic_model_matches_simulated_arm(backend, top, wrist):
    description = Path(get_package_share_directory('hsky_description')) / 'urdf/hsky_unified.urdf.xacro'
    semantic = Path(get_package_share_directory('hsky_moveit_config')) / 'config/hsky.srdf.xacro'
    options = dict(use_wrist_camera=wrist, top_accessory=top)
    model = dict(options, backend=backend, use_control='true', use_manipulator_control='true',
                 inertial_profile='physical')
    urdf = ET.fromstring(xacro.process_file(str(description), mappings=model).toxml())
    srdf = ET.fromstring(xacro.process_file(str(semantic), mappings=options).toxml())

    assert urdf.attrib['name'] == srdf.attrib['name']
    links = {link.attrib['name'] for link in urdf.findall('link')}
    chain = srdf.find("group[@name='arm']/chain")
    assert {chain.attrib['base_link'], chain.attrib['tip_link']} <= links
    for pair in srdf.findall('disable_collisions'):
        assert {pair.attrib['link1'], pair.attrib['link2']} <= links
    home = {joint.attrib['name'] for joint in srdf.findall("group_state[@name='home']/joint")}
    assert home == {f'arm_joint{i}' for i in range(1, 7)}
    controlled = {joint.attrib['name'] for joint in urdf.findall('ros2_control/joint')
                  if joint.find("command_interface[@name='position']") is not None}
    assert home | {'gripper_finger_joint'} <= controlled


def test_expand_basket_model_from_prefix_with_spaces(tmp_path, monkeypatch):
    from launch import LaunchContext
    from launch.actions import OpaqueFunction
    from launch.substitutions import LaunchLogDir

    package = 'hsky_moveit_config'
    config = Path(get_package_share_directory(package))
    prefix = tmp_path / 'workspace with spaces'
    resources = prefix / 'share/ament_index/resource_index/packages'
    resources.mkdir(parents=True)
    (resources / package).touch()
    (prefix / 'share' / package).symlink_to(config, target_is_directory=True)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(prefix))
    launch = runpy.run_path(str(config / 'launch/move_group.launch.py'))['generate_launch_description']
    nodes = {}
    # Collect parameters passed to the actual executable; evaluate its launch
    # substitutions with the installed Xacro binary and the relocated share path.
    monkeypatch.setitem(launch.__globals__, 'Node', lambda **kw: nodes.update({kw['executable']: kw}))
    description = launch()
    assert set(nodes) == {'move_group', 'pick_task_owner'}
    params = nodes['move_group']['parameters']
    context = LaunchContext()
    context.launch_configurations.update(use_wrist_camera='false', top_accessory='basket',
                                         namespace='robot', ros_namespace='/sim', use_rviz='false')
    semantic_model = ET.fromstring(params[1]['robot_description_semantic'].evaluate(context))
    assert [group.attrib['name'] for group in semantic_model.findall('group')] == ['arm']
    assert semantic_model.find("disable_collisions[@link2='front_storage_box_link']") is not None

    start_rviz = next(action for action in description.entities if isinstance(action, OpaqueFunction))
    assert not start_rviz.condition.evaluate(context)
    context.launch_configurations['use_rviz'] = 'true'
    assert start_rviz.condition.evaluate(context)
    monkeypatch.setattr(LaunchLogDir, 'perform', lambda self, context: str(tmp_path))
    start_rviz.execute(context)
    viewer = nodes['rviz2']
    assert viewer['parameters'] == params
    assert viewer['remappings'] == nodes['move_group']['remappings']
    settings = yaml.safe_load(Path(viewer['arguments'][1]).read_text())
    displays = settings['Visualization Manager']['Displays']
    motion = next(display for display in displays if display['Class'] == 'moveit_rviz_plugin/MotionPlanning')
    assert motion['Move Group Namespace'] == '/sim/robot'
