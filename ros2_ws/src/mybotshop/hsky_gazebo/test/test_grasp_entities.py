"""Check a grasp against real Fortress entity lifetimes and its SDF tool frame."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4
import xml.etree.ElementTree as ET


def test_grasp_uses_live_geometry_and_the_tool_link(tmp_path):
    environment = dict(os.environ, IGN_PARTITION='grasp_' + uuid4().hex)
    plugin_dir = os.environ.get('HSKY_TEST_PLUGIN_DIR')
    if plugin_dir:
        environment['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'] = plugin_dir
    world = ET.parse(Path(__file__).resolve().parents[1] / 'worlds/pick_place.sdf')
    cube = world.find(".//model[@name='pick_cube']")
    model_sdf = '<sdf version="1.8">' + ET.tostring(cube, encoding='unicode') + '</sdf>'
    # The fixture's 130 mm tool offset must come from the model. A hardcoded
    # offset for the production robot would reject this physically valid grasp.
    world.find('world').append(ET.fromstring('''
        <model name="fixture_arm"><static>true</static><pose>.661 -.12 .3666 0 0 0</pose>
        <link name="arm_link6"/><link name="arm_link1"/>
        <frame name="arm_link_base" attached_to="arm_link6"/><frame name="tool0" attached_to="arm_link6">
        <pose relative_to="arm_link6">0 0 .13 0 0 0</pose></frame></model>'''))
    world.write(tmp_path / 'scene.sdf')

    def service(name, request_type, response_type, request):
        return subprocess.run(['ign', 'service', '-s', name, '--reqtype', 'ignition.msgs.' + request_type,
                               '--reptype', 'ignition.msgs.' + response_type, '--timeout', '1500',
                               '--req', request], env=environment, capture_output=True, text=True,
                              timeout=5, check=True).stdout

    def grasp():
        return service('/link_cmd', 'StringMsg', 'StringMsg', 'data:"link arm_link6 pick_cube_link"')

    with (tmp_path / 'gazebo.log').open('w') as log:
        gazebo = subprocess.Popen(['ign', 'gazebo', '--force-version', '6', '-r', '-s',
                                   str(tmp_path / 'scene.sdf')], env=environment,
                                  stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                services = subprocess.check_output(['ign', 'service', '-l'], env=environment,
                                                    timeout=5, text=True)
                if '/link_cmd' in services.splitlines():
                    break
                assert gazebo.poll() is None, (tmp_path / 'gazebo.log').read_text()
                time.sleep(0.1)
            # A one-way topic message must not create an unacknowledged joint.
            subprocess.run(['ign', 'topic', '-t', '/link_cmd', '-m', 'ignition.msgs.StringMsg',
                            '-p', 'data:"link arm_link6 pick_cube_link"'],
                           env=environment, check=True, timeout=5)
            result = service('/link_cmd', 'StringMsg', 'StringMsg',
                             'data:"link missing_link pick_cube_link"')
            assert 'Could not find link pair' in result
            assert 'data: "ok"' in grasp()
            assert 'data: "ok"' in grasp()
            assert 'data: true' in service('/world/pick_place/remove', 'Entity', 'Boolean',
                                           'name:"pick_cube" type:MODEL')
            assert 'Could not find link pair' in grasp()
            assert 'data: true' in service('/world/pick_place/create', 'EntityFactory', 'Boolean',
                                           'sdf:' + json.dumps(model_sdf))
            assert 'data: "ok"' in grasp()
            assert 'data: "ok"' in service('/link_cmd', 'StringMsg', 'StringMsg',
                                           'data:"unlink arm_link6 pick_cube_link"')
            # An existing joint to another link of the same robot conflicts with pickup.
            assert 'data: "ok"' in service('/link_cmd', 'StringMsg', 'StringMsg',
                                           'data:"link arm_link1 pick_cube_link"')
            conflict = service('/observe_pick_scene', 'StringMsg', 'Param', 'data:"fixture_arm"')
            assert 'A different grasp is active: arm_link1 -> pick_cube_link' in conflict
            assert 'A different grasp is active' in grasp()
            assert 'data: "ok"' in service('/link_cmd', 'StringMsg', 'StringMsg',
                                           'data:"unlink arm_link1 pick_cube_link"')

            ET.SubElement(cube, 'static').text = 'true'
            for edge in (.02, .04, .09, .10):
                assert 'data: true' in service('/world/pick_place/remove', 'Entity', 'Boolean',
                                               'name:"pick_cube" type:MODEL')
                # Each cube rests on its own support height. The tool is 6 mm
                # inside the bottom face, as it is on the full robot at pickup.
                for size in cube.findall('.//size'):
                    size.text = f'{edge} {edge} {edge}'
                cube.find('pose').text = f'.661 -.12 {.4966 - .006 + edge / 2} 0 0 0'
                shape = '<sdf version="1.8">' + ET.tostring(cube, encoding='unicode') + '</sdf>'
                assert 'data: true' in service('/world/pick_place/create', 'EntityFactory', 'Boolean',
                                               'sdf:' + json.dumps(shape))
                assert 'data: "ok"' in grasp(), edge
                assert 'data: "ok"' in service('/link_cmd', 'StringMsg', 'StringMsg',
                                               'data:"unlink arm_link6 pick_cube_link"')
                moved = f'name:"pick_cube" position:{{x:.661 y:{-.12 + edge/2 + .004} z:{.4906 + edge/2}}} orientation:{{w:1}}'
                assert 'data: true' in service('/world/pick_place/set_pose', 'Pose', 'Boolean', moved)
                assert 'outside' in grasp(), edge
        finally:
            if gazebo.poll() is None:
                os.killpg(gazebo.pid, signal.SIGINT)
                try:
                    gazebo.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(gazebo.pid, signal.SIGKILL)
                    gazebo.wait(timeout=5)
