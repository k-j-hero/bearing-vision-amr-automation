"""Validate the TF and physical models without starting Gazebo or ROS participants."""
from math import pi
from pathlib import Path
import runpy
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
import pytest

from bearing_workcell.fixture import robot
from bearing_workcell.settings import ARM, BENCH, OFFSETS


def frames(description):
    root = ET.fromstring(description)
    links = {link.get('name') for link in root.findall('link')}
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    assert len(joints) == len(root.findall('joint')) == len(links) - 1
    assert set(joints) <= links
    assert all(j.find('parent').get('link') in links for j in joints.values())
    assert {j.get('name') for j in joints.values() if j.get('type') != 'fixed'} == set(ARM)
    return joints


def origin(joint, key='xyz'):
    return tuple(map(float, joint.find('origin').get(key).split()))


def test_physics_and_tf_have_same_mount_and_independent_link_names():
    physical = frames(robot(gazebo=True))
    published = frames(robot(publish_table_tf=True, belt_camera=True))
    assert physical['base_link'].find('parent').get('link') == 'world'
    assert 'trial_tcp' in physical
    assert 'base_link' not in published and 'trial_tcp' not in published
    for link, joint in physical.items():
        tf = published['so101_' + link]
        assert joint.get('name') == tf.get('name')
        if link != 'base_link':
            assert tf.find('parent').get('link') == 'so101_' + joint.find('parent').get('link')
    table = published['worktable_marker_frame']
    arm = published['so101_base_link']
    assert table.find('parent').get('link') == 'world'
    assert arm.find('parent').get('link') == 'worktable_marker_frame'
    assert origin(arm) == tuple(OFFSETS['so101_base'])
    assert origin(table) == (0., 0., OFFSETS['table_height_abs'])
    assert tuple(a+b for a, b in zip(origin(table), origin(arm))) == origin(physical['base_link'])
    assert origin(arm, 'rpy') == origin(physical['base_link'], 'rpy') == (0., 0., BENCH['base_yaw_rad'])
    assert origin(published['belt_camera_link']) == tuple(BENCH['belt_camera']['lens_m'])


@pytest.mark.parametrize('publish,owns_table', [('auto', False), ('false', False), ('true', True)])
def test_tf_only_launch_leaves_world_and_controllers_to_the_shared_simulator(publish, owns_table):
    launch = Path(__file__).resolve().parents[1] / 'launch' / 'bench.launch.py'
    setup = runpy.run_path(str(launch))['setup']
    context = LaunchContext()
    context.launch_configurations.update(mode='sim', tf_only='true', belt_camera='false',
                                         publish_table_tf=publish)
    node = Mock()
    with patch.dict(setup.__globals__, Node=node, ParameterValue=lambda value, **kwargs: value):
        assert setup(context) == [node.return_value]
    node.assert_called_once()
    args = node.call_args.kwargs
    assert args['namespace'] == 'so101' and args['executable'] == 'robot_state_publisher'
    tf = frames(args['parameters'][0]['robot_description'])
    assert ('worktable_marker_frame' in tf) == owns_table
    assert tf['so101_base_link'].find('parent').get('link') == 'worktable_marker_frame'
    assert 'base_link' not in tf and 'belt_camera_link' not in tf
    assert origin(tf['camera_d435i_link']) == tuple(OFFSETS['camera_d435i'])
    assert origin(tf['camera_d435i_optical_frame'], 'rpy') == (-pi/2, 0., -pi/2)
