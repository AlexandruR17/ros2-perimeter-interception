"""The couplings in nav2_params.yaml that Nav2 does not check, and that fail silently."""
import pathlib
import re

import pytest
import yaml

ROBOT = 'lup2'
FILE = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'nav2_params.yaml'
PARAMS = yaml.safe_load(FILE.read_text(encoding='utf-8').replace('ROBOT', ROBOT))


def costmap(name):
    return PARAMS[name][name]['ros__parameters']


@pytest.mark.parametrize('name', ['local_costmap', 'global_costmap'])
def test_the_costmaps_listen_to_the_lidar_of_their_robot(name):
    # A relative topic resolves under the costmap node (/lup2/local_costmap/scan), where
    # nobody publishes: the costmap stays empty and the controller drives blind.
    layer = costmap(name)['obstacle_layer']
    for source in layer['observation_sources'].split():
        assert layer[source]['topic'] == f'/{ROBOT}/scan'


def test_the_slowdown_near_obstacles_reads_the_costmap_it_was_tuned_for():
    follow = PARAMS['controller_server']['ros__parameters']['FollowPath']
    inflation = costmap('local_costmap')['inflation_layer']
    assert follow['use_cost_regulated_linear_velocity_scaling']
    assert follow['inflation_cost_scaling_factor'] == inflation['cost_scaling_factor']
    assert follow['cost_scaling_dist'] <= inflation['inflation_radius']


def test_a_preempted_goal_does_not_leave_the_controller_braking():
    follow = PARAMS['controller_server']['ros__parameters']['FollowPath']
    assert not follow['use_cancel_deceleration']


@pytest.mark.parametrize('name', ['local_costmap', 'global_costmap'])
def test_the_footprint_covers_the_robot_and_little_more(name):
    xacro = (FILE.parents[2] / 'perimeter_defense_description' / 'urdf' / 'lup_ugv.urdf.xacro').read_text()
    size = {k: float(v) for k, v in re.findall(r'<xacro:property name="(\w+)" value="([\d.]+)"', xacro)}
    half = (size['wheel_base'] / 2 + size['wheel_radius'], size['track'] / 2 + size['wheel_width'] / 2)
    outline = yaml.safe_load(costmap(name)['footprint'])
    for axis in (0, 1):
        reach = max(abs(p[axis]) for p in outline) + costmap(name)['footprint_padding']
        assert half[axis] <= reach <= half[axis] + 0.02
