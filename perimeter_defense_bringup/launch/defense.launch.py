"""Perimeter defense nodes (individual contribution)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context, *args, **kwargs):
    params = os.path.join(get_package_share_directory('perimeter_defense'), 'config',
                          'perimeter_defense.yaml')
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    transports = [t for t in LaunchConfiguration('transports').perform(context).split(',') if t]
    mode = LaunchConfiguration('mode').perform(context)
    escort_by = LaunchConfiguration('escort_by').perform(context)
    engagement = LaunchConfiguration('engagement').perform(context)
    handover = LaunchConfiguration('handover_confirm').perform(context)
    emulated = LaunchConfiguration('perception').perform(context) == 'emulated'
    common = {'use_sim_time': True}
    node = lambda exe, extra=None: Node(   # noqa: E731
        package='perimeter_defense', executable=exe, name=exe,
        parameters=[params, common, extra or {}], output='screen')
    # perception:=emulated: the detections come from an external (emulator) node.
    sensors = [] if emulated else [node('fence_sensor'), node('person_detector', {'robots': robots + transports})]
    return sensors + [
        node('tracker'),
        node('iff'),
        node('interceptor_allocator', {'robots': robots, 'transports': transports or [''], 'mode': mode,
                                       'escort_by': escort_by, 'engagement': engagement,
                                       'handover_confirm': handover}),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='lup1', description='comma separated'),
        DeclareLaunchArgument('transports', default_value='', description='transport UGVs, comma separated'),
        DeclareLaunchArgument('mode', default_value='predictive', description='predictive or naive'),
        DeclareLaunchArgument('escort_by', default_value='robot', description='robot or soldier'),
        DeclareLaunchArgument('engagement', default_value='contain',
                              description='contain (P1: block, warn, keep contact) or capture'),
        DeclareLaunchArgument('handover_confirm', default_value='operator', description='operator or auto'),
        DeclareLaunchArgument('perception', default_value='lidar', description='lidar or emulated'),
        OpaqueFunction(function=_launch),
    ])
