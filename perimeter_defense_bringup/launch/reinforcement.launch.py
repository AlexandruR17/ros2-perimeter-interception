"""The reinforcement team that comes from outside the base: node, bridges and bodies.

The three soldiers are animated actors and the van and the two scouts are models on
wheels; both are put in the world file by world.launch.py, so that the sensors see them
from the first frame. This file is the bridge between them and the node that decides
where they go: the actors take a world frame velocity (as the soldiers of the GIR do) and
the vehicles take a body frame twist, through the differential drive system of Gazebo.
"""

import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

VEHICLES = ('duba', 'crc1', 'crc2')


def _launch(context, *args, **kwargs):
    team = [s for s in LaunchConfiguration('team').perform(context).split(',') if s]
    bridge = []
    for name in team:
        bridge += [
            {'ros_topic_name': f'/actor/{name}/cmd_vel', 'gz_topic_name': f'/actor/{name}/cmd_vel',
             'ros_type_name': 'geometry_msgs/msg/Vector3', 'gz_type_name': 'gz.msgs.Vector3d',
             'direction': 'ROS_TO_GZ'},
            {'ros_topic_name': f'/sim/actors/{name}/pose', 'gz_topic_name': f'/actor/{name}/pose',
             'ros_type_name': 'geometry_msgs/msg/Pose', 'gz_type_name': 'gz.msgs.Pose',
             'direction': 'GZ_TO_ROS'},
        ]
    for name in VEHICLES:
        bridge += [
            {'ros_topic_name': f'/model/{name}/cmd_vel', 'gz_topic_name': f'/model/{name}/cmd_vel',
             'ros_type_name': 'geometry_msgs/msg/Twist', 'gz_type_name': 'gz.msgs.Twist',
             'direction': 'ROS_TO_GZ'},
            {'ros_topic_name': f'/model/{name}/pose',
             'gz_topic_name': f'/model/{name}/pose',
             'ros_type_name': 'geometry_msgs/msg/Pose', 'gz_type_name': 'gz.msgs.Pose',
             'direction': 'GZ_TO_ROS'},
        ]
    fd, bridge_file = tempfile.mkstemp(prefix='reinforcement_bridge_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(bridge, f)
    params = os.path.join(get_package_share_directory('perimeter_defense_sim'),
                          'config', 'reinforcement.yaml')
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='reinforcement_bridge',
             parameters=[{'config_file': bridge_file, 'use_sim_time': True}], output='screen'),
        Node(package='perimeter_defense_sim', executable='reinforcement', name='reinforcement',
             parameters=[params, {'use_sim_time': True, 'enabled': True,
                                  'team_size': len(team) or 3}],
             output='screen'),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('team', default_value='int1,int2,int3',
                              description='the soldiers of the team, as named in the world'),
        OpaqueFunction(function=_launch),
    ])
