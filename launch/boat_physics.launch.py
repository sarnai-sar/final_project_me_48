import os
import math
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_boats(context):
    boat_names = [
        name.strip()
        for name in LaunchConfiguration('boat_names').perform(context).split(',')
    ]
    if not boat_names or any(not name for name in boat_names):
        raise ValueError('boat_names must be a comma-separated list of names')
    if len(set(boat_names)) != len(boat_names):
        raise ValueError('boat_names must not contain duplicates')
    if any(not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name)
           for name in boat_names):
        raise ValueError(
            'Each boat name must start with a letter or underscore and '
            'contain only letters, numbers, and underscores')

    spacing = float(LaunchConfiguration('boat_spacing').perform(context))
    if not math.isfinite(spacing) or spacing <= 0.0:
        raise ValueError('boat_spacing must be a finite number greater than zero')

    actions = []
    physics_nodes = []
    for index, boat_name in enumerate(boat_names):
        gazebo_topic = f'/model/{boat_name}/cmd_vel'
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=f'{boat_name}_cmd_vel_bridge',
            arguments=[
                f'{gazebo_topic}'
                '@geometry_msgs/msg/Twist]gz.msgs.Twist',
            ],
            output='screen',
        ))
        physics_nodes.append(Node(
            package='final_project_me_48',
            executable='boat_physics.py',
            namespace=boat_name,
            name='boat_physics',
            output='screen',
            parameters=[{
                'boat_name': boat_name,
                'world_name': 'bosporus_south_entrance',
                'gazebo_topic': gazebo_topic,
                'spawn_x': 0.0,
                'spawn_y': index * spacing,
                'spawn_yaw': 0.0,
            }],
        ))

    actions.append(TimerAction(period=2.0, actions=physics_nodes))
    return actions


def generate_launch_description():
    package_dir = get_package_share_directory('final_project_me_48')
    world = os.path.join(package_dir, 'worlds', 'bosporus_world.sdf')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': world}.items(),
    )

    spawn_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='spawn_entity_bridge',
        arguments=[
            '/world/bosporus_south_entrance/create'
            '@ros_gz_interfaces/srv/SpawnEntity',
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'boat_names',
            default_value='boat',
            description='Comma-separated Gazebo model names and ROS namespaces',
        ),
        DeclareLaunchArgument(
            'boat_spacing',
            default_value='25.0',
            description='Distance in meters between boats along the world Y axis',
        ),
        gazebo,
        spawn_bridge,
        OpaqueFunction(function=launch_boats),
    ])
