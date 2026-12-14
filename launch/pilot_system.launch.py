from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='final_project_me_48',
            executable='boat_physics_node.py',
            name='boat_physics_node',
            output='screen',
        ),
        Node(
            package='final_project_me_48',
            executable='mapping_node.py',
            name='mapping_node',
            output='screen',
        ),
        Node(
            package='final_project_me_48',
            executable='mission_planner_node.py',
            name='mission_planner_node',
            output='screen',
        ),
        Node(
            package='final_project_me_48',
            executable='boat_controller_node.py',
            name='boat_controller_node',
            output='screen',
        ),
    ])
