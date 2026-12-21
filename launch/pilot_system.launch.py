from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_fleet(context):
    boat_count = int(LaunchConfiguration('boat_count').perform(context))
    if boat_count not in (2, 3, 4):
        raise ValueError('boat_count must be 2, 3 or 4')
    fleet_ids = [f'pilot_boat_{i}' for i in range(1, boat_count + 1)]
    noise_arg = LaunchConfiguration('dynamics_noise').perform(context).strip().lower()
    if noise_arg not in ('true', 'false'):
        raise ValueError('dynamics_noise must be true or false')
    seed = int(LaunchConfiguration('dynamics_seed').perform(context))
    shared_model = {name: float(LaunchConfiguration(name).perform(context))
                    for name in ('nomoto_K', 'nomoto_T', 'boat_length_m',
                                 'min_steering_speed_mps', 'surge_tau')}
    return [
        Node(
            package='final_project_me_48',
            executable=f'{name}.py',
            name=name,
            parameters=[{'fleet_ids': fleet_ids}, *(
                [shared_model] if name in ('boat_physics_node', 'boat_controller_node') else []
            ), *(
                [{'dynamics_noise': noise_arg == 'true', 'dynamics_seed': seed}]
                if name == 'boat_physics_node' else []
            ), *(
                [{'kd_yaw': float(LaunchConfiguration('kd_yaw').perform(context))}]
                if name == 'boat_controller_node' else []
            )],
            output='screen',
        )
        for name in (
            'boat_physics_node',
            'mapping_node',
            'mission_planner_node',
            'boat_controller_node',
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('boat_count', default_value='2',
                              description='Number of pilot boats (2, 3 or 4)'),
        DeclareLaunchArgument('dynamics_noise', default_value='true',
                              description='Apply Gaussian motion disturbances to unlocked boats'),
        DeclareLaunchArgument('dynamics_seed', default_value='48',
                              description='Independent pilot-boat disturbance seed'),
        DeclareLaunchArgument('nomoto_K', default_value='0.36'),
        DeclareLaunchArgument('nomoto_T', default_value='1.35'),
        DeclareLaunchArgument('boat_length_m', default_value='18.0'),
        DeclareLaunchArgument('min_steering_speed_mps', default_value='3.0'),
        DeclareLaunchArgument('surge_tau', default_value='1.5'),
        DeclareLaunchArgument('kd_yaw', default_value='10.0', description='Heading yaw-rate damping gain'),
        OpaqueFunction(function=_launch_fleet),
    ])
