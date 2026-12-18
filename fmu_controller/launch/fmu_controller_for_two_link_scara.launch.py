from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fmu_controller',
            # executable='fmu_node',
            executable='fmu_action_server',
            name='fmu_action_server_node',
            output='screen',
            parameters=[{
                'fmu_name': 'TwoLink_Controller.fmu',
                'dt': 0.001,
                'joint1_name': 'joint1',
                'joint2_name': 'joint2',
                'position_tolerance': 0.01,
                'velocity_tolerance': 0.05,
                'settle_time': 0.5,
                'timeout': 30.0,
                'feedback_rate': 20.0,
            }],
        ),
    ])