from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fmu_kinematics',
            executable='kinematics_node',
            name='fmu_kinematics_node',
            output='screen',
            parameters=[{
                'fmu_name': 'TwoLink_Kinematics.fmu',
                'dt': 0.001,
                'joint1_name': 'joint1',
                'joint2_name': 'joint2',
                'output_topic': '/end_effector_position',
                'frame_id': 'world',
                'save_csv': True,
                'csv_filename': 'FMU_Kinematics_data.csv',
            }],
        ),
    ])
