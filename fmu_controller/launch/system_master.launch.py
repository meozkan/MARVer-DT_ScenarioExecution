import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_bridge_config = os.path.join(
        os.path.expanduser('~'),
        'ros2_ws',
        'src',
        'two_link_scara_arm_description',
        'config',
        'ros_gz_bridge.yaml',
    )

    # --- Launch Argümanları ---
    launch_sim_arg = DeclareLaunchArgument(
        'launch_sim',
        default_value='true',
        description='two_link_scara_arm_description/sim.launch.py dosyasını başlat (true/false)',
    )
    launch_bridge_arg = DeclareLaunchArgument(
        'launch_bridge',
        default_value='false',
        description='ros_gz_bridge düğümünü bu launch ile başlat (true/false)',
    )
    bridge_config_arg = DeclareLaunchArgument(
        'bridge_config',
        default_value=default_bridge_config,
        description='ros_gz_bridge.yaml dosyasının tam yolu',
    )
    use_action_server_arg = DeclareLaunchArgument(
        'use_action_server',
        default_value='true',
        description='true: fmu_action_server, false: fmu_node çalıştırır',
    )
    launch_client_arg = DeclareLaunchArgument(
        'launch_client',
        default_value='false',
        description='true: simülasyon ve sunucu açıldıktan 5 sn sonra hedefi otomatik gönderir',
    )
    teta1_deg_arg = DeclareLaunchArgument(
        'teta1_deg',
        default_value='30.0',
        description='1. eklem hedef açısı (derece)',
    )
    teta2_deg_arg = DeclareLaunchArgument(
        'teta2_deg',
        default_value='30.0',
        description='2. eklem hedef açısı (derece)',
    )
    dt_arg = DeclareLaunchArgument(
        'dt',
        default_value='0.001',
        description='FMU haberleşme adım büyüklüğü (s)',
    )
    controller_fmu_arg = DeclareLaunchArgument(
        'controller_fmu_name',
        default_value='TwoLink_Controller.fmu',
        description='Kontrolcü FMU dosya adı',
    )
    kinematics_fmu_arg = DeclareLaunchArgument(
        'kinematics_fmu_name',
        default_value='TwoLink_Kinematics.fmu',
        description='Kinematik FMU dosya adı',
    )
    kinematics_csv_arg = DeclareLaunchArgument(
        'kinematics_csv',
        default_value='FMU_Kinematics_data.csv',
        description='Kinematik CSV çıktı dosya adı',
    )

    dt_val = ParameterValue(LaunchConfiguration('dt'), value_type=float)
    teta1_deg_val = ParameterValue(LaunchConfiguration('teta1_deg'), value_type=float)
    teta2_deg_val = ParameterValue(LaunchConfiguration('teta2_deg'), value_type=float)

    auto_client_cond = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration('use_action_server'), "'.lower() == 'true' and '",
            LaunchConfiguration('launch_client'), "'.lower() == 'true'",
        ])
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('two_link_scara_arm_description'),
                'launch',
                'sim.launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('launch_sim')),
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': LaunchConfiguration('bridge_config')}],
        condition=IfCondition(LaunchConfiguration('launch_bridge')),
    )

    action_server_node = Node(
        package='fmu_controller',
        executable='fmu_action_server',
        name='fmu_action_server_node',
        output='screen',
        parameters=[{
            'fmu_name': LaunchConfiguration('controller_fmu_name'),
            'dt': dt_val,
            'joint1_name': 'joint1',
            'joint2_name': 'joint2',
            'position_tolerance': 0.01,
            'velocity_tolerance': 0.05,
            'settle_time': 0.5,
            'timeout': 30.0,
            'feedback_rate': 20.0,
        }],
        condition=IfCondition(LaunchConfiguration('use_action_server')),
    )

    direct_controller_node = Node(
        package='fmu_controller',
        executable='fmu_node',
        name='fmu_controller_node',
        output='screen',
        parameters=[{
            'fmu_name': LaunchConfiguration('controller_fmu_name'),
            'dt': dt_val,
            'target_teta1_deg': teta1_deg_val,
            'target_teta2_deg': teta2_deg_val,
            'joint1_name': 'joint1',
            'joint2_name': 'joint2',
            'manual_damping': 0.0,
        }],
        condition=UnlessCondition(LaunchConfiguration('use_action_server')),
    )

    kinematics_node = Node(
        package='fmu_kinematics',
        executable='kinematics_node',
        name='fmu_kinematics_node',
        output='screen',
        parameters=[{
            'fmu_name': LaunchConfiguration('kinematics_fmu_name'),
            'dt': dt_val,
            'joint1_name': 'joint1',
            'joint2_name': 'joint2',
            'output_topic': '/end_effector_position',
            'frame_id': 'world',
            'save_csv': True,
            'csv_filename': LaunchConfiguration('kinematics_csv'),
        }],
    )

    action_client_timer = TimerAction(
        period=5.0,
        condition=auto_client_cond,
        actions=[
            Node(
                package='fmu_controller',
                executable='fmu_action_client',
                name='fmu_controller_action_client',
                output='screen',
                parameters=[{
                    'teta1_deg': teta1_deg_val,
                    'teta2_deg': teta2_deg_val,
                }],
            )
        ],
    )

    return LaunchDescription([
        launch_sim_arg,
        launch_bridge_arg,
        bridge_config_arg,
        use_action_server_arg,
        launch_client_arg,
        teta1_deg_arg,
        teta2_deg_arg,
        dt_arg,
        controller_fmu_arg,
        kinematics_fmu_arg,
        kinematics_csv_arg,
        sim_launch,
        bridge_node,
        action_server_node,
        direct_controller_node,
        kinematics_node,
        action_client_timer,
    ])