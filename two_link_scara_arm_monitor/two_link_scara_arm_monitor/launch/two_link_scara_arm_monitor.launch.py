import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


MONITORS = ['angle_overshoot_monitor']


def _truthy(value):
    return str(value).lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    dashboard = _truthy(LaunchConfiguration('dashboard').perform(context))
    dashboard_monitor = LaunchConfiguration('dashboard_monitor').perform(context)
    dashboard_host = LaunchConfiguration('dashboard_host').perform(context)
    dashboard_port = LaunchConfiguration('dashboard_port').perform(context)
    fresh_session = _truthy(LaunchConfiguration('fresh_session').perform(context))
    session_id = LaunchConfiguration('session_id').perform(context)

    launch_oracle = _truthy(LaunchConfiguration('launch_oracle').perform(context))
    oracle_script = os.path.expanduser(LaunchConfiguration('oracle_script').perform(context))
    oracle_dir = os.path.expanduser(LaunchConfiguration('oracle_dir').perform(context)).strip()
    oracle_host = LaunchConfiguration('oracle_host').perform(context).strip()
    oracle_port = LaunchConfiguration('oracle_port').perform(context).strip()
    target1_deg = LaunchConfiguration('target1_deg').perform(context)
    target2_deg = LaunchConfiguration('target2_deg').perform(context)
    tol_deg = LaunchConfiguration('tol_deg').perform(context)

    if launch_oracle and not os.path.isfile(oracle_script):
        raise FileNotFoundError(
            f"Oracle betiği bulunamadı: {oracle_script} "
            "(farklı bir konumdaysa oracle_script:=... argümanını ver)"
        )

    if not oracle_dir:
        script_dir = os.path.dirname(os.path.abspath(oracle_script))
        if launch_oracle or os.path.isdir(script_dir):
            oracle_dir = script_dir
        else:
            oracle_dir = os.getcwd()
    os.makedirs(oracle_dir, exist_ok=True)

    client_host = '127.0.0.1' if oracle_host == '0.0.0.0' else oracle_host
    oracle_url = f'ws://{client_host}:{oracle_port}'

    monitor_nodes = []
    for index, monitor_id in enumerate(MONITORS):
        arguments = ['--oracle-url', oracle_url]
        wants_dashboard = dashboard and (
            dashboard_monitor == monitor_id
            or (dashboard_monitor == 'first' and index == 0)
        )
        if wants_dashboard:
            arguments.extend(['--dashboard', '--dashboard-host', dashboard_host, '--dashboard-port', dashboard_port])
            if fresh_session:
                arguments.append('--fresh-session')
            if session_id:
                arguments.extend(['--session-id', session_id])
        monitor_nodes.append(
            Node(
                package='two_link_scara_arm_monitor',
                executable=monitor_id,
                name=monitor_id,
                output='screen',
                cwd=oracle_dir,
                arguments=arguments,
            )
        )

    if not launch_oracle:
        return monitor_nodes

    oracle_process = ExecuteProcess(
        cmd=[
            'python3',
            oracle_script,
            '--host', oracle_host,
            '--port', oracle_port,
            '--target1-deg', target1_deg,
            '--target2-deg', target2_deg,
            '--tol-deg', tol_deg,
        ],
        cwd=oracle_dir,
        additional_env={'PYTHONUNBUFFERED': '1'},
        emulate_tty=True,
        output='screen',
    )

    # Oracle WebSocket portunun dinlemeye geçmesi için 1.5 sn bekleyip monitorü başlat
    return [
        oracle_process,
        TimerAction(period=1.5, actions=monitor_nodes),
    ]


def generate_launch_description():
    default_oracle_script = os.path.join(
        os.path.expanduser('~'),
        'ros2_ws_master',
        'src',
        'two_link_scara_arm_monitor',
        'two_link_scara_arm_monitor',
        'two_link_scara_arm_monitor',
        'angle_overshoot_oracle.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument('dashboard', default_value='false'),
        DeclareLaunchArgument('dashboard_monitor', default_value='first'),
        DeclareLaunchArgument('dashboard_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('dashboard_port', default_value='8765'),
        DeclareLaunchArgument('fresh_session', default_value='false'),
        DeclareLaunchArgument('session_id', default_value=''),
        DeclareLaunchArgument('launch_oracle', default_value='true'),
        DeclareLaunchArgument('oracle_script', default_value=default_oracle_script),
        DeclareLaunchArgument('oracle_dir', default_value=''),
        DeclareLaunchArgument('oracle_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('oracle_port', default_value='8080'),
        DeclareLaunchArgument('target1_deg', default_value='30.0'),
        DeclareLaunchArgument('target2_deg', default_value='30.0'),
        DeclareLaunchArgument('tol_deg', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])