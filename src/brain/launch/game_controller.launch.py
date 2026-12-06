"""接收HL v12 / HSL v20；白名单可在启动时指定。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def receiver(context):
    allowed = LaunchConfiguration('game_control_ip').perform(context)
    enabled = LaunchConfiguration('enable_ip_white_list').perform(context).lower() == 'true'
    return [Node(package='brain', executable='game_controller_node', name='game_controller',
                 output='screen', parameters=[{
                     'port': int(LaunchConfiguration('port').perform(context)),
                     'enable_ip_white_list': enabled,
                     'ip_white_list': [allowed],
                 }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='3838'),
        DeclareLaunchArgument('game_control_ip', default_value='127.0.0.1'),
        DeclareLaunchArgument('enable_ip_white_list', default_value='false'),
        OpaqueFunction(function=receiver),
    ])
