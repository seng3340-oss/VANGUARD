from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = 'vanguard_interface'
    nodes = [
        DeclareLaunchArgument('record_events', default_value='true'),
        DeclareLaunchArgument('api_url', default_value='http://127.0.0.1:8000/api/events'),
        Node(package=package, executable='events', name='task_events', output='screen',
             condition=IfCondition(LaunchConfiguration('record_events')),
             parameters=[{'api_url': LaunchConfiguration('api_url'), 'task_only': True}]),
        Node(package=package, executable='task_manager', output='screen'),
    ]
    for name in ('robot2', 'robot8'):
        nodes.append(Node(package='vanguard_amr', executable='patrol', namespace=name, output='screen'))
    return LaunchDescription(nodes)
