from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package = 'vanguard_interface'
    nodes = [Node(package=package, executable='task_manager', output='screen')]
    for name in ('robot2', 'robot8'):
        nodes.append(Node(package=package, executable='dock_adapter', namespace=name, output='screen'))
    return LaunchDescription(nodes)
