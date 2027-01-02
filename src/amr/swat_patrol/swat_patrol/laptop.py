"""laptop_a, laptop_b launch 가 함께 쓰는 부분: 로봇 한 대의 위치 추정, Nav2, 라이다 필터, 전술 노드를 켠다."""
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from .patrol_route import CONFIG


def robot_stack(robot, center):
    """swat 의 tactics.launch.py 를 이 로봇만, 도크에서 시작하게 켠다. center: 매니저와 맵 비교도 켤지 (두 노트북 중 한 곳만 True)"""
    with open(CONFIG, encoding='utf-8') as f:
        x, y, yaw = yaml.safe_load(f)['/**']['ros__parameters'][robot]['dock']
    return [
        SetEnvironmentVariable('ROS_SUPER_CLIENT', 'False'),
        DeclareLaunchArgument('reverse', default_value='true', description='작전 중 짧은 후진을 쓸지. 로봇의 후진 허용은 reverse_node 가 자동으로 한다'),
        DeclareLaunchArgument('inflation_radius', default_value='0.40', description='벽에서 떨어지려는 거리 m'),
        Node(package='swat_patrol', executable='reverse_node', namespace=robot, output='screen', condition=IfCondition(LaunchConfiguration('reverse'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(get_package_share_directory('swat_tactics') + '/launch/tactics.launch.py'),
            launch_arguments={'robot': robot, 'center': 'true' if center else 'false', 'start_pose': f'{x} {y} {yaw}',
                              'reverse': LaunchConfiguration('reverse'), 'inflation_radius': LaunchConfiguration('inflation_radius')}.items())]
