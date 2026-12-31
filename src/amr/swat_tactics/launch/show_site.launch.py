"""자리 확인: 맵 위에 방, 문, 대기 자리, 순찰 지점, 출발 자세를 그린다. 로봇은 움직이지 않는다.

ros2 launch swat_tactics show_site.launch.py                 맵과 RViz 까지 켠다 (로봇 없이 확인)
ros2 launch swat_tactics show_site.launch.py only_marks:=true  이미 켜 둔 RViz 에 /swat/site_markers 만 보낸다
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from swat_tactics.core.site import load_site


def setup(context):
    site_file = LaunchConfiguration('site_file').perform(context)
    out = [Node(package='swat_tactics', executable='show_site', output='screen', parameters=[{'site_file': site_file}])]
    if LaunchConfiguration('only_marks').perform(context).lower() == 'true':
        return out
    # 로봇의 /map 과 섞이지 않게 이름을 따로 쓴다
    return out + [
        Node(package='nav2_map_server', executable='map_server', name='show_site_map', output='screen',
             parameters=[{'yaml_filename': load_site(site_file).map_file, 'topic_name': '/swat/show_map', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='show_site_lifecycle', output='screen',
             parameters=[{'autostart': True, 'node_names': ['show_site_map']}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('swat_tactics'), 'config', 'show_site.rviz'])])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('site_file', default_value=PathJoinSubstitution([FindPackageShare('swat_tactics'), 'config', 'swat_real_site.yaml'])),
        DeclareLaunchArgument('only_marks', default_value='false'),
        OpaqueFunction(function=setup)])
