"""로봇 없이 연습: 가상 로봇 두 대 + 실제 slam_toolbox + 실제 Nav2 + 전술 노드 전체."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    c = LaunchConfiguration
    return LaunchDescription([
        # 가상 로봇의 scan, odom, 이동 명령이 실제 로봇에 섞이지 않게 통신을 따로 쓴다 (실제 로봇: 도메인 8, 디스커버리 서버)
        SetEnvironmentVariable('ROS_DOMAIN_ID', EnvironmentVariable('SWAT_SIM_DOMAIN', default_value='77')),
        UnsetEnvironmentVariable('ROS_DISCOVERY_SERVER'), UnsetEnvironmentVariable('ROS_SUPER_CLIENT'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'),
        DeclareLaunchArgument('rate', default_value='1.0'), DeclareLaunchArgument('patrol', default_value='45.0'),
        DeclareLaunchArgument('out', default_value='/tmp/swat_result.json'),
        DeclareLaunchArgument('taped', default_value='false', description='투명 박스에 띠 테이프를 두른 경우'),
        DeclareLaunchArgument('world', default_value='temp', choices=['temp', 'demo', 'swat'], description='temp: 임시 공항 맵, demo: 시연장 도면, swat: SLAM 으로 딴 시연장 맵'),
        DeclareLaunchArgument('wall_error', default_value='0.0', description='demo 에서 실제 벽이 맵과 어긋난 정도 m'),
        DeclareLaunchArgument('localization', default_value='amcl', choices=['amcl', 'slam']),
        Node(package='swat_sim', executable='two_robots', output='screen',
             parameters=[{'world': c('world'), 'wall_error': ParameterValue(c('wall_error'), value_type=float), 'rate': ParameterValue(c('rate'), value_type=float), 'taped': ParameterValue(c('taped'), value_type=bool), 'map_is_site': ParameterValue(PythonExpression(["'", c('localization'), "' == 'amcl'"]), value_type=bool)}]),
        Node(package='swat_sim', executable='operator', output='screen', parameters=[{'world': c('world'), 'patrol': ParameterValue(c('patrol'), value_type=float), 'out': c('out')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('swat_tactics'), 'launch', 'tactics.launch.py'])),
                                 launch_arguments=dict(use_sim_time='true', localization=c('localization'),
                                                       site_file=PathJoinSubstitution([FindPackageShare('swat_tactics'), 'config', PythonExpression(["{'temp': 'temp_airport.yaml', 'demo': 'demo_site.yaml', 'swat': 'swat_map_site.yaml'}['", c('world'), "']"])])).items())])
