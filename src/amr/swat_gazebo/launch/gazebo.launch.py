"""가제보 시연장 + 터틀봇4 두 대(사양, 실측값) + 진짜 AMCL, Nav2, 전술 노드.

  ros2 launch swat_gazebo gazebo.launch.py                 가제보 창을 띄우고 임무까지 자동으로
  ros2 launch swat_gazebo gazebo.launch.py gui:=false      창 없이
  ros2 launch swat_gazebo gazebo.launch.py mission:=false  로봇만 (직접 움직이거나 측정할 때)
"""
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup(context):
    on = lambda k: context.launch_configurations[k].lower() == 'true'
    from swat_gazebo.world import world
    f = tempfile.NamedTemporaryFile('w', suffix='.sdf', prefix='swat_', delete=False, encoding='utf-8')
    f.write(world(record=on('record'), open_floor=on('open_floor')))
    f.close()
    gz = ['gz', 'sim', '-r', f.name] + ([] if on('gui') else ['-s', '--headless-rendering'])
    bridge = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remap, out = [], []
    for r in ('robot1', 'robot2'):
        bridge += [f'/gz/{r}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', f'/gz/{r}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                   f'/gz/{r}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', f'/gz/{r}/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry']
        remap += [(f'/gz/{r}/scan', f'/{r}/scan')]
        out.append(Node(package='swat_gazebo', executable='gz_base', namespace=r, output='screen', parameters=[{'use_sim_time': True}], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
    if on('record'):
        bridge.append('/gz/top@sensor_msgs/msg/Image[gz.msgs.Image')
        out.append(Node(package='swat_gazebo', executable='gz_record', output='screen', parameters=[{'use_sim_time': True, 'out': context.launch_configurations['out'].replace('.json', '') + '.avi'}]))
    out += [ExecuteProcess(cmd=gz, output='screen'), Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge, remappings=remap, output='screen')]
    if on('mission'):
        out += [Node(package='swat_gazebo', executable='gz_judge', output='screen', parameters=[{'use_sim_time': True}]),
                Node(package='swat_sim', executable='operator', output='screen', parameters=[{'world': 'swat', 'patrol': float(context.launch_configurations['patrol']), 'out': context.launch_configurations['out']}]),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('swat_tactics'), 'launch', 'tactics.launch.py'])),
                                         launch_arguments=dict(use_sim_time='true', site_file=PathJoinSubstitution([FindPackageShare('swat_tactics'), 'config', 'swat_map_site.yaml'])).items())]
    return out


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        # 실제 로봇(도메인 8, 디스커버리 서버)에 명령이 섞이지 않게 통신을 따로 쓴다
        SetEnvironmentVariable('ROS_DOMAIN_ID', EnvironmentVariable('SWAT_SIM_DOMAIN', default_value='77')),
        UnsetEnvironmentVariable('ROS_DISCOVERY_SERVER'), UnsetEnvironmentVariable('ROS_SUPER_CLIENT'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'),
        arg('gui', default_value='true'), arg('mission', default_value='true'), arg('record', default_value='false', description='위에서 본 카메라 영상도 내보내기'),
        arg('open_floor', default_value='false', description='벽 없는 넓은 바닥 (실측과 비교할 때)'),
        arg('patrol', default_value='45.0'), arg('out', default_value='/tmp/swat_gazebo_result.json'),
        OpaqueFunction(function=setup)])
