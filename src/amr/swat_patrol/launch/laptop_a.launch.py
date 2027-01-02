"""노트북 A: robot2 + 매니저 + 맵 비교 + 도킹 + 순찰. 두 로봇을 모두 도크에 꽂아 둔 채로 켠다

ros2 launch swat_patrol laptop_a.launch.py                 Nav2 가 다 켜지면 robot2 가 스스로 순찰을 시작한다 (로봇이 움직인다)
ros2 launch swat_patrol laptop_a.launch.py patrol:=false   순찰 없이 켠다. 이때 비상 선포하면 /swat/patrol_stopped 를 사람이 불러야 출동한다

켜지는 것: amcl, Nav2, 라이다 필터, 전술 노드 (robot2) / mission_manager, map_compare, dock_node, patrol_node (전체에 하나)
robot8 은 노트북 B 에서 laptop_b.launch.py 로 켠다.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from swat_patrol.laptop import robot_stack


def generate_launch_description():
    stop = dict(output='screen', sigterm_timeout='15', sigkill_timeout='15')        # 끌 때 하던 이동을 취소할 시간을 준다
    return LaunchDescription([
        *robot_stack('robot2', center=True),
        DeclareLaunchArgument('patrol', default_value='true', description='평시 순찰을 할지'),
        # 도크에 꽂힌 두 로봇의 라이다가 꺼져 있으면 켠다. 그래야 위치를 잡고 Nav2 가 켜진다
        Node(package='swat_patrol', executable='dock_node', parameters=[{'lidar_on_start': True}], **stop),
        # 순찰 전용 느린 회전. Nav2 의 회전 기능은 속도를 하나만 가질 수 있어, 작전용(1.0 rad/s)은 그대로 두고 하나를 더 켠다
        LifecycleNode(package='nav2_behaviors', executable='behavior_server', name='patrol_behavior', namespace='robot2', autostart=True, output='screen',
                      parameters=[get_package_share_directory('swat_patrol') + '/config/patrol_spin.yaml'],
                      remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('cmd_vel', 'cmd_vel_nav')], condition=IfCondition(LaunchConfiguration('patrol'))),
        Node(package='swat_patrol', executable='patrol_node', condition=IfCondition(LaunchConfiguration('patrol')), **stop)])
