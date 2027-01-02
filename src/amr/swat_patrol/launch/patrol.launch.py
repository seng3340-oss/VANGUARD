"""dock_node 와 patrol_node 를 함께 켠다. 로봇이 움직인다. 멈추려면 Ctrl+C 한 번

ros2 launch swat_patrol patrol.launch.py alone:=true    매니저 없이 순찰만 한 바퀴
ros2 launch swat_patrol patrol.launch.py                매니저(mission_manager)와 함께
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    patrol = Node(package='swat_patrol', executable='patrol_node', output='screen', sigterm_timeout='15', sigkill_timeout='15',
                  parameters=[{'alone': ParameterValue(LaunchConfiguration('alone'), value_type=bool)}])
    return LaunchDescription([
        DeclareLaunchArgument('alone', default_value='false', description='true: 매니저 없이 순찰만 한 바퀴'),
        Node(package='swat_patrol', executable='dock_node', output='screen', sigterm_timeout='15', sigkill_timeout='15'),
        patrol,
        RegisterEventHandler(OnProcessExit(target_action=patrol, on_exit=[Shutdown(reason='순찰 끝')]))])
