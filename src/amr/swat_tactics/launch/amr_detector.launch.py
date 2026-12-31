"""로봇 한 대용 AMR 카메라 탐지 실행 (기본: robot2).

예시:
  ros2 launch swat_tactics amr_detector.launch.py robot:=robot2
  ros2 launch swat_tactics amr_detector.launch.py robot:=robot8 show_gui:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    show_gui = LaunchConfiguration('show_gui').perform(context).lower() == 'true'
    use_gun = LaunchConfiguration('use_gun_model').perform(context).lower() == 'true'
    auto_undock = LaunchConfiguration('auto_undock').perform(context).lower() == 'true'
    verify_angle_deg = float(LaunchConfiguration('verify_angle_deg').perform(context))
    return [
        Node(
            package='swat_tactics',
            executable='amr_detector',
            namespace=robot,
            output='screen',
            parameters=[{
                'show_gui': show_gui,
                'use_gun_model': use_gun,
                'auto_undock': auto_undock,
                'verify_angle_deg': verify_angle_deg,
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='robot8', description='로봇 네임스페이스 (robot8 또는 robot2)'),
        DeclareLaunchArgument('show_gui', default_value='true', description='OpenCV 탐지 화면 표시 여부'),
        DeclareLaunchArgument('use_gun_model', default_value='true', description='2차 총 모델(RF-DETR) 사용 여부'),
        DeclareLaunchArgument('auto_undock', default_value='true', description='시작 전 도킹 상태 확인(도킹->언독 / 언독->도킹->언독)'),
        DeclareLaunchArgument('verify_angle_deg', default_value='25.0', description='hazard -> bag 확정용 다각도 확인 기준(도)'),
        OpaqueFunction(function=_setup),
    ])
