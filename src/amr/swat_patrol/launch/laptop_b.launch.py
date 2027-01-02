"""노트북 B: robot8 만. 로봇을 도크에 꽂아 둔 채로 켠다. 비상이 선포되기 전에는 움직이지 않는다

ros2 launch swat_patrol laptop_b.launch.py

켜지는 것: amcl, Nav2, 라이다 필터, 전술 노드 (robot8)
매니저, 맵 비교, 도킹, 순찰은 노트북 A 에만 있다. robot8 의 라이다 켜기와 도킹도 A 의 dock_node 가 한다.
"""
from launch import LaunchDescription
from swat_patrol.laptop import robot_stack


def generate_launch_description():
    return LaunchDescription(robot_stack('robot8', center=False))
