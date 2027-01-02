"""전술 노드 전체: 로봇마다 scan_filter + 위치 추정 + Nav2 + tactical_search, 노트북에 mission_manager 와 지도 노드.

localization:=amcl (기본)  기존 맵을 불러와 위치를 잡고, map_compare 가 맵에 없던 물체를 찾는다
localization:=slam         맵 없이 시작해 SLAM 으로 지도를 만들고, map_merger 가 두 지도를 합친다

노트북 하나에 로봇 한 대씩 켤 때는 robot:=robot2 처럼 이름을 준다. 두 노트북의 zip 과 설정이 같아야 한다.
임무 판단(mission_manager)과 맵 비교(map_compare)는 전체에서 하나만 있어야 하므로, 1호 로봇을 켠 노트북에서만 켜진다.
"""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare

from nav2_common.launch import RewrittenYaml
from swat_tactics.core.geometry import Pose
from swat_tactics.core.site import load_site
from swat_tactics.load_parts import LoadParts
from swat_tactics.nav_params import build_amcl, build_nav2, build_slam


# (패키지, 플러그인, 이름, 토픽 바꾸기). 이 임무가 쓰지 않는 smoother, route, waypoint, docking 과 lifecycle_manager 는 뺐다
LOCALIZATION = [('nav2_map_server', 'nav2_map_server::MapServer', 'map_server', []), ('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl', [])]
NAVIGATION = [
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor', []),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', [])]


def one_process(robot, amcl, nav2, map_file, sim_time):
    """위치 추정과 Nav2 를 한 프로그램 안에서 켠다. 디스커버리 서버는 프로그램 수가 늘수록 훨씬 많은 정보를 보내서,
    따로 켜면(로봇마다 13개) launch 할 때 와이파이가 막힌다."""
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    files = [ParameterFile(RewrittenYaml(source_file=f, root_key=robot, param_rewrites={'autostart': 'false'}, convert_types=True), allow_substs=True) for f in (amcl, nav2)]
    extra = lambda name: [{'yaml_filename': map_file}] if name == 'map_server' else []
    return GroupAction([
        SetParameter('use_sim_time', sim_time), PushRosNamespace(robot),
        SetRemap(f'/{robot}/global_costmap/scan', f'/{robot}/scan'), SetRemap(f'/{robot}/local_costmap/scan', f'/{robot}/scan'),
        # costmap 은 controller, planner 안에서 만들어져 설정을 여기(프로그램 전체)에서 읽는다
        Node(package='rclcpp_components', executable='component_container_isolated', name='nav2_container', output='screen', parameters=files, remappings=tf),
        # 불러온 답을 놓쳐도 이어서 부른다(launch_ros 의 LoadComposableNodes 는 끝없이 기다린다)
        LoadParts(target_container=f'/{robot}/nav2_container', composable_node_descriptions=[
            ComposableNode(package=pkg, plugin=plugin, name=name, parameters=files + extra(name), remappings=tf + more)
            for pkg, plugin, name, more in LOCALIZATION + NAVIGATION])])


def setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    site_file, sim_time = get('site_file'), get('use_sim_time').lower() == 'true'
    common = [{'site_file': site_file, 'use_sim_time': sim_time}]
    nav2, site, slam = build_nav2('rpp', float(get('inflation_radius'))), load_site(site_file), get('localization') == 'slam'
    tb4 = lambda f: PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('turtlebot4_navigation'), 'launch', f]))
    robot_only, center = get('robot'), get('center')
    if robot_only and robot_only not in site.start:
        raise RuntimeError(f"robot:={robot_only} 이 {site_file} 의 로봇 이름 {list(site.start)} 에 없습니다")
    first = next(iter(site.start))
    begin = {r: site.map_pose.pose(p) for r, p in site.start.items()}       # 위치 추정의 시작 자리 (맵 좌표)
    if get('start_pose'):
        if not robot_only:
            raise RuntimeError('start_pose 는 robot:= 과 함께 쓴다')
        x, y, deg = map(float, get('start_pose').split())
        begin[robot_only] = Pose(x, y, math.radians(deg))
    out = [Node(package='swat_tactics', executable='map_merger' if slam else 'map_compare', output='screen', parameters=common),
           Node(package='swat_tactics', executable='mission_manager', output='screen', parameters=common + [{'known_map': not slam}])] if center == 'true' or center == 'auto' and robot_only in ('', first) else []
    for i, robot in enumerate(r for r in site.start if robot_only in ('', r)):     # 로봇 이름은 현장 yaml 에서 가져온다
        args = dict(namespace='/' + robot, use_sim_time=str(sim_time).lower(), autostart='false')       # 켜는 일은 nav_starter 가 한다
        local_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        if slam:                                        # 위치 추정에는 짝을 지운 라이다를 준다
            # 위치(TF)가 먼저 나와야 Nav2 가 켜진다. 한꺼번에 켜면 느린 노트북에서 시간 초과가 나서 차례로 켠다
            where = [GroupAction([SetRemap(f'/{robot}/scan', f'/{robot}/scan_filtered'),
                                  IncludeLaunchDescription(tb4('slam.launch.py'), launch_arguments=dict(params=build_slam(), **args).items())]),
                     TimerAction(period=5. + 12. * i, actions=[IncludeLaunchDescription(tb4('nav2.launch.py'), launch_arguments=dict(params_file=nav2, **args).items())])]
        else:
            where = [one_process(robot, build_amcl(begin[robot]), nav2, site.map_file, sim_time)]
        out += [*where,
                Node(package='swat_tactics', executable='nav_starter', namespace=robot, output='screen', parameters=[{'use_sim_time': sim_time, 'known_map': not slam}], remappings=local_tf),
                Node(package='swat_tactics', executable='scan_filter', namespace=robot, output='screen', parameters=common, remappings=local_tf),
                Node(package='swat_tactics', executable='tactical_search', namespace=robot, output='screen', parameters=common + [{'known_map': not slam, 'reverse': get('reverse').lower() == 'true'}], remappings=local_tf)]
    return out


def generate_launch_description():
    return LaunchDescription([
        # True 면 디스커버리 서버가 프로그램마다 전체 목록을 보낸다. 노드는 자기와 이어지는 것만 받으면 된다(ros2 topic list 같은 명령만 True 가 필요)
        SetEnvironmentVariable('ROS_SUPER_CLIENT', 'False'),
        DeclareLaunchArgument('site_file', default_value=PathJoinSubstitution([FindPackageShare('swat_tactics'), 'config', 'swat_real_site.yaml'])),
        DeclareLaunchArgument('robot', default_value='', description='이 노트북에서 켤 로봇 이름. 비우면 두 대 모두'),
        DeclareLaunchArgument('start_pose', default_value='', description="robot:= 로 한 대만 켤 때 그 로봇의 시작 자리 'x y 방향(도)', 맵 좌표. 비우면 현장 yaml 의 출발 자리"),
        DeclareLaunchArgument('reverse', default_value='false', description='가까운 뒤쪽 자리로 후진할지. 켜려면 Create 3 의 safety_override 를 backup_only 로 먼저 바꾼다'),
        DeclareLaunchArgument('center', default_value='auto', choices=['auto', 'true', 'false'], description='임무 판단과 맵 비교를 켤지. auto: 1호를 켠 노트북에서만'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('localization', default_value='amcl', choices=['amcl', 'slam'], description='amcl: 기존 맵 사용, slam: 맵 없이 시작'),
        DeclareLaunchArgument('inflation_radius', default_value='0.40', description='벽에서 떨어지려는 거리 m. 좁은 문을 못 지나면 줄인다'),
        OpaqueFunction(function=setup)])
