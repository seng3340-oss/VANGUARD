"""설치된 turtlebot4_navigation 의 nav2.yaml, slam.yaml 을 읽어 이 임무에 맞는 값만 바꾼 파일을 만든다."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

# 수업에서 쓰는 기본 제어기(MPPI)는 가구 모서리 앞에서 몸을 돌리지 못하고 서 있는 일이 있어,
# 제자리에서 먼저 돌고 경로를 그대로 따라가는 Regulated Pure Pursuit 를 기본으로 쓴다
RPP = dict(
    plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    # 바라보고 가는 점이 멀면 모서리를 질러가 벽에 20 cm 까지 붙고, 거기서 "부딪힌다"며 10초 넘게 섰다. 0.27 -> 0.22 m
    desired_linear_vel=.26, lookahead_dist=.22, use_velocity_scaled_lookahead_dist=False, transform_tolerance=.2,
    min_approach_linear_velocity=.06, approach_velocity_scaling_dist=.25, use_rotate_to_heading=True,
    # 출발 전에 길 쪽으로, 도착 뒤에 볼 쪽으로 크게 도는 것은 tactical_search 가 Spin 으로 한다. 여기서는 길에서 20도 넘게 어긋났을 때 제자리에서 다시 맞춘다
    # 도는 속도 x 늦는 시간(실물 0.3초 안팎)이 이 각도보다 커지면 목표를 지나쳤다 되돌기를 되풀이한다. 0.8 rad/s 에 0.25 rad 이면 가상에서도 1분을 좌우로만 돌았다
    # 반대로 이 각도가 35도로 크면 기둥 끝에서 어긋난 채 활처럼 돌려다 "부딪힌다"며 10초 넘게 섰다
    # max_angular_accel 이 작으면 안 된다. 제어기는 '방금 측정한 회전 속도'에서 한 주기에 이 값 x 0.05초만큼만 바꾸는데, 무선으로 측정값이 0.3초 늦으면
    # 1.5 rad/s2 가 실제로는 훨씬 느려져, 도는 방향을 바꾸거나 멈추는 데 몇 초가 걸린다(실물에서 66 cm 가는 39초 중 26초를 돎). 급하게 서는 것은 뒤의 velocity_smoother 가 막는다
    rotate_to_heading_angular_vel=.55, rotate_to_heading_min_angle=.35, max_angular_accel=10., allow_reversing=False,
    use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1., use_regulated_linear_velocity_scaling=True,
    regulated_linear_scaling_min_radius=.45, regulated_linear_scaling_min_speed=.1, use_cost_regulated_linear_velocity_scaling=False)


# 비슷하게 생긴 방을 같은 곳으로 착각하면 지도가 한 번에 2 m 가까이 어긋난다(가상 층에서 확인).
# 확실할 때만 '전에 온 곳'으로 인정하도록 기준을 높이고, 찾는 범위를 좁힌다
SLAM = dict(loop_match_minimum_chain_size=20, loop_match_minimum_response_coarse=.55, loop_match_minimum_response_fine=.7,
            loop_match_maximum_variance_coarse=1., loop_search_maximum_distance=2., loop_search_space_dimension=3.)

# 기본 방식은 1초마다 길을 새로 내는데, 좁은 곳에서 짝이 움직이면 왼쪽 길과 오른쪽 길이 번갈아 나와 제자리에서 10초 넘게 좌우로 돌았다(가제보).
# 가던 길이 막혔을 때만 새로 낸다. 설치된 Nav2 에 이 파일이 없으면 기본 방식을 그대로 쓴다
KEEP_PATH = 'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml'


def _load(name):
    path = os.path.join(get_package_share_directory('turtlebot4_navigation'), 'config', name)
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def _save(p, kind):
    out = tempfile.NamedTemporaryFile('w', prefix=f'swat_{kind}_', suffix='.yaml', delete=False, encoding='utf-8')
    with out as f:
        yaml.safe_dump(p, f)
    return out.name


def build_slam():
    p = _load('slam.yaml')
    p['slam_toolbox']['ros__parameters'].update(SLAM)
    return _save(p, 'slam')


def build_amcl(start):
    """기존 맵에서 위치 잡기. start: 맵 좌표의 출발 자세. 사람이 놓을 때의 작은 오차는 AMCL 이 고친다."""
    p = _load('localization.yaml')
    p['amcl']['ros__parameters'].update(
        scan_topic='scan_filtered', laser_max_range=12., max_beams=120, update_min_d=.1, update_min_a=.1, sigma_hit=.1,
        set_initial_pose=True, always_reset_initial_pose=True, initial_pose=dict(x=start.x, y=start.y, z=0., yaw=start.yaw))
    return _save(p, 'amcl')


def build_nav2(controller='rpp', inflation=.40):
    p = _load('nav2.yaml')
    c = p['controller_server']['ros__parameters']
    c['failure_tolerance'] = 2.                           # 좁은 틈에서 잠깐 막혀도 새 경로(1초마다)를 기다린다. 기본 0.3초면 바로 포기하고 10초 넘게 복구 동작을 한다
    c['general_goal_checker'].update(xy_goal_tolerance=.08, yaw_goal_tolerance=3.2)      # 방향은 도착한 뒤 Spin 으로 맞춘다
    # 거의 제자리에서 돌기만 하는 이동도 '진행 중'으로 인정한다
    c['progress_checker'] = dict(plugin='nav2_controller::PoseProgressChecker', required_movement_radius=.15,
                                 required_movement_angle=.3, movement_time_allowance=8.)
    tree = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees', KEEP_PATH)
    if os.path.exists(tree):
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = tree
    if controller == 'rpp':
        c['FollowPath'] = dict(RPP)
        # 짧은 후진 전용. 제자리 회전과 후진 허용은 함께 켤 수 없어 따로 둔다. 카메라에 안 보이는 쪽으로 가므로 0.16 m/s 로 천천히
        c['controller_plugins'] = ['FollowPath', 'Back', 'Out']
        c['Back'] = dict(RPP, desired_linear_vel=.16, allow_reversing=True, use_rotate_to_heading=False)
        # 모서리에 바짝 붙어 막혔을 때 벽에서 떨어지는 30 cm 전용. 이 제어기의 부딪힘 검사는 붙어 있는 동안 늘 "부딪힌다"고 해서 끈다.
        # 라이다로 바로 앞을 보고 세우는 collision_monitor 는 그대로 켜져 있다. 0.12 m/s 로 천천히
        c['Out'] = dict(RPP, desired_linear_vel=.12, regulated_linear_scaling_min_speed=.08, use_collision_detection=False)
    # 기본값(True)은 명령 하나마다 '지금 이 순간'의 오도메트리 위치가 올 때까지 최대 0.2초 기다리고, 못 받으면 로봇을 세운다. 무선에서는 위치가 늘 조금 늦어 멈칫거렸다(실물 작은 방 39번).
    # False 면 마지막 라이다를 그대로 쓴다. 0.26 m/s 에서 라이다가 0.15초 묵어도 차이는 4 cm. 라이다가 1초 넘게 안 오면 서는 것은 그대로다
    p['collision_monitor']['ros__parameters']['base_shift_correction'] = False
    for name in ('local_costmap', 'global_costmap'):
        q = p[name][name]['ros__parameters']
        q['inflation_layer'].update(inflation_radius=float(inflation), cost_scaling_factor=3.)         # 경로가 모서리에 붙지 않고 틈 가운데로 가게 한다
        if name == 'local_costmap':
            q['footprint_padding'] = 0.                   # 몸 모양 값에 이미 1.8 cm 여유가 들어 있다(실제 반지름 17.1, 모양 18.9 cm). 1 cm 를 더 붙이는 기본값 때문에 모서리 옆에서 갇혔다
            q['resolution'] = .03                         # 기본 6 cm 칸은 63 cm 틈을 실제보다 좁게 본다
            q['plugins'] = [v for v in q['plugins'] if v != 'static_layer']     # 가까운 벽은 라이다로만 본다. 맵과 위치가 몇 cm 어긋나면 벽이 두 겹이 되어 갇힌다
        q['initial_transform_timeout'] = 60.              # 켜질 때 TF 를 기다리는 시간. 기본 1초는 두 대를 함께 켜면 모자란다
        # tactical_search 가 보내는 가상 장애물(짝의 실제 크기, 투명 박스, 위험 물건 둘레)도 피하게 한다
        # 라이다 층과 따로 두고 0.2초마다 지우고 다시 그린다. 라이다 층에 함께 넣으면 짝이 지나간 자국이 벽처럼 남아, 빈 길을 두고 돌아가거나 그 앞에서 망설였다
        q['plugins'] = [v for v in q['plugins'] if v != 'inflation_layer'] + ['virtual_layer', 'inflation_layer']
        common = dict(data_type='PointCloud2', max_obstacle_height=2., min_obstacle_height=0., obstacle_min_range=0., raytrace_min_range=0., expected_update_rate=0.)
        q['virtual_layer'] = dict(
            plugin='nav2_costmap_2d::ObstacleLayer', enabled=True, observation_sources='virtual virtual_wipe',
            virtual=dict(common, topic='virtual_obstacles', marking=True, clearing=False, obstacle_max_range=6., raytrace_max_range=6.),
            virtual_wipe=dict(common, topic='virtual_wipe', marking=False, clearing=True, obstacle_max_range=6., raytrace_max_range=6.))
    # 라이다가 모서리에서 잘못 찍은 점 하나가 길 찾는 지도에 벽처럼 남아 빈 길을 돌아가게 했다. 한 칸짜리 점은 길 찾기에서만 뺀다. 가까운 충돌 검사(local_costmap)는 그대로 둔다
    g = p['global_costmap']['global_costmap']['ros__parameters']
    g['plugins'].insert(-1, 'denoise_layer')
    g['denoise_layer'] = dict(plugin='nav2_costmap_2d::DenoiseLayer', enabled=True, minimal_group_size=2, group_connectivity_type=8)
    return _save(p, 'nav2')
