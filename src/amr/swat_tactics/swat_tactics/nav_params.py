"""설치된 turtlebot4_navigation 의 nav2.yaml, slam.yaml 을 읽어 이 임무에 맞는 값만 바꾼 파일을 만든다."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

# 수업에서 쓰는 기본 제어기(MPPI)는 가구 모서리 앞에서 몸을 돌리지 못하고 서 있는 일이 있어,
# 제자리에서 먼저 돌고 경로를 그대로 따라가는 Regulated Pure Pursuit 를 기본으로 쓴다
RPP = dict(
    plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    desired_linear_vel=.26, lookahead_dist=.27, use_velocity_scaled_lookahead_dist=False, transform_tolerance=.2,
    min_approach_linear_velocity=.06, approach_velocity_scaling_dist=.35, use_rotate_to_heading=True,
    # 실물은 명령이 0.14초 늦게 먹는다(실측). 1.0 rad/s 로 돌면 목표를 지나쳐 좌우로 흔들려서(가제보에서 확인), 천천히 돌고 끝에서 미리 줄인다
    rotate_to_heading_angular_vel=.7, rotate_to_heading_min_angle=.25, max_angular_accel=1., allow_reversing=False,
    # 0.45 이면 기둥 끝에서 26도 어긋난 채 활처럼 돌려다 "부딪힌다"고 판단해 14~25초 서 있었다. 0.25 면 제자리에서 먼저 맞춘다
    use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1., use_regulated_linear_velocity_scaling=True,
    regulated_linear_scaling_min_radius=.45, regulated_linear_scaling_min_speed=.1, use_cost_regulated_linear_velocity_scaling=False)


# 비슷하게 생긴 방을 같은 곳으로 착각하면 지도가 한 번에 2 m 가까이 어긋난다(가상 층에서 확인).
# 확실할 때만 '전에 온 곳'으로 인정하도록 기준을 높이고, 찾는 범위를 좁힌다
SLAM = dict(loop_match_minimum_chain_size=20, loop_match_minimum_response_coarse=.55, loop_match_minimum_response_fine=.7,
            loop_match_maximum_variance_coarse=1., loop_search_maximum_distance=2., loop_search_space_dimension=3.)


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
    c['general_goal_checker'].update(xy_goal_tolerance=.08, yaw_goal_tolerance=.15)
    # 거의 제자리에서 돌기만 하는 이동도 '진행 중'으로 인정한다
    c['progress_checker'] = dict(plugin='nav2_controller::PoseProgressChecker', required_movement_radius=.15,
                                 required_movement_angle=.3, movement_time_allowance=8.)
    if controller == 'rpp':
        c['FollowPath'] = dict(RPP)
    for name in ('local_costmap', 'global_costmap'):
        q = p[name][name]['ros__parameters']
        q['inflation_layer'].update(inflation_radius=float(inflation), cost_scaling_factor=3.)         # 경로가 모서리에 붙지 않고 틈 가운데로 가게 한다
        if name == 'local_costmap':
            q['resolution'] = .03                         # 기본 6 cm 칸은 63 cm 틈을 실제보다 좁게 본다
            q['plugins'] = [v for v in q['plugins'] if v != 'static_layer']     # 가까운 벽은 라이다로만 본다. 맵과 위치가 몇 cm 어긋나면 벽이 두 겹이 되어 갇힌다
        q['initial_transform_timeout'] = 60.              # 켜질 때 TF 를 기다리는 시간. 기본 1초는 두 대를 함께 켜면 모자란다
        # tactical_search 가 보내는 가상 장애물(짝의 실제 크기, 투명 박스, 위험 물건 둘레)도 피하게 한다
        layer = q['voxel_layer' if 'voxel_layer' in q else 'obstacle_layer']
        layer['observation_sources'] = 'scan virtual'
        layer['virtual'] = dict(topic='virtual_obstacles', data_type='PointCloud2', marking=True, clearing=False, max_obstacle_height=2.,
                                min_obstacle_height=0., obstacle_max_range=6., obstacle_min_range=0., expected_update_rate=0.)
    return _save(p, 'nav2')
