"""가제보 로봇의 물리 수치. 어디서 온 값인지 [사양] [URDF] [실측] [짐작] 으로 적는다.

[사양]  팀이 받은 TurtleBot 4 제원표
[URDF]  irobot_create_description, turtlebot4_description (제조사가 공개한 모델)
[실측]  2026-12-29 robot2, robot8 을 로봇당 50번씩 잰 기록 (measured/*.json)
[짐작]  아직 재지 않은 값
"""
MASS = 3.945                # kg [사양]
RADIUS = .17                # m  [사양] 342 x 339 mm
WHEEL_RADIUS = .03575       # m  [URDF] (제원표는 지름 72 mm)
WHEEL_GAP = .233            # m  [URDF]
WHEEL_WIDTH = .015          # m  [URDF]
WHEEL_MASS = .2             # kg [URDF]
CASTER_X = .125             # m  [URDF] 앞 보조 바퀴
V_MAX, W_MAX = .31, 1.90    # m/s, rad/s [사양] 안전 모드
WHEEL_MU, CASTER_MU = 1.0, .1       # 마찰 [URDF]. 시연장 바닥에서는 안 재 봄
COM = (.02, 0., .075)       # 무게중심 m [짐작] 몸통 값(앞으로 2.3 cm)과 위 상판을 합쳐 어림
LIDAR = (-.04, 0., .193)    # m  [URDF], 90도 돌아가 있음
LIDAR_RANGE = (.164, 12.)   # m  [URDF] RPLIDAR A1
LIDAR_HZ, LIDAR_RAYS = 7.5, 640
LIDAR_NOISE = .01           # m 표준편차 [짐작]
POSTS = [(.0306, .1143), (.0306, -.1143), (-.0761, .0907), (-.0761, -.0907)]     # 상판 기둥 [URDF]

# [실측] 로봇별 중앙값. start_delay 명령 뒤 움직이기까지 s, stop_delay 정지 명령 뒤 느려지기까지 s, m/s2, rad/s2
MEASURED_FILES = {'robot1': 'robot2_real.json', 'robot2': 'robot8_real.json'}      # 1호 = robot2, 2호 = robot8


def motion(path):
    """측정 파일에서 지연과 가감속을 읽는다. 한 번씩 크게 튀는 값이 있어 평균 대신 중앙값을 쓴다."""
    import json
    import statistics as st
    tests = json.load(open(path))['tests']
    fast = [t for t in tests if t['kind'] == 'straight' and t['cmd'] > .2]      # 0.13 은 너무 금방 끝나 가속이 부정확하다
    turn = [t for t in tests if t['kind'] == 'spin']
    m = lambda rows, k: st.median(t[k] for t in rows)
    return dict(start_delay=m(tests, 'start_delay'), stop_delay=m(tests, 'stop_delay'),
                accel=m(fast, 'accel'), decel=m(fast, 'decel'), turn_accel=m(turn, 'accel'), turn_decel=m(turn, 'decel'))
