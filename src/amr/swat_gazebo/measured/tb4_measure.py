#!/usr/bin/env python3
"""TurtleBot 4 움직임 물리량 측정 (ROS 2 Jazzy).

정해진 동작을 시키고 odom 을 기록해 명령 지연, 가속, 감속, 멈추는 거리, 회전 지나침을 계산한다.
같은 파일을 실물과 아이작심 로봇에 똑같이 돌린 뒤 두 결과를 비교한다.

  실물      : python3 tb4_measure.py run --ns robot1 --out real.json
  아이작심  : python3 tb4_measure.py run --ns robot1 --out sim.json --sim
  비교      : python3 tb4_measure.py compare real.json sim.json

안전: 사방 2 m 가 빈 평평한 바닥에서, 옆에 사람이 서서 돌린다. Nav2 와 조종기(teleop)는 끈다.
      Ctrl+C 를 누르거나, 라이다가 가는 방향 0.45 m 안에서 무언가를 보거나, odom 이 0.5 초 끊기면 멈춘다.
"""
import argparse, json, math, sys, time
import numpy as np

STRAIGHT = [.13, .26]          # m/s (SR-03 평시, 출동)
SPIN = [.5, 1.0, 1.5]          # rad/s (최고 1.90)
HOLD = 2.5                     # 명령을 유지하는 시간 s
TAIL = 1.5                     # 멈춤 명령 뒤 기록하는 시간 s


# ------------------------------------------------------------------ 계산 (로봇 없이도 시험할 수 있다)
def ramp(t, t0, a, v0, v1):
    """t0 부터 일정한 가속 a 로 v0 에서 v1 까지 바뀌는 속도."""
    s = np.clip((t - t0) * a / max(abs(v1 - v0), 1e-9), 0, 1)
    return v0 + (v1 - v0) * s


def fit(t, v, v0, v1):
    """기록에 가장 잘 맞는 (지연, 가속)을 찾는다."""
    best = (1e9, 0., 0.)
    D, A = np.arange(0, .61, .02), np.geomspace(.1, 20, 60) * max(abs(v1 - v0), .05) / .26
    for _ in range(3):
        for d in D:
            for a in A:
                e = float(np.mean((ramp(t, d, a, v0, v1) - v) ** 2))
                if e < best[0]:
                    best = (e, float(d), float(a))
        D = np.clip(best[1] + np.linspace(-.02, .02, 9), 0, None)
        A = best[2] * np.linspace(.9, 1.1, 11)
    return best[1], best[2], math.sqrt(best[0])


def analyse(rows, cmd, kind):
    """rows: [t, x, y, yaw, v, w], t=0 이 출발 명령, HOLD 가 멈춤 명령."""
    r = np.array(rows, float)
    t, s = r[:, 0], r[:, 4 if kind == 'straight' else 5]
    m = (t > HOLD * .6) & (t < HOLD)
    top = float(np.median(s[m]))
    up, dn = (t >= 0) & (t < HOLD), (t >= HOLD)
    d1, a1, e1 = fit(t[up], s[up], 0., top)
    d2, a2, e2 = fit(t[dn] - HOLD, s[dn], top, 0.)
    pos = np.hypot(r[:, 1] - r[0, 1], r[:, 2] - r[0, 2]) if kind == 'straight' else np.abs(np.unwrap(r[:, 3]) - r[0, 3])
    stop = float(pos[-1] - np.interp(HOLD, t, pos))
    return dict(kind=kind, cmd=cmd, reached=abs(top), start_delay=d1, accel=a1, stop_delay=d2, decel=a2,
                stop_after=stop, total=float(pos[-1]), fit_error=max(e1, e2), hz=float((len(t) - 1) / (t[-1] - t[0])))


def summary(tests):
    out = {}
    for k in sorted({(q['kind'], abs(q['cmd'])) for q in tests}):
        g = [q for q in tests if (q['kind'], abs(q['cmd'])) == k]
        out[f'{k[0]}_{k[1]:g}'] = {n: dict(mean=float(np.mean([q[n] for q in g])), min=float(min(q[n] for q in g)), max=float(max(q[n] for q in g)), n=len(g))
                                   for n in ('reached', 'start_delay', 'accel', 'stop_delay', 'decel', 'stop_after')}
    return out


NAME = dict(reached='실제 속도', start_delay='출발 지연(s)', accel='가속', stop_delay='멈춤 지연(s)', decel='감속', stop_after='멈춤 명령 뒤 더 간 양')


def show(S, S2=None):
    for k, g in S.items():
        kind, c = k.split('_')
        print(f"\n[{'직진' if kind == 'straight' else '제자리 회전'} {c} {'m/s' if kind == 'straight' else 'rad/s'}]")
        for n, q in g.items():
            if S2 is None:
                print(f"  {NAME[n]}: 평균 {q['mean']:.3f} (최소 {q['min']:.3f}, 최대 {q['max']:.3f}, {q['n']}회)")
            elif k in S2:
                b = S2[k][n]['mean']
                ok = q['min'] * .9 <= b <= q['max'] * 1.1 or abs(b - q['mean']) < .02
                print(f"  {NAME[n]}: 실물 {q['mean']:.3f}, 시뮬 {b:.3f}  {'비슷함' if ok else '<- 맞춰야 함'}")


# ------------------------------------------------------------------ 로봇
def run(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    class M(Node):
        def __init__(s):
            super().__init__('tb4_measure', namespace=a.ns, parameter_overrides=[Parameter('use_sim_time', value=a.sim)])
            s.pub = s.create_publisher(Twist if a.twist else TwistStamped, 'cmd_vel', 10)
            s.o, s.oc, s.ow, s.sc, s.log, s.t0 = None, 0, 0., None, None, 0.
            s.create_subscription(Odometry, 'odom', s.odom, qos_profile_sensor_data)
            s.create_subscription(LaserScan, 'scan', s.scan, qos_profile_sensor_data)

        def now(s):
            return s.get_clock().now().nanoseconds * 1e-9

        def odom(s, m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            s.o = (p.x, p.y, 2 * math.atan2(q.z, q.w), m.twist.twist.linear.x, m.twist.twist.angular.z)
            s.oc, s.ow = s.oc + 1, time.monotonic()
            if s.log is not None:
                s.log.append((s.now() - s.t0,) + s.o)

        def scan(s, m):
            s.sc = m

        def send(s, v, w):
            m = Twist() if a.twist else TwistStamped()
            b = m if a.twist else m.twist
            if not a.twist:
                m.header.stamp, m.header.frame_id = s.get_clock().now().to_msg(), 'base_link'
            b.linear.x, b.angular.z = float(v), float(w)
            s.pub.publish(m)

        def blocked(s, v):
            """가는 방향 좌우 25도 안에 0.45 m 보다 가까운 것이 있는지."""
            if s.sc is None or v == 0:
                return False
            r = np.asarray(s.sc.ranges, float)
            g = s.sc.angle_min + np.arange(len(r)) * s.sc.angle_increment + math.radians(a.lidar_yaw)
            h = np.abs(np.angle(np.exp(1j * (g - (0 if v > 0 else math.pi))))) < math.radians(25)
            q = r[h & np.isfinite(r) & (r > max(.12, s.sc.range_min))]
            return len(q) > 2 and np.sort(q)[2] < .45

        def wait(s, sec):
            e = s.now() + sec
            while s.now() < e:
                rclpy.spin_once(s, timeout_sec=.02)

        def test(s, v, w):
            s.wait(.3)
            s.log, s.t0, stop, nxt = [], s.now(), False, 0.
            while (t := s.now() - s.t0) < HOLD + TAIL:
                go = t < HOLD
                if time.monotonic() - s.ow > .5:
                    s.halt(); s.log = None
                    raise RuntimeError('odom 이 0.5 초 넘게 끊겨 멈췄습니다. Wi-Fi 와 ROS_DOMAIN_ID 를 확인하세요.')
                if go and s.blocked(v):
                    s.halt(); s.log = None
                    print('  0.45 m 안에 장애물이 있어 멈췄습니다. 이 시험은 버립니다.')
                    return None
                if t >= nxt or (not go and not stop):
                    s.send(v if go else 0., w if go else 0.); nxt = t + .05; stop = not go
                rclpy.spin_once(s, timeout_sec=.005)
            log, s.log = s.log, None
            return log

        def turn(s):
            """기록하지 않고 180도 돈다. TB4 는 안전 기능 때문에 뒤로 오래 못 가서, 돌아서 앞으로 온다."""
            y, e, last = s.o[2], time.monotonic() + 20, s.o[2]
            done = 0.
            while done < math.pi - .03 and time.monotonic() < e and time.monotonic() - s.ow < .5:
                s.send(0., max(.25, min(1., 1.2 * (math.pi - done))))
                rclpy.spin_once(s, timeout_sec=.02)
                done += math.atan2(math.sin(s.o[2] - last), math.cos(s.o[2] - last)); last = s.o[2]
            s.halt()

        def halt(s):
            for _ in range(10):
                s.send(0., 0.)
                rclpy.spin_once(s, timeout_sec=.02)

    rclpy.init()
    n = M()
    tests, raw = [], []
    try:
        e = time.monotonic() + 8
        while (n.oc < 10 or n.sc is None) and time.monotonic() < e:
            rclpy.spin_once(n, timeout_sec=.1)
        if n.oc < 10:
            sys.exit(f"odom 이 오지 않습니다. 'ros2 topic list' 에서 /{a.ns}/odom 이 보이는지 확인하세요.")
        if n.sc is None:
            print('주의: scan 이 없어 장애물 자동 멈춤이 꺼져 있습니다.')
            if not a.yes and input('그래도 계속하려면 yes 를 치세요: ') != 'yes':
                return
        far = max(STRAIGHT) * HOLD + .3
        if not a.yes:
            input(f'로봇 앞 {far + 1:.1f} m, 뒤와 옆 1 m 가 비었는지 확인하고 Enter (멈춤은 Ctrl+C): ')
        plan = [('straight', v) for v in STRAIGHT for _ in range(2 * a.repeat)] + [('spin', s * w) for w in SPIN for _ in range(a.repeat) for s in (1, -1)]
        for i, (k, c) in enumerate(plan):
            if k == 'straight' and i:
                n.turn()
            log = n.test(c if k == 'straight' else 0., c if k == 'spin' else 0.)
            if not log or len(log) < 20:
                continue
            q = analyse(log, c, k)
            tests.append(q); raw.append(log)
            print(f"{i + 1}/{len(plan)} {'직진' if k == 'straight' else '회전'} {c:+.2f}: 지연 {q['start_delay']:.2f}s, 가속 {q['accel']:.2f}, 멈춤 뒤 {q['stop_after']:.3f}{'m' if k == 'straight' else 'rad'}")
    except RuntimeError as err:
        print(f'\n{err} 지금까지의 결과만 저장합니다.')
    except KeyboardInterrupt:
        print('\n중단했습니다. 지금까지의 결과만 저장합니다.')
    finally:
        if rclpy.ok():
            n.halt()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if tests:
        S = summary(tests)
        json.dump(dict(summary=S, tests=tests, raw=raw), open(a.out, 'w'))
        show(S)
        print(f'\n저장: {a.out}')


if __name__ == '__main__':
    P = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    try:
        import signal; signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    except (ImportError, AttributeError):
        pass
    U = P.add_subparsers(dest='do', required=True)
    r = U.add_parser('run')
    r.add_argument('--ns', default='', help='로봇 이름공간, 예: robot1')
    r.add_argument('--out', default='real.json')
    r.add_argument('--repeat', type=int, default=5, help='속도마다 왕복(좌우) 횟수')
    r.add_argument('--sim', action='store_true', help='아이작심의 /clock 을 쓴다')
    r.add_argument('--twist', action='store_true', help='cmd_vel 이 TwistStamped 가 아니라 Twist 일 때')
    r.add_argument('--lidar-yaw', type=float, default=90., help='라이다가 몸통에 돌아가 붙은 각도(도). TB4 기본 90')
    r.add_argument('--yes', action='store_true', help='확인 질문을 건너뛴다(시뮬용)')
    c = U.add_parser('compare')
    c.add_argument('real'); c.add_argument('sim')
    a = P.parse_args()
    if a.do == 'run':
        run(a)
    else:
        show(json.load(open(a.real))['summary'], json.load(open(a.sim))['summary'])
