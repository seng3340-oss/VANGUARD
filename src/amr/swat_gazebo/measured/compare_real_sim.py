"""실측과 가제보 측정을 중앙값으로 비교한다.  python3 compare_real_sim.py 실측.json 가제보.json"""
import json
import statistics as st
import sys

ROWS = [('0.13 m/s 명령 때 속도', 'straight', .13, 'reached', 'm/s', 3), ('0.26 m/s 명령 때 속도', 'straight', .26, 'reached', 'm/s', 3),
        ('움직이기까지 (0.26)', 'straight', .26, 'start_delay', '초', 3), ('가속 (0.26)', 'straight', .26, 'accel', 'm/s2', 2),
        ('감속 (0.26)', 'straight', .26, 'decel', 'm/s2', 2), ('정지 명령 뒤 더 간 거리 (0.13)', 'straight', .13, 'stop_after', 'cm', 1),
        ('정지 명령 뒤 더 간 거리 (0.26)', 'straight', .26, 'stop_after', 'cm', 1), ('1.0 rad/s 명령 때 회전', 'spin', 1., 'reached', 'rad/s', 3),
        ('회전 가속 (1.0)', 'spin', 1., 'accel', 'rad/s2', 1), ('정지 뒤 더 돈 각도 (1.0)', 'spin', 1., 'stop_after', '도', 1)]


def value(tests, kind, cmd, key, unit):
    v = [abs(t[key]) for t in tests if t['kind'] == kind and abs(abs(t['cmd']) - cmd) < .01]
    return st.median(v) * {'cm': 100, '도': 57.2958}.get(unit, 1) if v else float('nan')


if __name__ == '__main__':
    a, b = (json.load(open(f))['tests'] for f in sys.argv[1:3])
    print('| 항목 | 실물 | 가제보 | 차이 |\n|---|---|---|---|')
    for name, kind, cmd, key, unit, n in ROWS:
        x, y = value(a, kind, cmd, key, unit), value(b, kind, cmd, key, unit)
        print(f'| {name} | {x:.{n}f} {unit} | {y:.{n}f} {unit} | {y - x:+.{n}f} |')
