"""터미널에서 관제 명령 보내기.

ros2 run swat_interfaces command --help
실제 명령은 서비스 연결을 확인한 뒤 한 번만 호출한다. 좌표 단위는 미터다.
"""
import argparse
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args

from .ros import FIELDS, CommandClient


def main():
    # 서비스 요청 명세로 명령별 인자 수를 결정한다. Trigger의 빈 요청과
    # DeclareEmergency의 x, y 요청이 다른 코드에서 서로 어긋나지 않도록 한다.
    names = {t.rsplit('/', 1)[1]: t for t in FIELDS}
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('name', choices=names)
    parser.add_argument('values', nargs='*', type=float)
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    topic = names[options.name]
    if len(options.values) != len(FIELDS[topic]):
        sys.exit(f"{options.name} 뒤에 숫자 {len(FIELDS[topic])}개가 필요합니다: {' '.join(FIELDS[topic]) or '없음'}")
    rclpy.init()
    node = rclpy.create_node('swat_command')
    # 서비스에 전달된 요청을 응답이 늦다는 이유로 다시 전송하면 동일 명령이
    # 두 번 실행될 수 있다. 서버 연결을 기다리고 한 번 보낸 뒤 응답만 기다린다.
    answer = []
    try:
        client = CommandClient(node, topic)
        deadline = time.monotonic() + 15
        while rclpy.ok() and not client.ready() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if client.ready():
            fields = dict(zip(FIELDS[topic], options.values))
            client.send(lambda ok, text: answer.append((ok, text)), **fields)
        while rclpy.ok() and not answer and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if not answer:
        sys.exit(f"{topic} 서비스가 연결되지 않았거나 응답이 지연됐습니다.")
    print(f"{'성공' if answer[0][0] else '실패'}: {answer[0][1]}")
    sys.exit(not answer[0][0])


if __name__ == '__main__':
    main()
