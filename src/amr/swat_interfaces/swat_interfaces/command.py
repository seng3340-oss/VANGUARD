"""터미널에서 관제 명령 보내기.

ros2 run swat_interfaces command declare_emergency 2.46 0.23      사건 선포 (맵 좌표 x y)
ros2 run swat_interfaces command start_patrol
ros2 run swat_interfaces command stop
"""
import argparse
import sys
import time

import rclpy

from .ros import FIELDS, CommandClient


def main():
    names = {t.rsplit('/', 1)[1]: t for t in FIELDS}
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('name', choices=names)
    a.add_argument('values', nargs='*', type=float)
    a = a.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    topic = names[a.name]
    if len(a.values) != len(FIELDS[topic]):
        sys.exit(f"{a.name} 뒤에 숫자 {len(FIELDS[topic])}개가 필요합니다: {' '.join(FIELDS[topic]) or '없음'}")
    rclpy.init()
    node = rclpy.create_node('swat_command')
    client, answer, end, sent, ident = CommandClient(node, topic), [], time.monotonic() + 15, 0., None
    while not answer and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
        if client.ready() and time.monotonic() - sent > 2:      # 답이 없으면 같은 번호로 다시 보낸다. 두 번 실행되지는 않는다
            sent, ident = time.monotonic(), client.send(lambda ok, text: answer.append((ok, text)), ident, **dict(zip(FIELDS[topic], a.values)))
    node.destroy_node()
    rclpy.shutdown()
    if not answer:
        sys.exit('답이 없습니다. mission_manager(robot8 노트북의 launch)가 켜져 있는지, 통신 설정이 같은지 확인하세요.')
    print(f"{'성공' if answer[0][0] else '실패'}: {answer[0][1]}")
    sys.exit(not answer[0][0])


if __name__ == '__main__':
    main()
