"""노드 gz_record: 가제보 위쪽 카메라 그림을 영상으로 남긴다(5 fps, 시뮬레이션 시간). 옆에 상태를 적을 수 있게 시각별 상태도 json 으로 남긴다."""
import json

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

from swat_interfaces.msg import MissionState
from swat_interfaces.ros import json_subscription


class Record(Node):
    def __init__(self):
        super().__init__('gz_record')
        self.out = self.declare_parameter('out', '/tmp/swat_gazebo.avi').value
        self.video, self.rows, self.state = None, [], None
        self.create_subscription(Image, '/gz/top', self.on_image, 10)
        json_subscription(self, MissionState, '/swat/mission_state', lambda m: setattr(self, 'state', m), 10)

    def on_image(self, m):
        if self.state is None or self.state.state == 'STANDBY':
            return
        if self.video is None:
            self.video = cv2.VideoWriter(self.out, cv2.VideoWriter_fourcc(*'MJPG'), 5., (m.width, m.height))
        self.video.write(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1])
        s = self.state
        self.rows.append(dict(t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, state=s.state, room=s.room, roles=list(s.roles), targets=[[t.label, t.confirmed] for t in s.targets]))
        if len(self.rows) % 25 == 0 or s.state == 'REPORT':
            json.dump(self.rows, open(self.out + '.json', 'w'))


def main():
    rclpy.init()
    node = Record()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if node.video is not None:
        node.video.release()


if __name__ == '__main__':
    main()
