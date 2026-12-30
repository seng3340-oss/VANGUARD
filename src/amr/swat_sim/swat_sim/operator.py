"""시험용 관제 요원 역할: 준비되면 순찰을 시작하고, patrol 초 뒤 테러 상황을 선포한다. 끝나면 결과를 저장한다."""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from swat_interfaces.msg import MissionState, TacticalStatus
from swat_interfaces.srv import DeclareEmergency

from .worlds import WORLDS


class Operator(Node):
    def __init__(self):
        super().__init__('operator')
        self.patrol = self.declare_parameter('patrol', 45.).value
        self.out = self.declare_parameter('out', '/tmp/swat_result.json').value
        self.target = WORLDS[self.declare_parameter('world', 'temp').value]
        self.target = self.target.to_map(*self.target.goal)
        self.a, self.b = self.create_client(Trigger, '/swat/start_patrol'), self.create_client(DeclareEmergency, '/swat/declare_emergency')
        self.t, self.started, self.declared, self.state, self.track = 0., None, False, None, []
        self.create_subscription(String, '/swat_sim/truth', self.on_truth, 10)
        self.create_subscription(MissionState, '/swat/mission_state', self.on_state, 10)
        self.est = {}                                    # 로봇이 스스로 생각하는 위치(채점용)
        for r in ('robot1', 'robot2'):
            self.create_subscription(TacticalStatus, f'/{r}/tactical_status', lambda m, r=r: self.est.update({r: [round(m.x, 3), round(m.y, 3), round(m.yaw, 3)]}) if m.ready else None, 10)
        self.create_timer(1., self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_truth(self, m):
        d = json.loads(m.data)
        self.t = d['t']
        s = self.state
        self.track.append(dict(d, est=dict(self.est), state=s.state if s else '', mode=s.mode if s else 0, room=s.room if s else '', roles=list(s.roles) if s else [],
                               targets=[[t.label, t.confirmed, round(t.x, 2), round(t.y, 2)] for t in s.targets] if s else []))

    def on_state(self, m):
        self.state = m
        if m.state == 'REPORT' and self.declared:
            if self.track:                               # 마지막 보고의 확정 여부까지 기록에 남긴다
                self.track[-1]['targets'] = [[t.label, t.confirmed, round(t.x, 2), round(t.y, 2)] for t in m.targets]
            json.dump(dict(done=list(m.rooms_done), time=self.t, track=self.track), open(self.out, 'w'))
            self.get_logger().info(f'결과 저장 {self.out}')
            raise SystemExit

    def tick(self):
        if self.started is None and self.a.service_is_ready():
            self.a.call_async(Trigger.Request()).add_done_callback(self.on_started)
        elif self.started is not None and not self.declared and self.t - self.started > self.patrol:
            self.declared = True
            self.b.call_async(DeclareEmergency.Request(x=self.target[0], y=self.target[1]))
        if len(self.track) % 60 == 0 and self.track:
            json.dump(dict(done=[], time=self.t, track=self.track), open(self.out, 'w'))

    def on_started(self, f):
        if f.result().success and self.started is None:
            self.started = self.t


def main():
    rclpy.init()
    try:
        rclpy.spin(Operator())
    except (SystemExit, KeyboardInterrupt):
        time.sleep(1)


if __name__ == '__main__':
    main()
