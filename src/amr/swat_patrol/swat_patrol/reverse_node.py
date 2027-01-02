"""로봇(Create 3)이 후진을 허용하게 설정하는 노드. laptop_*.launch.py 가 reverse:=true 일 때 로봇마다 하나씩 켠다.

Create 3 의 safety_override 는 로봇을 껐다 켜면 none(후진 막음)으로 돌아간다. 그래서 켤 때 backup_only 로 바꾸고,
그 뒤에도 가끔 확인해 로봇이 다시 켜졌으면 또 바꾼다. 낭떠러지 감지 같은 다른 안전 기능까지 끄는 full 은 쓰지 않는다.
"""
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

NAME, VALUE = 'safety_override', 'backup_only'
EVERY = 5.0         # 확인하는 간격 s. 답이 없을 때 다시 보내는 간격도 같다
WARN_AFTER = 6      # 이만큼 거듭 실패하면 화면에 알린다


class ReverseNode(Node):
    def __init__(self):
        super().__init__('reverse_node')
        self.robot = self.get_namespace().strip('/')
        # 'ros2 param set' 과 같은 서비스다
        base = f'/{self.robot}/_do_not_use/motion_control'
        self.get = self.create_client(GetParameters, base + '/get_parameters')
        self.set = self.create_client(SetParameters, base + '/set_parameters')
        self.waiting, self.fails, self.told = None, 0, False
        self.create_timer(EVERY, self.check)

    def check(self):
        if self.waiting is not None:                    # 지난번 답이 안 왔다. 버리고 다시 묻는다
            client, future = self.waiting
            client.remove_pending_request(future)
            self.fail('답이 없음')
        if not self.get.service_is_ready() or not self.set.service_is_ready():
            self.fail('로봇의 motion_control 이 안 보임')
            return
        self.send(self.get, GetParameters.Request(names=[NAME]), self.on_value)

    def send(self, client, request, done):
        future = client.call_async(request)
        self.waiting = (client, future)
        future.add_done_callback(lambda f: self.waiting is not None and self.waiting[1] is f and self.answer(f, done))

    def answer(self, future, done):
        self.waiting = None
        done(future.result())

    def on_value(self, res):
        if res.values and res.values[0].string_value == VALUE:
            self.fails = 0
            if not self.told:
                self.told = True
                self.get_logger().info(f'[후진][{self.robot}] 허용됨 ({NAME} = {VALUE})')
            return
        self.told = False
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=VALUE)
        self.send(self.set, SetParameters.Request(parameters=[Parameter(name=NAME, value=value)]), self.on_set)

    def on_set(self, res):
        if res.results and res.results[0].successful:
            self.check()                                # 정말 바뀌었는지 바로 다시 읽는다
        else:
            self.fail(res.results[0].reason if res.results else '거절됨')

    def fail(self, why):
        self.waiting = None
        self.fails += 1
        if self.fails % WARN_AFTER == 0:
            self.get_logger().warn(f'[후진][{self.robot}] 허용하지 못함: {why}. 계속 다시 시도함. 그동안은 후진하지 않고 돌아서 감')


def main():
    rclpy.init()
    try:
        rclpy.spin(ReverseNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
