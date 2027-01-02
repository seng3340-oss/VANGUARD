"""launch 동작 LoadParts: 한 프로그램(nav2_container) 안에 부품(map_server, amcl, Nav2)을 차례로 불러온다.

왜 필요한가: launch_ros 의 LoadComposableNodes 는 '불러왔다'는 답을 한 번 놓치면 끝없이 기다려 다음 부품을 부르지 않는다.
실물 robot8 에서 났다(map_server 만 켜지고 'amcl 이 아직 안 보임'이 되풀이됨).
여기서는 답이 없으면 컨테이너에 지금 있는 부품 목록을 물어, 이미 있으면 다음으로 넘어가고 없으면 다시 부른다.
목록을 묻는 것은 여러 번 해도 바뀌는 것이 없어서 답을 받을 때까지 되풀이한다.
"""
import threading
import time

import launch.logging
from composition_interfaces.srv import ListNodes, LoadNode, UnloadNode
from launch.action import Action
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.ros_adapters import get_ros_node

ANSWER = 3.                 # 답을 기다리는 시간 s
SURE = 2                    # 목록에 이만큼 연달아 없어야 다시 부른다. 늦게 도착한 요청 때문에 같은 부품이 두 개 생기는 것을 막는다


def full_name(request):
    return f"/{request.node_namespace.strip('/')}/{request.node_name}".replace('//', '/')


def load_all(requests, load, names, unload, stopped, say, pause=time.sleep):
    """requests 를 차례로 부른다. load(요청), names() -> [(번호, 이름)], unload(번호) 는 답을 못 받으면 None 을 돌려준다."""
    redone = False
    for q in requests:
        name, gone = full_name(q), 0
        call = True
        while not stopped():
            if call:
                answer, call, gone = load(q), False, 0
                if answer is not None:
                    if not answer.success:
                        say(f'{name} 을 불러오지 못함: {answer.error_message}', True)
                    break
                say(f'{name} 을 불러온 답을 놓침 -> 실제로 켜졌는지 목록을 보고 이어 감', True)
            now = names()
            if now is None:
                say('부품 목록의 답도 놓침 -> 다시 물음', True)
            elif name in [n for _, n in now]:
                say(f'{name} 은 이미 켜져 있음 -> 다음으로')
                break
            else:
                gone += 1
                if gone >= SURE:
                    say(f'{name} 이 없음 -> 다시 부름', True)
                    call = redone = True
                    continue
            pause(1.)
    if redone and not stopped():                        # 다시 부른 적이 있을 때만: 같은 이름이 두 개면 나중 것을 뺀다
        seen = set()
        for number, name in sorted(names() or []):
            if name in seen:
                say(f'{name} 이 두 개 켜짐 -> 나중 것을 뺌', True)
                unload(number)
            seen.add(name)


class LoadParts(Action):
    def __init__(self, *, target_container, composable_node_descriptions, **kwargs):
        super().__init__(**kwargs)
        self.target, self.parts = target_container, composable_node_descriptions
        self.log = launch.logging.get_logger('load_parts')

    def say(self, text, warn=False):
        (self.log.warning if warn else self.log.info)(f'[부품] {text}')

    def execute(self, context):
        node = get_ros_node(context)
        clients = {k: node.create_client(t, f'{self.target}/_container/{k}') for k, t in (('load_node', LoadNode), ('list_nodes', ListNodes))}
        requests = [r for r in (get_composable_node_load_request(p, context) for p in self.parts) if r is not None]

        def ask(kind, request):
            client, end = clients[kind], time.monotonic() + ANSWER
            while not client.service_is_ready():        # 아직 안 보이면 요청이 사라지므로 보일 때까지 기다린다
                if context.is_shutdown:
                    return None
                if kind != 'load_node' and time.monotonic() > end:
                    return None
                time.sleep(.1)
            done, future = threading.Event(), client.call_async(request)
            future.add_done_callback(lambda f: done.set())
            end = time.monotonic() + ANSWER
            while not done.wait(.2):
                if context.is_shutdown or time.monotonic() > end:
                    client.remove_pending_request(future)
                    return None
            return future.result()

        def names():
            r = ask('list_nodes', ListNodes.Request())
            return None if r is None else list(zip(r.unique_ids, r.full_node_names))

        def unload(number):
            clients['unload_node'] = node.create_client(UnloadNode, f'{self.target}/_container/unload_node')
            return ask('unload_node', UnloadNode.Request(unique_id=number))

        def work():
            load_all(requests, lambda q: ask('load_node', q), names, unload, lambda: context.is_shutdown, self.say)
            if not context.is_shutdown:
                self.say(f'{len(requests)}개를 다 불러옴')

        context.add_completion_future(context.asyncio_loop.run_in_executor(None, work))
