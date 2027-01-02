"""관제에서 AMR 순찰 시작과 정지를 요청하고 처리 결과를 받는다."""

import argparse
import asyncio
import json
import sys
from typing import Literal, TypedDict
from uuid import UUID, uuid4

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from swat_interfaces.ros import START_PATROL, STOP, CommandClient

from .amr_status import use_legacy_amr


AmrCommand = Literal["start_patrol", "stop"]
COMMAND_SERVICES = {"start_patrol": START_PATROL, "stop": STOP}


class AmrCommandResult(TypedDict):
    request_id: str
    success: bool
    message: str


class AmrPublisher:
    """호출부와 같은 비동기 이벤트 루프에서 AMR 명령 한 종류를 처리한다."""

    def __init__(self, node: Node, command: AmrCommand) -> None:
        # 표준 ROS 2 클라이언트가 기본이다. 이전 관제 장비를 명시적으로 선택했을 때만
        # String 발행기를 등록한다. 응답이 늦어졌다고 다른 통신 수단으로 한 번 더 보내지 않는다.
        if use_legacy_amr():
            from .amr_legacy import LegacyCommandClient

            self._client = LegacyCommandClient(node, COMMAND_SERVICES[command])
        else:
            self._client = CommandClient(node, COMMAND_SERVICES[command])

    async def send(self, *, request_id: UUID, timeout: float = 3.0) -> AmrCommandResult:
        """AMR 명령 경로가 준비되면 명령 한 건을 보내고 응답을 기다린다."""
        identifier = str(request_id)
        async with asyncio.timeout(timeout):
            while not self._client.ready():
                await asyncio.sleep(0.05)
            if identifier in self._client.wait:
                raise ValueError("같은 요청 ID의 AMR 응답을 이미 기다리는 중입니다.")

            response = asyncio.get_running_loop().create_future()

            def receive(success: bool, message: str) -> None:
                if not response.done():
                    response.set_result({"request_id": identifier, "success": success, "message": message})

            try:
                self._client.send(callback=receive, request_id=identifier)
                return await response
            finally:
                # 응답이 오기 전에 시간이 지나거나 호출이 취소되면 대기 중인 콜백을 해제한다.
                self._client.wait.pop(identifier, None)


async def _send_once(node: Node, command: AmrCommand, request_id: UUID) -> AmrCommandResult:
    publisher = AmrPublisher(node, command)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    request = asyncio.create_task(publisher.send(request_id=request_id))
    try:
        # 응답을 기다리는 동안 ROS 콜백과 비동기 요청이 번갈아 실행되도록 한다.
        while not request.done():
            executor.spin_once(timeout_sec=0)
            await asyncio.sleep(0.01)
        return await request
    finally:
        request.cancel()
        await asyncio.gather(request, return_exceptions=True)
        executor.shutdown()


def main(args: list[str] | None = None) -> int:
    argv = sys.argv if args is None else args
    parser = argparse.ArgumentParser(description="AMR에 순찰 시작 또는 정지 명령을 한 번 보냅니다.")
    parser.add_argument("command", choices=COMMAND_SERVICES, help="보낼 AMR 명령")
    parser.add_argument("--request-id", type=UUID, help="관제에서 결과를 대조할 요청 UUID를 지정합니다.")
    options = parser.parse_args(remove_ros_args(args=argv)[1:])
    request_id = options.request_id or uuid4()

    rclpy.init(args=argv)
    node = None
    try:
        node = Node("amr_pub")
        result = asyncio.run(_send_once(node, options.command, request_id))
        print(json.dumps(result, ensure_ascii=False))
        return 0 if result["success"] else 1
    except TimeoutError:
        print(f"제한 시간 안에 AMR 응답을 확인하지 못했습니다. 요청 ID {request_id}", file=sys.stderr)
        return 2
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
