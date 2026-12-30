"""수신한 이벤트를 묶어 FastAPI로 비동기 전송한다."""

from collections.abc import Callable
import json
from queue import Empty, Full, Queue
from threading import Event, Thread
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


MAX_BATCH_EVENTS = 25
MAX_BATCH_BYTES = 4 * 1024 * 1024
ENVELOPE_BYTES = len(b'{"events":[]}')


class EventTransport:
    """별도 스레드에서 HTTP 요청을 보내고 응답을 처리한다."""

    def __init__(self, api_url: str, warn: Callable[[str], None]) -> None:
        self._api_url = api_url
        self._warn = warn
        self._queue: Queue[bytes] = Queue(maxsize=256)
        self._stopping = Event()
        self._thread = Thread(target=self._send_events, name="ros-event-transport", daemon=True)
        self._thread.start()

    def enqueue(self, event: dict) -> None:
        """이벤트를 직렬화해 대기열에 넣고 ROS 콜백을 바로 반환한다."""
        data = json.dumps(event, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        encoded = data.encode("utf-8")
        if len(encoded) + ENVELOPE_BYTES > MAX_BATCH_BYTES:
            self._warn(f"이벤트가 전송 크기 제한을 넘었습니다: {event['topic']}")
            return
        try:
            self._queue.put_nowait(encoded)
        except Full:
            self._warn(f"이벤트 전송 대기열이 가득 찼습니다: {event['topic']}")

    def close(self) -> None:
        """종료 전에 대기 중인 이벤트를 전송할 시간을 준다."""
        self._stopping.set()
        self._thread.join(timeout=5)
        if self._thread.is_alive():
            self._warn("종료 대기 시간 안에 이벤트 전송을 모두 마치지 못했습니다.")

    def _send_events(self) -> None:
        batch: list[bytes] = []
        next_event: bytes | None = None
        while batch or next_event is not None or not self._stopping.is_set() or not self._queue.empty():
            if not batch:
                try:
                    first = next_event if next_event is not None else self._queue.get(timeout=0.2)
                except Empty:
                    continue
                batch.append(first)
                next_event = None
                total_bytes = ENVELOPE_BYTES + len(first)
                for _ in range(MAX_BATCH_EVENTS - 1):
                    try:
                        item = self._queue.get_nowait()
                    except Empty:
                        break
                    if total_bytes + 1 + len(item) > MAX_BATCH_BYTES:
                        next_event = item
                        break
                    batch.append(item)
                    total_bytes += 1 + len(item)

            # 응답을 잃어도 같은 본문을 다시 보내므로 각 이벤트의 식별자가 유지된다.
            try:
                self._post(batch)
            except HTTPError as error:
                error.close()
                if error.code < 500 and error.code not in (408, 429):
                    self._warn(f"이벤트 {len(batch)}건을 API가 거부했습니다. 응답 코드 {error.code}.")
                    batch.clear()
                    continue
                self._warn(f"이벤트 저장 API에 다시 연결합니다. 응답 코드 {error.code}.")
            except (URLError, OSError):
                self._warn("이벤트 저장 API에 연결할 수 없어 같은 이벤트를 재전송합니다.")
            else:
                batch.clear()
                continue

            if self._stopping.wait(timeout=1):
                break

        unsent = len(batch) + int(next_event is not None) + self._queue.qsize()
        if unsent:
            self._warn(f"종료할 때 전송을 완료하지 못한 이벤트가 {unsent}건 있습니다.")

    def _post(self, batch: list[bytes]) -> None:
        body = b'{"events":[' + b",".join(batch) + b"]}"
        request = Request(
            self._api_url, data=body, headers={"Content-Type": "application/json"}, method="POST"
        )
        with urlopen(request, timeout=2):
            pass
