"""수신한 ROS 이벤트를 로컬에 보관하고 기존 FastAPI의 저장 확인 후 지운다."""

import hashlib
from http.client import HTTPException
import json
import os
from pathlib import Path
import sqlite3
from threading import Event, Lock, Thread
from time import monotonic
from urllib.error import HTTPError
from urllib.request import Request, urlopen


MAX_BATCH_EVENTS = 25
MAX_BATCH_BYTES = 4 * 1024 * 1024
ENVELOPE_BYTES = len(b'{"events":[]}')


class EventTransport:
    def __init__(self, api_url, warn, recorder="events"):
        self._api_url = api_url
        self._warn = warn
        state = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
        directory = state / "vanguard" / "events"
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        identity = json.dumps([api_url, os.environ.get("ROS_DOMAIN_ID", "0"), recorder])
        filename = hashlib.sha256(identity.encode()).hexdigest()[:24] + ".sqlite3"
        self._db = sqlite3.connect(directory / filename, isolation_level=None, check_same_thread=False)
        self._db.execute("PRAGMA journal_mode=WAL")
        self._db.execute("PRAGMA synchronous=FULL")
        self._db.execute("""CREATE TABLE IF NOT EXISTS outbox (
            seq INTEGER PRIMARY KEY AUTOINCREMENT, body BLOB NOT NULL, rejection TEXT
        )""")
        self._lock = Lock()
        self._wake = Event()
        self._stopping = Event()
        self._stop_at = float("inf")
        self._thread = Thread(target=self._send_events, name="ros-event-transport", daemon=True)
        self._thread.start()

    def enqueue(self, event):
        body = json.dumps(event, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
        with self._lock:
            self._db.execute("INSERT INTO outbox(body) VALUES (?)", (body,))
        self._wake.set()

    def _batch(self, limit):
        rows = []
        size = ENVELOPE_BYTES
        with self._lock:
            for seq, body in self._db.execute(
                "SELECT seq, body FROM outbox WHERE rejection IS NULL ORDER BY seq LIMIT ?", (limit,)
            ):
                if rows and size + len(body) + 1 > MAX_BATCH_BYTES:
                    break
                rows.append((seq, body))
                size += len(body) + 1
        return rows

    def _send_events(self):
        limit = MAX_BATCH_EVENTS
        try:
            while monotonic() < self._stop_at:
                self._wake.clear()
                rows = self._batch(limit)
                if not rows:
                    if self._stopping.is_set():
                        break
                    self._wake.wait(1)
                    continue
                try:
                    self._post([body for _, body in rows])
                except HTTPError as error:
                    code = error.code
                    error.close()
                    if code in (400, 413, 422):
                        # 한 건만 격리하고 나머지 정상 이벤트는 계속 보낸다.
                        if len(rows) == 1:
                            with self._lock:
                                self._db.execute("UPDATE outbox SET rejection=? WHERE seq=?",
                                                 (f"HTTP {code}", rows[0][0]))
                            self._warn(f"API가 이벤트를 거부해 로컬에 보관했습니다 (HTTP {code}).")
                        limit = 1
                        continue
                    self._retry(f"HTTP {code}")
                    continue
                except (ValueError, OSError, HTTPException) as error:
                    self._retry(type(error).__name__)
                    continue
                with self._lock:
                    self._db.execute("DELETE FROM outbox WHERE seq BETWEEN ? AND ? AND rejection IS NULL",
                                     (rows[0][0], rows[-1][0]))
                limit = MAX_BATCH_EVENTS
        finally:
            with self._lock:
                self._db.close()

    def _retry(self, reason):
        self._warn(f"저장 확인 대기 중 ({reason}). 이벤트를 로컬에 유지합니다.")
        if self._stopping.wait(1):
            self._stop_at = 0

    def _post(self, batch):
        body = b'{"events":[' + b",".join(batch) + b"]}"
        request = Request(self._api_url, data=body, headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=2) as response:
            receipt = json.load(response)
        if not isinstance(receipt, dict) or receipt.get("received") != len(batch):
            raise ValueError("Unexpected event receipt")

    def close(self):
        # 정상 종료에서는 가능한 배치를 먼저 전송하고, 남은 행은 다음 기동에서 이어 보낸다.
        self._stop_at = monotonic() + 2
        self._stopping.set()
        self._wake.set()
        self._thread.join(timeout=5)
