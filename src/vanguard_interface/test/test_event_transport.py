"""Regression checks for persistence across API outages and recorder restarts."""

import json
import os
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

from vanguard_interface.event_transport import EventTransport


class EventTransportTest(unittest.TestCase):
    def test_restart_drains_pending_events_with_original_ids(self):
        received = []

        def accept(batch):
            received.extend(json.loads(body)["eventId"] for body in batch)

        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"XDG_STATE_HOME": directory}):
            with patch.object(EventTransport, "_post", side_effect=ConnectionError):
                offline = EventTransport("http://localhost/api/events", lambda _: None)
                for i in range(300):
                    offline.enqueue({"eventId": str(i)})
                offline.close()

            spool = next(Path(directory).rglob("*.sqlite3"))
            with sqlite3.connect(spool) as db:
                self.assertEqual(db.execute("SELECT count(*) FROM outbox").fetchone()[0], 300)
            with patch.object(EventTransport, "_post", side_effect=accept):
                online = EventTransport("http://localhost/api/events", lambda _: None)
                online.close()
            self.assertEqual(received, [str(i) for i in range(300)])
