import asyncio
import json
import unittest
from base64 import b64decode, b64encode
from datetime import UTC, datetime
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, patch
from uuid import uuid4

from app.routers.events import event_image, list_events
from app.routers.monitor import live_monitor
from app.services.monitor import Monitor
from app.services.monitor_media import occupancy_map


def image(values):
    """픽셀 값이 서로 다른 유효한 ROS 지도 PNG를 시험 프레임으로 만든다."""
    grid = NS(
        header=NS(frame_id="map"),
        info=NS(width=2, height=1, resolution=0.05,
                origin=NS(position=NS(x=0.0, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
        data=values,
    )
    return b64decode(occupancy_map(grid)["image"].split(",", 1)[1])


def database():
    return NS(events=NS(bulk_write=AsyncMock()), amr_states=NS(bulk_write=AsyncMock()),
              cctv_states=NS(bulk_write=AsyncMock()))


class MonitorTests(unittest.IsolatedAsyncioTestCase):
    async def test_first_cctv_frame_saves_required_detection_field_without_overwriting_it(self):
        db = database()
        monitor = Monitor(db, lambda _: {})
        monitor.receive_image("cctv1", "/cam1/rgb/compressed",
                              NS(data=image([0, 100]), format="png", header=object()))

        await monitor.flush()

        operation, = db.cctv_states.bulk_write.await_args.args[0]
        self.assertEqual(operation._filter, {"_id": "cam1"})
        self.assertTrue(operation._upsert)
        fields = operation._doc[0]["$set"]
        self.assertTrue(fields["videoConnected"])
        self.assertIsInstance(fields["lastVideoReceivedAt"], datetime)
        self.assertEqual(fields["lastDetection"], {"$ifNull": ["$lastDetection", None]})

    async def test_cctv_detection_distinguishes_expired_and_empty_snapshots(self):
        monitor = Monitor(database(), lambda _: {})
        self.assertIsNone(monitor.snapshot()["cctvDetection"])

        tracks = [{"situation_id": 17, "tracking_state": state} for state in range(3)]
        tracks[0].update({"global_id": 23, "position": {"x": 1.0, "y": 2.0}})
        with patch("app.services.monitor.monotonic", return_value=100.0):
            monitor.receive_cctv_detection(NS(data=json.dumps({"tracks": tracks})))
            status = monitor.snapshot()["cctvDetection"]
            self.assertEqual(status, {
                "receivedAt": status["receivedAt"], "trackCount": 3, "situationIds": [17],
                "tracking": 1, "occluded": 1, "lost": 1, "stale": False,
            })

        # 잘못된 데이터가 최신 수신 시각을 갱신하거나 기존 탐지 요약을 지우면 안 된다.
        tracks[0]["tracking_state"] = True
        with patch("app.services.monitor.monotonic", return_value=102.0):
            monitor.receive_cctv_detection(NS(data=json.dumps({"tracks": tracks})))
            self.assertEqual(monitor.snapshot()["cctvDetection"], {**status, "stale": True})
            monitor.receive_cctv_detection(NS(data='{"tracks": []}'))

        with patch("app.services.monitor.monotonic", return_value=110.0):
            status = monitor.snapshot()["cctvDetection"]
            self.assertEqual(status["trackCount"], 0)
            self.assertEqual(status["situationIds"], [])
            self.assertFalse(status["stale"])
        self.assertTrue(monitor.archive.queue.empty())

    async def test_amr_status_expires_independently_of_battery(self):
        db = database()
        monitor = Monitor(db, lambda _: {})
        report = {
            "robot": "robot2", "ready": True, "note": "작업 중", "position_valid": True,
            "map_x": 2.0, "map_y": 1.0, "map_yaw": 0.7,
        }
        with patch("app.services.monitor.monotonic", return_value=100.0):
            monitor.receive_amr_status("/robot2/tactical_status", report)
            monitor.receive_amr_status("/swat/mission_state", {"state": "STANDBY", "mode": 0})

        robot = monitor.robot_status("robot2", 101.9)
        self.assertTrue(robot["connected"])
        self.assertTrue(robot["ready"])
        self.assertEqual(robot["task"], "작업 중")
        self.assertEqual(robot["pose"], {"x": 2.0, "y": 1.0, "yaw": 0.7, "frame": "map"})

        # 배터리가 새로 들어와도 오래된 작업 상태가 연결 상태로 돌아오지 않아야 한다.
        with patch("app.services.monitor.monotonic", return_value=102.0):
            monitor.receive_battery("robot2", "/robot2/battery_state", NS(percentage=0.5))
            snapshot = monitor.snapshot()
            await monitor.flush()
        robot = snapshot["robots"][0]
        self.assertFalse(robot["connected"])
        self.assertIsNone(robot["ready"])
        self.assertIsNone(robot["task"])
        self.assertIsNone(robot["pose"])
        self.assertEqual(robot["batteryPct"], 50.0)
        self.assertIsNone(snapshot["mission"])
        operations = db.amr_states.bulk_write.await_args.args[0]
        self.assertIsNone(operations[0]._doc["$set"]["task"])

    async def test_two_live_images_are_archived_without_reencoding(self):
        db = database()
        monitor = Monitor(db, lambda _: {"frame_id": "camera"})
        originals = [image([0, 100]), image([100, 0])]
        for channel, data in enumerate(originals, start=1):
            monitor.receive_image(f"cctv{channel}", f"/cam{channel}/rgb/compressed",
                                  NS(data=data, format="png", header=object()))

        finished = asyncio.Event()
        packets = []

        async def send_bytes(data):
            packets.append(data)
            if len(packets) == 2:
                finished.set()

        socket = NS(
            headers={"origin": "http://localhost:3000"},
            app=NS(state=NS(frontend_origins=("http://localhost:3000",), monitor=monitor)),
            accept=AsyncMock(), send_json=AsyncMock(), send_bytes=send_bytes, receive=finished.wait,
        )
        await asyncio.wait_for(live_monitor(socket), 2)
        self.assertEqual(packets, [b"\x00" + originals[0], b"\x01" + originals[1]])
        self.assertTrue(socket.send_json.await_args.args[0]["videos"]["cctv2"]["connected"])

        writer = asyncio.create_task(monitor.archive.write())
        try:
            await asyncio.wait_for(monitor.archive.queue.join(), 2)
        finally:
            writer.cancel()
            await asyncio.gather(writer, return_exceptions=True)

        operations = db.events.bulk_write.await_args.args[0]
        documents = [op._doc["$setOnInsert"] for op in operations]
        self.assertEqual([doc["topic"] for doc in documents], ["/cam1/rgb/compressed", "/cam2/rgb/compressed"])
        self.assertEqual([b64decode(doc["payload"]["dataBase64"]) for doc in documents], originals)

    async def test_battery_is_live_and_uses_existing_amr_state_fields(self):
        db = database()
        monitor = Monitor(db, lambda _: {})
        monitor.receive_battery("robot2", "/robot2/battery_state", NS(percentage=0.0))
        monitor.receive_battery("robot8", "/robot8/battery_state", NS(percentage=float("nan")))
        await monitor.flush()
        statuses = monitor.snapshot()["robots"]
        self.assertEqual(statuses[0]["batteryPct"], 0.0)
        self.assertIsNone(statuses[1]["batteryPct"])
        operations = db.amr_states.bulk_write.await_args.args[0]
        self.assertEqual(operations[0]._filter, {"_id": "robot2"})
        self.assertEqual(set(operations[0]._doc["$set"]), {"batteryPct", "updatedAt", "videoConnected"})

    async def test_history_cursor_and_original_image(self):
        stamp = datetime.now(UTC)
        first, second = sorted([uuid4(), uuid4()], key=str)
        original = image([0, 100])
        row = {"_id": str(first), "receivedAt": stamp, "topic": "/cam1/rgb/compressed", "hasImage": True}
        cursor = NS(to_list=AsyncMock(return_value=[row.copy(), {"_id": str(second), "receivedAt": stamp}]))
        collection = NS(
            aggregate=AsyncMock(return_value=cursor),
            find_one=AsyncMock(return_value={"payload": {"dataBase64": b64encode(original).decode()}}),
        )
        request = NS(state=NS(mongo_client=NS(get_default_database=lambda **_: NS(events=collection))))
        first_page = await list_events(request, topic=row["topic"], limit=1)
        self.assertTrue(first_page["hasMore"])
        self.assertEqual(first_page["events"][0]["eventId"], str(first))
        await list_events(request, after=stamp, after_id=first, limit=1)
        cursor_filter = collection.aggregate.await_args.args[0][0]["$match"]["$or"]
        self.assertEqual(cursor_filter[-1], {"receivedAt": stamp, "_id": {"$gt": str(first)}})
        response = await event_image(first, request)
        self.assertEqual(response.media_type, "image/png")
        self.assertEqual(response.body, original)

    async def test_site_map_uses_site_pose_and_keeps_map_coordinates_separate(self):
        monitor = Monitor(database(), lambda _: {})
        report = {
            "robot": "robot2", "header": {"frame_id": "site"}, "ready": True, "note": "",
            "position_valid": True, "x": 1.0, "y": 2.0, "yaw": 0.2,
            "map_x": 10.0, "map_y": 20.0, "map_yaw": 1.2,
        }
        monitor.receive_amr_status("/robot2/tactical_status", report)
        monitor.floor = {"frame": "site"}
        self.assertEqual(monitor.snapshot()["robots"][0]["pose"],
                         {"x": 1.0, "y": 2.0, "yaw": 0.2, "frame": "site"})
        monitor.floor = {"frame": "map"}
        self.assertEqual(monitor.snapshot()["robots"][0]["pose"],
                         {"x": 10.0, "y": 20.0, "yaw": 1.2, "frame": "map"})
        monitor.floor = {"frame": "site"}
        monitor.receive_amr_status("/robot2/tactical_status", {**report, "position_valid": False})
        self.assertIsNone(monitor.snapshot()["robots"][0]["pose"])

    async def test_video_channels_include_offline_cameras_and_preserve_two_digit_ids(self):
        for count in (0, 1, 3, 10, 254):
            with self.subTest(count=count):
                monitor = Monitor(database(), lambda _: {}, camera_count=count)
                channels = monitor.snapshot()["videoIds"]
                self.assertEqual(len(channels), count + 2)
                self.assertEqual(channels[-2:], ("robot2", "robot8"))
                frame = NS(data=image([0, 100]), format="png", header=object())
                monitor.receive_image("robot8", "/robot8/oakd/rgb/image_raw/compressed", frame)
                self.assertEqual(monitor.frames["robot8"][2][0], count + 1)
                if count:
                    channel = f"cctv{count}"
                    monitor.receive_image(channel, f"/cam{count}/rgb/compressed", frame)
                    self.assertEqual(monitor.frames[channel][2][0], count - 1)
                    self.assertEqual(list(monitor.cctv.latest_video), [f"cam{count}"])
