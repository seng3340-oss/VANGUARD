import asyncio
import json
import unittest
from base64 import b64decode
from datetime import UTC, datetime, timedelta
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock, patch
from uuid import uuid4

from bson import Int64
from pymongo.errors import AutoReconnect

from fastapi import HTTPException

from app.routers.events import event_image, list_events
from app.routers.monitor import SituationRequest, control_monitor, live_monitor, start_cctv_situation
from app.routers.robots import get_robot_status
from app.services.archive import Archive, BATCH_SECONDS, VIDEO_TIMEOUT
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
    # 컬렉션 이름을 명시해 실수로 예전 저장 경로를 호출하면 테스트가 바로 실패하게 한다.
    return NS(situations=NS(), **{
        name: NS(name=name, bulk_write=AsyncMock(), insert_one=AsyncMock(),
                 update_many=AsyncMock(), update_one=AsyncMock())
        for name in ("data", "cameras", "robots", "cctv_recordings", "cctv_frames", "robot_tasks", "robot_positions")
    })


def documents(collection):
    # 저장 작업이 DB로 보낸 원본을 순서대로 복원한다. MongoDB 내부에서 조합하는
    # $setOnInsert의 내용과 참조 ID가 일치하는지 네트워크 연결 없이 확인할 수 있다.
    return [op._doc["$setOnInsert"] for call in collection.bulk_write.await_args_list
            for op in call.args[0] if "$setOnInsert" in op._doc]


def status(index, **overrides):
    """두 로봇이 같은 작업 번호를 보고해도 서로 다른 작업 구간이 생겨야 한다."""
    return {
        "robot": ("robot2", "robot8")[index % 2], "task_id": 7, "note": "복도 순찰",
        "position_valid": True, "map_x": index, "map_y": 0, "map_yaw": -0.1,
        **overrides,
    }


class ArchiveTests(unittest.IsolatedAsyncioTestCase):
    async def test_independent_ten_or_first_sample_deadline(self):
        db = database()
        archive = Archive(db)
        cameras = {"cctv1": "/cam1/rgb/compressed", "cctv2": "/cam2/rgb/compressed"}
        frame = NS(header=object(), data=image([0, 100]))
        now = datetime.now(UTC)
        async with archive.session(cameras, ("robot2", "robot8")):
            archive.status(status(0), now)
            deadline = archive.positions.timer
            # 새 샘플을 받아도 첫 타이머는 그대로이며 서로 다른 장비의 자료를 합산한다.
            for i in range(9):
                archive.frame(("cctv1", "cctv2")[i % 2], frame, now)
                if i:
                    archive.status(status(i), now)
            self.assertEqual(BATCH_SECONDS, 0.5)
            self.assertIs(deadline, archive.positions.timer)
            self.assertEqual(len(archive.frames.pending), 9)
            self.assertEqual(len(archive.positions.pending), 9)
            archive.frame("cctv2", frame, now)
            self.assertIsNone(archive.frames.timer)
            self.assertIs(archive.positions.timer, deadline)
            await asyncio.wait_for(archive.frames.queue.join(), 2)
            db.cctv_frames.bulk_write.assert_awaited_once()
            self.assertEqual(len(documents(db.cctv_frames)), 10)
            db.robot_positions.bulk_write.assert_not_awaited()

            # 로봇에서 토픽을 더 보내지 않아도 첫 건 기준 500ms에 좌표 9건이 저장되어야 한다.
            await asyncio.sleep(0.55)
            await asyncio.wait_for(archive.positions.queue.join(), 2)
            self.assertGreaterEqual(asyncio.get_running_loop().time(), deadline.when())
            self.assertEqual(len(documents(db.robot_positions)), 9)
            self.assertIsNone(archive.positions.timer)

            # 이번에는 로봇이 10건을 먼저 채운다. 영상 한 장은 세션 종료 때 즉시 저장한다.
            archive.frame("cctv1", frame, now)
            for i in range(10):
                archive.status(status(i), now)
            await asyncio.wait_for(archive.positions.queue.join(), 2)
            self.assertEqual([len(c.args[0]) for c in db.robot_positions.bulk_write.await_args_list], [9, 10])
            self.assertEqual(archive.frames.count, 1)
        self.assertEqual([len(c.args[0]) for c in db.cctv_frames.bulk_write.await_args_list], [10, 1])
        self.assertEqual(archive.frames.count, 0)
        self.assertIsNone(archive.frames.timer)
        self.assertEqual(len(documents(db.robot_tasks)), 2)
        self.assertEqual(len(documents(db.cctv_recordings)), 2)

    async def test_failed_video_write_does_not_block_coordinates(self):
        db = database()
        archive = Archive(db)
        blocked, release = asyncio.Event(), asyncio.Event()

        async def temporary_failure(*args, **kwargs):
            # 첫 번째 응답을 보류한 상태로 좌표를 저장한 뒤 연결을 끊어 중복 방지 경로를 검사한다.
            if not blocked.is_set():
                blocked.set()
                await release.wait()
                raise AutoReconnect("테스트용 연결 끊김")

        db.cctv_frames.bulk_write.side_effect = temporary_failure
        frame = NS(data=image([0, 100]), header=object())
        now = datetime.now(UTC)
        with self.assertLogs("app.services.archive", level="WARNING"):
            async with archive.session({"cctv1": "/cam1/rgb/compressed"}, ("robot2", "robot8")):
                for _ in range(10):
                    archive.frame("cctv1", frame, now)
                await asyncio.wait_for(blocked.wait(), 1)
                try:
                    for i in range(10):
                        archive.status(status(i), now)
                    await asyncio.wait_for(archive.positions.queue.join(), 1)
                    self.assertEqual(len(documents(db.robot_positions)), 10)
                    self.assertEqual(archive.frames.image_bytes, len(frame.data) * 10)
                finally:
                    release.set()
        first, retry = db.cctv_frames.bulk_write.await_args_list
        self.assertEqual([op._filter for op in first.args[0]], [op._filter for op in retry.args[0]])
        self.assertEqual(archive.frames.image_bytes, 0)
        self.assertFalse(archive.frames.retrying)

    async def test_idle_session_does_not_write_empty_batches(self):
        # 토픽이 전혀 도착하지 않아도 세션은 정상적으로 닫고 빈 bulk_write를 호출하지 않는다.
        db = database()
        archive = Archive(db)
        async with archive.session({}, ()):
            self.assertIsNone(archive.frames.timer)
            self.assertIsNone(archive.positions.timer)
        db.cctv_frames.bulk_write.assert_not_awaited()
        db.robot_positions.bulk_write.assert_not_awaited()
        db.data.update_one.assert_awaited_once()

    async def test_frame_timer_and_coordinate_tail_on_normal_close(self):
        db = database()
        archive = Archive(db)
        # 프레임 한 장만 남아 있을 때도 타이머가 직접 깨우는지 확인한다.
        async with archive.session({"cctv1": "/cam1/rgb/compressed"}, ("robot8",)):
            now = datetime.now(UTC)
            archive.frame("cctv1", NS(data=image([1, 2]), header=object()), now)
            await asyncio.sleep(0.55)
            await asyncio.wait_for(archive.frames.queue.join(), 2)
            db.cctv_frames.bulk_write.assert_awaited_once()
            db.robot_positions.bulk_write.assert_not_awaited()
            # 마지막 유효 좌표 한 건은 500ms가 되기 전에 종료해도 서버로 전달돼야 한다.
            archive.status(status(1), datetime.now(UTC))
            self.assertEqual(archive.positions.count, 1)
        task, = documents(db.robot_tasks)
        point, = documents(db.robot_positions)
        self.assertEqual(point["taskId"], task["_id"])
        self.assertEqual(task["dataId"], archive.data_id)
        self.assertIsNone(archive.positions.timer)
        self.assertEqual(archive.positions.count, 0)
        for parent in (db.robot_tasks, db.cctv_recordings):
            session_id = parent.update_many.await_args.args[0]["dataId"]
            self.assertEqual(session_id, archive.data_id)
            self.assertEqual(parent.update_many.await_args.args[1], db.data.update_one.await_args.args[1])

    async def test_interrupted_recording_and_task_change_keep_original_parents(self):
        db = database()
        archive = Archive(db)
        start = datetime.now(UTC)
        stamp = {"sec": int(start.timestamp()), "nanosec": 345_000_000}
        frame = NS(data=image([0, 100]), header=NS(stamp=NS(**stamp)))
        site = {"header": {"frame_id": "/site", "stamp": stamp}, "x": 1, "y": 2, "yaw": 0}
        async with archive.session({"cctv1": "/cam1/rgb/compressed"}, ("robot2",)):
            archive.frame("cctv1", frame, start)
            archive.frame("cctv1", frame, start)
            archive.frame("cctv1", frame, start + timedelta(seconds=VIDEO_TIMEOUT + 1))
            archive.status(status(0, **site), start)
            previous = archive.tasks["robot2"].id
            archive.status(status(0, task_id=8, position_valid=False), start)
            current = archive.tasks["robot2"].id
            self.assertNotEqual(previous, current)
            self.assertEqual(archive.positions.count, 1)
            archive.status(status(0, task_id=8), start)
        frames = documents(db.cctv_frames)
        self.assertEqual([doc["sequence"] for doc in frames], [0, 1, 0])
        self.assertIsInstance(frames[0]["sequence"], Int64)
        self.assertEqual(frames[0]["capturedAt"].microsecond, 345000)
        self.assertNotEqual(frames[1]["recordingId"], frames[2]["recordingId"])
        self.assertEqual(len(documents(db.robot_tasks)), 2)
        self.assertIsInstance(documents(db.robot_tasks)[0]["rosTaskId"], Int64)
        first, second = documents(db.robot_positions)
        self.assertEqual((first["taskId"], first["frameId"], first["x"]), (previous, "site", 1.0))
        self.assertEqual((second["taskId"], second["frameId"], second["x"]), (current, "map", 0.0))
        self.assertIsInstance(second["x"], float)
        self.assertIsNone(second["measuredAt"])
        self.assertEqual(first["measuredAt"], frames[0]["capturedAt"])

    async def test_pending_frames_have_own_memory_limit(self):
        db = database()
        archive = Archive(db)
        frame = NS(data=image([0, 100]), header=object())
        with patch("app.services.archive.MAX_PENDING_BYTES", len(frame.data)), self.assertLogs("app.services.archive"):
            async with archive.session({"cctv1": "/cam1/rgb/compressed"}, ("robot2",)):
                now = datetime.now(UTC)
                archive.frame("cctv1", frame, now)
                archive.frame("cctv1", frame, now)
                archive.status(status(0), now)
        self.assertEqual(archive.frames.dropped, 1)
        self.assertEqual(archive.positions.dropped, 0)
        self.assertEqual(len(documents(db.cctv_frames)), 1)
        self.assertEqual(len(documents(db.robot_positions)), 1)


class MonitorTests(unittest.IsolatedAsyncioTestCase):
    async def test_first_cctv_frame_opens_recording_in_session(self):
        db = database()
        monitor = Monitor(db)
        async with monitor.archive.session({"cctv1": "/cam1/rgb/compressed"}, ()):
            monitor.receive_image("cctv1", "/cam1/rgb/compressed", NS(data=image([0, 100]), header=object()))
            self.assertEqual(monitor.archive.frames.count, 1)
            self.assertEqual(monitor.archive.positions.count, 0)

        recording, = documents(db.cctv_recordings)
        frame, = documents(db.cctv_frames)
        self.assertEqual(recording["cameraId"], "cctv1")
        self.assertEqual(recording["dataId"], db.data.insert_one.await_args.args[0]["_id"])
        self.assertEqual(frame["recordingId"], recording["_id"])
        self.assertEqual(frame["sequence"], 0)
        self.assertIsNone(frame["capturedAt"])
        self.assertEqual(frame["format"], "png")
        db.data.update_one.assert_awaited_once()

    async def test_reported_situation_is_distinct_from_stale_and_cleared_by_end(self):
        monitor = Monitor(database())
        payload = {"tracks": [{"situation_id": 17, "tracking_state": 0}]}
        result = {"success": True, "situation_id": 17, "position": {"x": 0.0, "y": 2.5}}
        with patch("app.services.monitor.monotonic", return_value=10.0):
            monitor.receive_cctv_detection(NS(data=json.dumps(payload)))
            monitor.confirm_situation({**result, "success": False})
            self.assertNotIn("reported", monitor.snapshot()["cctvDetection"])
            monitor.confirm_situation(result)
            # 발행을 멈추기 전에 네트워크에 들어간 같은 ID의 마지막 한 건을 가정한다.
            monitor.receive_cctv_detection(NS(data=json.dumps(payload)))
        with patch("app.services.monitor.monotonic", return_value=15.0):
            detected = monitor.snapshot()["cctvDetection"]
            self.assertEqual(detected["reported"], result)
            self.assertFalse(detected["stale"])
            monitor.clear_situation(18)
            self.assertEqual(monitor.snapshot()["cctvDetection"], detected)
            monitor.receive_cctv_detection(NS(data='{"tracks": []}'))
            # 서비스 응답보다 빈 배열이 먼저 도착해도 예전 좌표를 되살리지 않는다.
            monitor.confirm_situation(result)
            self.assertNotIn("reported", monitor.snapshot()["cctvDetection"])
            self.assertEqual(monitor.snapshot()["cctvDetection"]["trackCount"], 0)

    async def test_situation_request_with_invalid_final_position(self):
        # CCTV에 상황 ID만 보내고, 유효한 좌표가 돌아와야 화면을 확정 상태로 바꾼다.
        # 실패한 요청이 보고 완료로 표시되면 운영자가 통신 장애를 구분할 수 없다.
        monitor = Monitor(database())
        monitor.receive_cctv_detection(NS(data='{"tracks":[{"situation_id":17,"tracking_state":0}]}'))
        client = NS(start_situation=AsyncMock(return_value={
            "success": False, "message": "유효 좌표 없음", "situation_id": 17, "position": None,
        }))
        monitor.cctv_client = client
        # 이 시험은 관제 화면과 서비스 응답 처리만 다룬다. 저장 규격과 상태 전이는
        # 별도 MongoDB 통합 시험에서 실제 DB 검증 규칙과 함께 확인한다.
        async def request_status(client, sid):
            return await client.start_situation(sid)

        monitor.situations.control = request_status
        request = NS(app=NS(state=NS(monitor=monitor)))
        active = control_monitor(request)
        body = SituationRequest(situation_id=17)
        response = await start_cctv_situation(body, active)
        client.start_situation.assert_awaited_once_with(17)
        self.assertIsNone(response["position"])
        self.assertIsNone(monitor.reported_situation)
        client.start_situation.side_effect = TimeoutError()
        with self.assertRaises(HTTPException) as timeout:
            await start_cctv_situation(body, active)
        self.assertEqual(timeout.exception.status_code, 504)
        self.assertIsNone(monitor.reported_situation)

    async def test_cctv_detection_distinguishes_expired_and_empty_snapshots(self):
        monitor = Monitor(database())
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
        self.assertEqual(monitor.archive.frames.count + monitor.archive.positions.count, 0)

    async def test_amr_status_expires_independently_of_battery(self):
        db = database()
        monitor = Monitor(db)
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
        robot = snapshot["robots"][0]
        self.assertFalse(robot["connected"])
        self.assertIsNone(robot["ready"])
        self.assertIsNone(robot["task"])
        self.assertIsNone(robot["pose"])
        self.assertEqual(robot["batteryPct"], 50.0)
        self.assertIsNone(snapshot["mission"])
        # 2초 전의 작업 설명은 상태 캐시에서 만료돼도 당시의 좌표 이력에 연결된다.
        self.assertEqual(monitor.archive.positions.count, 1)
        monitor.archive.positions.flush()

    async def test_two_live_images_are_archived_without_reencoding(self):
        db = database()
        monitor = Monitor(db)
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

        buffer = monitor.archive.frames
        buffer.flush()
        buffer.queue.put_nowait(None)
        await buffer.write()
        frames = documents(db.cctv_frames)
        self.assertEqual([doc["image"] for doc in frames], originals)
        self.assertEqual([doc["cameraId"] for doc in documents(db.cctv_recordings)], ["cctv1", "cctv2"])

    async def test_battery_is_live_and_uses_monitor_cache(self):
        db = database()
        monitor = Monitor(db)
        monitor.receive_battery("robot2", "/robot2/battery_state", NS(percentage=0.0))
        monitor.receive_battery("robot8", "/robot8/battery_state", NS(percentage=float("nan")))
        statuses = monitor.snapshot()["robots"]
        self.assertEqual(statuses[0]["batteryPct"], 0.0)
        self.assertIsNone(statuses[1]["batteryPct"])
        rows = await get_robot_status(NS(app=NS(state=NS(monitor=monitor))))
        self.assertEqual(rows[0]["_id"], "robot2")
        self.assertEqual(rows[0]["batteryPct"], 0)
        db.robots.bulk_write.assert_not_awaited()

    async def test_history_cursor_and_original_image(self):
        stamp = datetime.now(UTC)
        first, second = sorted([uuid4(), uuid4()], key=str)
        original = image([0, 100])
        topic = "/cam1/rgb/compressed"
        db = database()

        def find(rows):
            return Mock(return_value=NS(to_list=AsyncMock(return_value=rows)))

        db.cameras.find = find([{"_id": "cctv1", "topic": topic}])
        db.cctv_recordings.find = find([{"_id": "rec", "dataId": "session", "cameraId": "cctv1"}])
        db.robots.find = find([])
        db.robot_tasks.find = find([])
        db.cctv_frames.aggregate = AsyncMock(return_value=NS(to_list=AsyncMock(side_effect=[
            [{"_id": str(id_), "receivedAt": stamp, "recordingId": "rec"} for id_ in (first, second)], []
        ])))
        db.cctv_frames.find_one = AsyncMock(return_value={"image": original})
        request = NS(state=NS(mongo_client=NS(get_default_database=lambda **_: db)))
        first_page = await list_events(request, topic=topic, limit=1)
        self.assertTrue(first_page["hasMore"])
        self.assertEqual(first_page["events"][0]["eventId"], str(first))
        await list_events(request, after=stamp, after_id=first, limit=1)
        cursor_filter = db.cctv_frames.aggregate.await_args.args[0][0]["$match"]["$or"]
        self.assertEqual(cursor_filter[-1], {"receivedAt": stamp, "_id": {"$gt": str(first)}})
        response = await event_image(first, request)
        self.assertEqual(response.media_type, "image/png")
        self.assertEqual(response.body, original)

    async def test_site_map_uses_site_pose_and_keeps_map_coordinates_separate(self):
        monitor = Monitor(database())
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
                monitor = Monitor(database(), camera_count=count)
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
                    self.assertIn(channel, monitor.archive.recordings)
                    monitor.archive.frames.flush()
