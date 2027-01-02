"""임시 MongoDB에서 실제 검증 규칙과 버튼에 사용하는 저장 경로를 함께 시험한다."""

import json
import os
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch
from urllib.parse import urlsplit
from uuid import uuid4

from bson import Int64
from pymongo import AsyncMongoClient
from pymongo.errors import AutoReconnect, OperationFailure

from app.database.situations import install
from app.routers.events import list_situations
from app.services.monitor import Monitor
from app.services.situations import SituationConflict

URI = os.getenv("VANGUARD_TEST_MONGODB_URI")
POINT = {
    "frame_id": "map", "stamp": {"sec": 1700000000, "nanosec": 123456789},
    "x": 1.25, "y": -2.5, "z": 0.0,
}


def detect(monitor, sid=17):
    # 같은 상황의 여러 추적 대상과 반복 수신은 상황 문서 한 건을 공유한다.
    track = {"situation_id": sid, "tracking_state": 0}
    monitor.receive_cctv_detection(SimpleNamespace(data=json.dumps({"tracks": [track, track]})))


@unittest.skipUnless(URI, "로컬 MongoDB 통합 시험은 VANGUARD_TEST_MONGODB_URI를 지정하세요.")
class SituationTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        # 운영 설정과 독립된 로컬 인스턴스에서 시험마다 새 DB를 만들고 그 DB만 정리한다.
        self.assertIn(urlsplit(URI).hostname, ("localhost", "127.0.0.1"))
        client = await self.enterAsyncContext(AsyncMongoClient(URI, directConnection=True, tz_aware=True))
        self.db = client["situation_test_" + uuid4().hex]
        self.addAsyncCleanup(client.drop_database, self.db.name)
        await install(self.db)
        self.monitor = Monitor(self.db)
        self.history = self.monitor.situations
        self.client = AsyncMock()
        self.client.start_situation.return_value = {
            "situation_id": 17, "success": True, "position": POINT, "message": "확정",
        }
        detect(self.monitor)

    async def row(self):
        self.assertEqual(await self.db.situations.count_documents({}), 1)
        return await self.db.situations.find_one({})

    async def test_confirm_restart_end(self):
        await install(self.db)
        detect(self.monitor)
        await self.history.save_detections()
        first = await self.row()
        self.assertEqual(first["status"], "DETECTED")
        self.assertIsInstance(first["rosSituationId"], Int64)
        self.assertIsNone(first["finalPosition"])
        # 좌표와 확정 시각 없이 상태만 확정하는 잘못된 갱신은 서버가 거부해야 한다.
        with self.assertRaises(OperationFailure) as error:
            await self.db.situations.update_one({}, {"$set": {"status": "CONFIRMED"}})
        self.assertEqual(error.exception.code, 121)

        await self.history.control(self.client, 17)
        confirmed = await self.row()
        self.assertEqual(confirmed["status"], "CONFIRMED")
        self.assertEqual(confirmed["finalPosition"]["stamp"], POINT["stamp"])
        self.assertEqual(confirmed["finalPosition"]["x"], POINT["x"])
        self.assertIsNone(confirmed["endedAt"])
        self.assertEqual((await self.history.control(self.client, 17))["position"], POINT)
        self.client.start_situation.assert_awaited_once()

        # 발생 후에는 탐지 발행이 중단되므로 새 관제 세션은 DB에서 화면과 원래 문서를 복원한다.
        new = Monitor(self.db)
        request_id = uuid4()
        self.client.end_situation.return_value = {
            "situation_id": 17, "request_id": str(request_id), "success": True, "message": "종료",
        }
        async with new.situations.session() as recovered:
            new.restore_situation(recovered)
            self.assertEqual(new.reported_situation["position"], POINT)
            await new.situations.control(self.client, 17, end_request=request_id)
            await new.situations.control(self.client, 17, end_request=uuid4())
        self.client.end_situation.assert_awaited_once()
        ended = await self.row()
        self.assertEqual(ended["status"], "ENDED")
        self.assertEqual(ended["dataId"], self.monitor.archive.data_id)
        self.assertEqual(ended["finalPosition"], confirmed["finalPosition"])
        self.assertLessEqual(ended["confirmedAt"], ended["endedAt"])
        # 조회 API는 관제 재시작으로 새로 발급한 세션과 원래 상황이 발생한 세션을 구분한다.
        request = SimpleNamespace(state=SimpleNamespace(mongo_client=SimpleNamespace(
            get_default_database=lambda default: self.db,
        )))
        row, = await list_situations(request, ended["dataId"])
        self.assertEqual(row["situationId"], ended["_id"])
        self.assertEqual(row["finalPosition"], confirmed["finalPosition"])
        self.assertEqual(await list_situations(request, new.archive.data_id), [])

    async def test_invalid_position_and_lost_responses(self):
        self.client.start_situation.side_effect = [
            {"situation_id": 17, "success": False, "message": "위치 무효", "position": None},
            TimeoutError(),
            self.client.start_situation.return_value,
        ]
        await self.history.control(self.client, 17)
        rejected = await self.row()
        self.assertEqual(rejected["status"], "DETECTED")
        self.assertEqual(rejected["lastError"], "위치 무효")
        self.assertIsNone(rejected["finalPosition"])
        with self.assertRaises(TimeoutError):
            await self.history.control(self.client, 17)
        self.assertEqual((await self.row())["status"], "REPORT_PENDING")
        await self.history.control(self.client, 17)

        request_id = uuid4()
        self.client.end_situation.side_effect = [
            TimeoutError(),
            {"situation_id": 17, "request_id": str(request_id), "success": True, "message": "종료"},
        ]
        with self.assertRaises(TimeoutError):
            await self.history.control(self.client, 17, end_request=request_id)
        pending = await self.row()
        self.assertEqual(pending["status"], "END_PENDING")
        self.assertIsNone(pending["endedAt"])
        # 새로고침 후 버튼이 새 UUID를 보내도 CCTV에는 최초 종료 요청 번호를 보낸다.
        # 0건 탐지가 종료 응답보다 빨라도 재시도 버튼의 대상 ID를 잃지 않는다.
        self.monitor.receive_cctv_detection(SimpleNamespace(data='{"tracks": []}'))
        self.assertEqual(self.monitor.snapshot()["cctvDetection"]["situationIds"], [17])
        await self.history.control(self.client, 17, end_request=uuid4())
        self.client.end_situation.assert_awaited_with(17, request_id=request_id)
        self.assertEqual((await self.row())["status"], "ENDED")

    async def test_db_disconnected_after_camera_confirmed(self):
        await self.history.save_detections()
        original = self.history._change

        async def disconnect(row, **changes):
            if changes.get("status") == "CONFIRMED":
                raise AutoReconnect()
            return await original(row, **changes)

        # 장비가 이미 탐지를 멈췄으므로 DB 쓰기 실패 후에는 보관한 응답부터 복구해야 한다.
        with patch.object(self.history, "_change", side_effect=disconnect):
            with self.assertRaises(AutoReconnect):
                await self.history.control(self.client, 17)
        self.assertEqual((await self.row())["status"], "REPORT_PENDING")
        await self.history.control(self.client, 17)
        self.client.start_situation.assert_awaited_once()
        self.assertEqual((await self.row())["status"], "CONFIRMED")

    async def test_unknown_id_and_direct_end(self):
        with self.assertRaises(SituationConflict):
            await self.history.control(self.client, 18)
        self.client.start_situation.assert_not_awaited()
        request_id = uuid4()
        self.client.end_situation.return_value = {
            "situation_id": 17, "request_id": str(request_id), "success": True, "message": "오탐 종료",
        }
        await self.history.control(self.client, 17, end_request=request_id)
        ended = await self.row()
        self.assertEqual(ended["status"], "ENDED")
        self.assertIsNone(ended["confirmedAt"])
        self.assertIsNone(ended["finalPosition"])
