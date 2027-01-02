"""Exercise current main's real JSON callbacks without DDS, MongoDB or models.

Only selected original source functions and constants are compiled; all transport
objects are in-memory doubles. This is not an end-to-end ROS network test.
"""
import ast
import asyncio
import json
import logging
from datetime import datetime, UTC
from pathlib import Path
from threading import RLock
from time import monotonic
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from uuid import uuid4

from detecting.core import Session, TRACKING, OCCLUDED, LOST


ROOT = Path(__file__).resolve().parents[5]


def source_members(relative, class_name, methods, constants=(), **bindings):
    """Compile the requested actual definitions, never a local parser substitute."""
    path = ROOT / relative
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    klass = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    definitions = {n.name: n for n in klass.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    assignments = {n.targets[0].id: n for n in tree.body if isinstance(n, ast.Assign)
                   and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name)}
    future = ast.parse("from __future__ import annotations").body[0]
    module = ast.Module(body=[future, *(assignments[k] for k in constants),
                              *(definitions[k] for k in methods)], type_ignores=[])
    scope = dict(json=json, datetime=datetime, UTC=UTC, monotonic=monotonic,
                 LOGGER=logging.getLogger(__name__), asyncio=asyncio, String=NS, **bindings)
    exec(compile(module, str(path), "exec"), scope)
    return NS(**{name: scope[name] for name in (*methods, *constants)})


class ProtocolCompatibility(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        cls.monitor = source_members("src/app/backend/app/services/monitor.py", "Monitor",
            ("receive_cctv_detection",), ("CCTV_TRACKING_STATES", "CCTV_DETECTION_TOPIC"))
        cls.client = source_members("src/vanguard_interface/vanguard_interface/cctv_client.py", "CctvClient",
            ("end_situation", "receive_response"),
            ("MAX_SITUATION_ID", "END_SITUATION_TOPIC", "END_SITUATION_RESPONSE_TOPIC"),
            EndSituationPendingError=RuntimeError)
        cls.sender = source_members("src/vision/cctv/detecting/detecting/node.py", "Detecting",
            ("send", "on_json_end"), time=NS(monotonic=monotonic))

    def setUp(self):
        self.s = Session()
        # Synthetic situation only: no camera, model, association or physical output.
        self.assertTrue(self.s.start(7, 0., 100))
        self.sid = self.s.active[0]
        self.receiver = NS(
            cctv_detection=None,
            situations=NS(ending=None, observe=Mock()),
            reported_situation=None,
        )
        self.published = []
        self.responses = []

    def receive(self, payload):
        self.monitor.receive_cctv_detection(self.receiver, NS(data=json.dumps(payload, allow_nan=False)))
        return self.receiver.cctv_detection[2]

    def test_tracking_occluded_lost_and_empty(self):
        self.s.update(.1, 200, 7, (1., 2.), True)
        payload = self.s.snapshot(.1, 200)
        self.assertEqual(payload["tracks"][0]["tracking_state"], TRACKING)
        self.assertTrue(payload["tracks"][0]["position_valid"])
        self.assertEqual(self.receive(payload), {"trackCount":1,"situationIds":[self.sid],
                                                "tracking":1,"occluded":0,"lost":0})
        self.s.update(.2, 300, None, None, False)
        payload = self.s.snapshot(.2, 300)
        self.assertEqual(payload["tracks"][0]["tracking_state"], OCCLUDED)
        self.assertFalse(payload["tracks"][0]["position_valid"])
        self.assertEqual(self.receive(payload)["occluded"], 1)
        payload = self.s.snapshot(1.2, 400)
        self.assertEqual(payload["tracks"][0]["tracking_state"], LOST)
        self.assertFalse(payload["tracks"][0]["position_valid"])
        self.assertEqual(self.receive(payload)["lost"], 1)
        self.assertTrue(self.s.end(self.sid)[0])
        self.assertEqual(self.receive(self.s.snapshot(1.3, 500)), {"trackCount":0,"situationIds":[],
                                                               "tracking":0,"occluded":0,"lost":0})
        self.assertEqual(self.monitor.CCTV_DETECTION_TOPIC,"/cam/detect")

    def test_receiver_rejects_malformed_and_invalid_state(self):
        self.receive(self.s.snapshot(.1, 200))
        prior = self.receiver.cctv_detection
        for data in ("{", "[]", '{"tracks":null}', '{"tracks":[{"situation_id":true,"tracking_state":0}]}',
                     '{"tracks":[{"situation_id":1,"tracking_state":3}]}'):
            self.monitor.receive_cctv_detection(self.receiver, NS(data=data))
            self.assertIs(self.receiver.cctv_detection, prior)

    async def test_real_client_and_sender_end_roundtrip(self):
        client = NS(pending={})
        def response(msg):
            self.responses.append(json.loads(msg.data))
            self.client.receive_response(client, msg)
        def detection(msg):
            self.published.append(json.loads(msg.data))
            self.monitor.receive_cctv_detection(self.receiver, msg)
        node = NS(p={"interface":"json"}, lock=RLock(), session=self.s, now_ns=lambda:123,
                  detect_pub=NS(publish=detection), end_response=NS(publish=response))
        node.send=lambda payload:self.sender.send(node,payload)
        client.publisher=NS(get_subscription_count=lambda:1,
                            publish=lambda msg:self.sender.on_json_end(node,msg))
        client.response=NS(get_publisher_count=lambda:1)
        rid=uuid4()
        result=await self.client.end_situation(client,self.sid,request_id=rid,timeout=.5)
        self.assertTrue(result["success"])
        self.assertEqual(result["request_id"],str(rid))
        self.assertEqual(result["situation_id"],self.sid)
        self.assertEqual(self.published[-1]["tracks"],[])
        self.assertEqual(self.receiver.cctv_detection[2]["trackCount"],0)
        self.assertEqual(client.pending,{})
        repeat=await self.client.end_situation(client,self.sid,request_id=rid,timeout=.5)
        self.assertEqual(repeat,result)
        unknown=await self.client.end_situation(client,self.sid,request_id=uuid4(),timeout=.5)
        self.assertFalse(unknown["success"])
        self.assertEqual(self.client.END_SITUATION_TOPIC,"/detecting/end_situation")
        self.assertEqual(self.client.END_SITUATION_RESPONSE_TOPIC,"/detecting/end_situation/response")

    async def test_client_ignores_mismatched_response(self):
        rid=uuid4()
        pending=asyncio.get_running_loop().create_future()
        client=NS(pending={str(rid):(self.sid,pending)})
        payload=dict(request_id=str(rid),situation_id=(self.sid+1)%(1<<53),success=True,message="test")
        self.client.receive_response(client,NS(data=json.dumps(payload)))
        self.assertFalse(pending.done())
        payload["situation_id"]=self.sid
        self.client.receive_response(client,NS(data=json.dumps(payload)))
        self.assertEqual(pending.result(),payload)
