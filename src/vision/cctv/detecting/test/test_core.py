import unittest
import uuid
from detecting.core import Session, TRACKING, OCCLUDED, LOST, Track
from detecting.core import nearest_track
from detecting.pose_association import Wrist

class Tests(unittest.TestCase):
    def setUp(self):
        self.s=Session()
        self.assertTrue(self.s.start(7,0.,100))
        self.sid=self.s.active[0]
    def snap(self,t):return self.s.snapshot(t,int(t*1e9))["tracks"][0]
    def test_valid(self):
        self.s.update(.1,200,7,(1.,2.),True)
        t=self.snap(.1)
        self.assertTrue(t["position_valid"])
        self.assertEqual(t["position"]["x"],1)
        self.assertEqual(len(t["path"]),1)
    def test_invalid_and_last_position(self):
        self.s.update(.1,200,7,(1.,2.),True)
        self.s.update(.2,300,7,None,True)
        t=self.snap(.2);self.assertFalse(t["position_valid"])
        self.assertEqual(t["tracking_state"],TRACKING)
        self.assertEqual(t["position"]["x"],1)
    def test_occlusion_and_loss(self):
        self.s.update(.1,200,None,None,False)
        self.assertEqual(self.snap(.1)["tracking_state"],OCCLUDED)
        self.assertEqual(self.snap(1.1)["tracking_state"],LOST)
        self.s.update(1.2,300,7,(2,2),True)
        self.assertFalse(self.snap(1.2)["position_valid"])
    def test_no_auto_switch(self):
        self.assertFalse(self.s.start(8,.1,200))
        self.s.update(.1,200,8,(2,2),True)
        self.assertFalse(self.snap(.1)["position_valid"])
    def test_stale(self):
        self.s.update(.1,200,7,(1,2),True)
        self.assertFalse(self.snap(.7)["position_valid"])
    def test_report_pauses_at_published_coordinate_and_retries(self):
        # 탐지 타이머 사이에 다음 프레임이 처리되면 추론 캐시와 발행 좌표가 달라진다.
        # 서비스는 화면에 전달된 좌표 및 마지막 관측 시각을 그대로 반환해야 한다.
        self.s.update(.1, 222, 7, (0., -1.25), True)
        self.assertIsNone(self.s.report(self.sid)[0])
        payload = self.s.snapshot(.11, 333)
        self.s.published(payload)
        self.s.update(.14, 444, 7, (3., 5.), True)
        self.assertIsNone(self.s.report(self.sid + 1)[0])
        self.assertIsNone(self.s.reported)
        answer, _ = self.s.report(self.sid)
        self.assertEqual(answer["point"], {"x": 0., "y": -1.25, "z": 0.})
        self.assertEqual(answer["stamp"], {"sec": 0, "nanosec": 222})
        self.assertEqual(answer["frame_id"], "map")
        self.assertEqual(self.s.report(self.sid)[0], answer)
        self.assertFalse(self.s.end(self.sid + 1)[0])
        self.assertIsNotNone(self.s.reported)
        self.assertTrue(self.s.end(self.sid)[0])
        self.assertIsNone(self.s.reported)
        self.assertIsNone(self.s.report(self.sid)[0])

    def test_report_rejects_invalid_last_position_and_does_not_stop_detection(self):
        self.s.update(.1, 222, 7, (3., 4.), True)
        self.s.published(self.s.snapshot(.11, 333))
        # 좌표가 무효인 메시지 안에 과거 좌표가 남아 있어도 새 상황의 최종 값으로 쓰지 않는다.
        self.s.update(.2, 333, 7, None, True)
        self.s.published(self.s.snapshot(.21, 444))
        self.assertIsNone(self.s.report(self.sid)[0])
        self.assertIsNone(self.s.reported)
        self.s.update(.3, 555, 7, (5., 6.), True)
        self.s.published(self.s.snapshot(.31, 666))
        self.assertEqual(self.s.report(self.sid)[0]["point"]["x"], 5.)

    def test_end(self):
        self.assertFalse(self.s.end(123)[0])
        self.assertTrue(self.s.end(self.sid)[0])
        self.assertEqual(self.s.snapshot(2,0)["tracks"],[])
    def test_json_retry(self):
        req=dict(request_id=str(uuid.uuid4()),situation_id=self.sid)
        a=self.s.request(req);self.assertTrue(a["success"])
        self.assertEqual(a,self.s.request(req))
        self.assertFalse(self.s.request(dict(req,situation_id=1))["success"])
        self.assertIsNone(self.s.request(dict(req,situation_id=True)))
    def test_nan_and_duplicate(self):
        self.s.update(.1,200,7,(float("nan"),2),True)
        self.assertFalse(self.snap(.1)["position_valid"])
        self.s.update(.2,300,7,(1,2),True);self.s.update(.3,400,7,(1,2),True)
        self.assertEqual(len(self.snap(.3)["path"]),1)
    def test_uuid_format_accepted_by_task(self):
        rid="{" + str(uuid.uuid4()) + "}"
        self.assertTrue(self.s.request(dict(request_id=rid,situation_id=self.sid))["success"])

class AutomaticSelectionTests(unittest.TestCase):
    def setUp(self):
        self.s=Session()
        self.a=Track(1,(0,0,60,100),.9,(Wrist(57,51,.9),))
        self.b=Track(2,(65,45,85,65),.9,(Wrist(74,52,.9),))
        self.objects=[((55,49,59,53),.8)]

    def test_box_distance_not_center_distance(self):
        # The object lies inside the large box, but is closer to the small box's center.
        self.assertEqual(nearest_track([self.b,self.a],self.objects).ident,1)

    def test_outside_both_boxes(self):
        self.assertEqual(nearest_track([self.a,self.b],[((61,50,63,52),.8)]).ident,1)

    def test_overlap_tie_break(self):
        a=Track(1,(0,0,20,20),.9)
        b=Track(2,(5,5,25,25),.9)
        self.assertEqual(nearest_track([a,b],[((14,14,16,16),.8)]).ident,2)

    def test_highest_confidence_object(self):
        self.assertEqual(nearest_track([self.a,self.b],self.objects+[((72,50,76,54),.9)]).ident,2)

    def confirm(self, tracks, objects, start=0.):
        for i in range(4):
            self.assertIsNone(self.s.consider(tracks,objects,start+i*.04,100+i))
        return self.s.consider(tracks,objects,start+.16,104)

    def test_first_selection_never_switches_or_reacquires_after_lost(self):
        self.assertEqual(self.confirm([self.a,self.b],self.objects),1)
        token=self.s.active
        self.assertIsNone(self.s.consider([self.b],[((72,50,76,54),.9)],.2,200))
        self.s.update(.3,200,None,None,False)
        self.assertEqual(self.s.snapshot(1.2,300)["tracks"][0]["tracking_state"],LOST)
        self.assertIsNone(self.s.consider([self.a],self.objects,1.3,400))
        self.s.update(1.3,400,1,(2.,3.),True)
        self.assertEqual(self.s.active,token)
        self.assertFalse(self.s.snapshot(1.3,400)["tracks"][0]["position_valid"])

    def test_no_person_first_frame_allows_later_selection(self):
        self.assertIsNone(self.s.consider([],self.objects,0.,100))
        self.assertEqual(self.confirm([self.a],self.objects,.04),1)

    def test_end_needs_clear_frame_before_next_detection(self):
        self.confirm([self.a],self.objects)
        sid=self.s.active[0]
        self.assertTrue(self.s.end(sid)[0])
        self.assertIsNone(self.s.consider([self.b],self.objects,.2,200))
        self.assertIsNone(self.s.consider([self.b],[],.3,300))
        self.assertEqual(self.confirm([self.b],self.objects,.4),2)
        self.assertNotEqual(self.s.active[0],sid)

    def test_lock_does_not_require_prop_or_wrist_after_confirmation(self):
        self.confirm([self.a],self.objects)
        empty_wrist=Track(1,self.a.box,.9)
        self.assertIsNone(self.s.consider([empty_wrist],[],.2,200))
        self.s.update(.2,200,1,(1.,2.),True)
        self.assertTrue(self.s.snapshot(.2,200)["tracks"][0]["position_valid"])

    def test_missing_and_changed_candidate_reset(self):
        for i in range(4):
            self.assertIsNone(self.s.consider([self.a],self.objects,i*.04,100))
        self.assertIsNone(self.s.consider([self.a],[],.16,200))
        self.assertEqual(self.s.initial.count,0)
        for i in range(4):
            self.assertIsNone(self.s.consider([self.a],self.objects,.2+i*.04,300))
        self.assertEqual(self.confirm([self.b],self.objects,.4),2)

    def test_no_bbox_fallback_for_missing_wrist_or_ambiguous(self):
        a=Track(1,self.a.box,.9)
        b=Track(2,self.b.box,.9,(Wrist(58,51,.9),))
        for i in range(8):
            self.assertIsNone(self.s.consider([a],self.objects,i*.04,100))
        for i in range(8):
            self.assertIsNone(self.s.consider([self.a,b],self.objects,.4+i*.04,100))
        self.assertIsNone(self.s.active)
