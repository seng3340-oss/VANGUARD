import unittest
import uuid
from detecting.core import Session, TRACKING, OCCLUDED, LOST, Track
from detecting.vision import review_candidates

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
    def test_candidate_preview(self):
        a=Track(1,(0,0,10,10),.9);b=Track(2,(5,0,15,10),.9)
        self.assertEqual(review_candidates([a,b],[((6,5,8,6),.8)]),set())
        self.assertEqual(review_candidates([a,b],[((1,2,3,4),.8)]),{1})
