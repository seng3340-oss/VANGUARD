"""R1 spatial policy, R3 temporal confirmation and model-result alignment."""
import unittest
from types import SimpleNamespace as NS
from detecting.pose_association import Person, Prop, Wrist, Observation, observe, FiveConsecutive
from detecting.vision import pose_tracks, wrist_markers


class Tensor:
    def __init__(self, values): self.values = values
    def cpu(self): return self
    def tolist(self): return self.values


class PoseTests(unittest.TestCase):
    def setUp(self):
        self.prop = Prop((10,10,20,20), .9)
        self.a = Person(1,(0,0,100,100),(Wrist(15,15,.9),))
        self.b = Person(2,(0,0,100,100),(Wrist(30,15,.9),))

    def test_r1_spatial_and_ambiguity(self):
        self.assertEqual(observe([self.a,self.b],[self.prop]).candidate,1)
        b = Person(2,self.b.box,(Wrist(25,15,.9),))
        self.assertEqual(observe([self.a,b],[self.prop]).reason,'AMBIGUOUS')
        self.assertEqual(observe([self.a],[self.prop,self.prop]).reason,'MULTIPLE_PROPS')
        self.assertEqual(observe([Person(3,self.b.box,(Wrist(15,15,.34),))],[self.prop]).reason,'NO_VALID_WRIST')
        self.assertEqual(observe([Person(3,self.b.box,(Wrist(51,15,.9),))],[self.prop],max_distance=35).reason,'TOO_FAR')

    def test_five_observations(self):
        gate=FiveConsecutive()
        obs=Observation(1,'CANDIDATE')
        for _ in range(4): self.assertIsNone(gate.step(obs))
        self.assertIsNone(gate.step(Observation(None,'NO_PROP')))
        for _ in range(4): self.assertIsNone(gate.step(obs))
        self.assertEqual(gate.step(obs),1)
        self.assertIsNone(gate.step(obs))

    def test_pose_rows_preserve_identity(self):
        rows=[[[0,0,0] for _ in range(17)] for _ in range(2)]
        rows[0][9]=[11,12,.9]; rows[1][10]=[30,31,.8]
        result=NS(boxes=NS(id=Tensor([17,4]),xyxy=Tensor([[0,0,40,40],[10,10,50,50]]),conf=Tensor([.7,.8])),
                  keypoints=NS(data=Tensor(rows)))
        tracks=pose_tracks(result)
        self.assertEqual([t.ident for t in tracks],[17,4])
        self.assertEqual(tracks[0].wrists[0],Wrist(11,12,.9,"L"))
        self.assertEqual(tracks[1].wrists[1],Wrist(30,31,.8,"R"))
        result.keypoints.data=Tensor(rows[:1])
        with self.assertRaises(RuntimeError): pose_tracks(result)
        result.keypoints=None
        self.assertEqual(pose_tracks(result)[0].wrists,())
        result.boxes.id=None
        self.assertEqual(pose_tracks(result),[])

    def test_wrist_markers(self):
        wrists=(Wrist(12,14,.8,"L"),Wrist(20,22,.2,"R"),Wrist(0,0,.8,"L"),
                Wrist(400,0,.8,"R"),Wrist(float("nan"),2,.8,"L"))
        self.assertEqual(list(wrist_markers(wrists,100,100)),
                         [((12,14),"L",.8,True),((20,22),"R",.2,False)])

    def test_distance_config(self):
        from detecting.core import Session, Track
        track=Track(1,(0,0,100,100),.9,(Wrist(55,15,.9,"L"),))
        objects=[(self.prop.box,self.prop.confidence)]
        old=Session(pose_max_distance_px=35)
        new=Session()
        for i in range(5):
            old.consider([track],objects,i*.04,i)
            picked=new.consider([track],objects,i*.04,i)
        self.assertIsNone(old.active)
        self.assertEqual(old.selection_reason,"TOO_FAR")
        self.assertEqual(old.selection_distance_px,40.)
        self.assertEqual(picked,1)
        self.assertEqual(new.selection_reason,"SELECTED")
        for value in (0,-1,float("nan"),float("inf")):
            with self.assertRaises(ValueError): Session(pose_max_distance_px=value)
