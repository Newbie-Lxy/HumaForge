"""Geometry and history boundaries for the U04 release reader."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'humadojo/evaluation'))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'humadojo'))
from u04_native_reader import ColliderHull, ClothHistory

class Body:
    class Data:
        body_state_w=np.array([[[0,0,0,1,0,0,0,0,0,0,0,0,0]]],dtype=float)
    data=Data()

def cube():
    return ColliderHull([[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]],Body(),0)

def test_triangle_crosses_solid_without_inside_nodes():
    p=np.array([[-2,0,0],[2,0,0],[0,3,0]],dtype=float)
    assert cube().penetrates(p,np.array([[0,1,2]]))

def test_outside_face_and_contact_tolerance():
    p=np.array([[-2,0,1.01],[2,0,1.01],[0,3,1.01]])
    assert not cube().penetrates(p,np.array([[0,1,2]]))
    assert cube().touches(np.array([[1.002,0,0]]))
    assert not cube().touches(np.array([[1.01,0,0]]))

def test_hand_transport_requires_lift_and_breaks_on_unheld_motion():
    start=np.array([[0,0,.38],[.02,0,.38],[0,.02,.38]])
    history=ClothHistory(start,.375)
    assert history.update(start,True,False)==(False,False)
    lifted=start+[0,0,.1]
    assert history.update(lifted,False,False)==(False,False)
    assert history.update(lifted,True,False)==(True,True)
    assert history.update(lifted,False,False)==(True,True)
    assert history.update(lifted+[.05,0,0],False,False)==(True,False)

def test_placement_in_drum_does_not_break_transport():
    start=np.array([[0,0,.38],[.02,0,.38],[0,.02,.38]])
    history=ClothHistory(start,.375)
    history.update(start+[0,0,.1],True,False)
    assert history.update(start+[1,0,.1],False,True)==(True,True)
