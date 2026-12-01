"""Geometry math and fail-closed logic tests, without native FCL or a robot."""
import tempfile, threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from vora_forward_kinematics import JOINTS, rotate_about_axis, TCP_HOME_MM, forward_kinematics
from vora_portable_review import link_matrices, MeshModel, automatic_review
from vora_auto_review import PAIRS

centers=np.array([j[0] for j in JOINTS])/1000
axes=np.array([j[1] for j in JOINTS]); homes=np.repeat(np.eye(4)[None,:,:],6,axis=0)
homes[:, :3,3]=np.array([[0,0,0],*([j[0] for j in JOINTS])])/1000

def rejection(fn,part):
    try:fn()
    except (ValueError,RuntimeError) as e:assert part in str(e),str(e)
    else:raise AssertionError('Expected rejection')

def test_math():
    for q in ([0]*5,[10,20,-10,15,20],[-36.56,155.56,-16.48,-5.64,14.13],[47.81,162.22,-.64,-17.45,-52.81]):
        ms=link_matrices(q,centers,axes,homes)
        for i,m in enumerate(ms):
            p=np.array([.012,.034,.056,1]); ref=(homes[i]@p)[:3]*1000
            for (c,a),angle in zip(reversed(JOINTS[:i]),reversed(q[:i])):ref=rotate_about_axis(ref,c,a,angle)
            np.testing.assert_allclose((m@p)[:3]*1000,ref,atol=1e-8)
        local=np.linalg.inv(homes[-1])@np.r_[np.array(TCP_HOME_MM)/1000,1]
        np.testing.assert_allclose((ms[-1]@local)[:3]*1000,forward_kinematics(q),atol=1e-8)
    print('PASS 1: all link transformations agree with independent point rotations and FK')

def test_validation():
    model=MeshModel.__new__(MeshModel);model.centers=centers;model.axes=axes;model.homes=homes
    model.fixture_q=np.array([[0]*5,[10,20,-10,15,20],[-36.56,155.56,-16.48,-5.64,14.13]])
    model.fixture_m=np.array([model.matrices(q) for q in model.fixture_q]);model.fixture_flags=np.zeros((3,len(PAIRS)),dtype=int);model.fixture_flags[1,0]=1;model.fixture_flags[2,1]=2
    model.validate_data()
    model.flags=lambda q:model.fixture_flags[np.argmin(np.linalg.norm(model.fixture_q-q,axis=1))].copy()
    assert model.validate()['fixtures']==3
    assert model.review([{'q':[0]*5,'name':'home'}])['checks']==10
    rejection(lambda:model.review([{'q':model.fixture_q[1],'name':'near'}]),'CLEARANCE')
    rejection(lambda:model.review([{'q':model.fixture_q[2],'name':'red'}]),'COLLISION')
    model.flags=lambda q:np.zeros(len(PAIRS),dtype=int)
    rejection(model.validate,'missed a simulator warning')
    print('PASS 2: mocked fixture agreement, clearance/collision rejection, false-clear rejection')

def test_missing():
    with tempfile.TemporaryDirectory() as d, patch('vora_portable_review.MODEL',Path(d)/'absent.npz'):
        rejection(lambda:automatic_review([],SimpleNamespace(),{},threading.Event(),print),'model missing')
    print('PASS 3: missing export fails closed')

if __name__=='__main__':test_math();test_validation();test_missing()
