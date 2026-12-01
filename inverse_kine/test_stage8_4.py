"""No physical robot or installed simulator required: fake Pico and mock sim API."""
import math, tempfile
from vora_controller import RobotController
from vora_auto_review import review_scene, build_samples, ramp_samples, JOINTS, MESHES
from vora_forward_kinematics import forward_kinematics
from vora_stage6 import path_samples
from vora_position_library import load_library
from test_stage8_1 import Fake, rejection

class Scene:
    simulation_stopped=0
    def __init__(self):
        self.q=[math.radians(3),0,0,0,0];self.hit=False;self.near=False;self.state=0;self.mismatch=False
    def getSimulationState(self):return self.state
    def getObject(self,name):return [*JOINTS,*MESHES,'VORA_TCP'].index(name[1:])+1
    def getJointPosition(self,h):return self.q[h-1]
    def setJointPosition(self,h,q):self.q[h-1]=q
    def getObjectPosition(self,tcp,base):return [(v+(5 if self.mismatch else 0))/1000 for v in forward_kinematics([math.degrees(v) for v in self.q])]
    def checkCollision(self,a,b):return [int(self.hit),[]]
    def checkDistance(self,a,b,threshold):return [int(self.near),[]] if self.near else [0,[]]

def test_review():
    sc=Scene(); saved=sc.q[:];start=(0,0,0,0,0);goal=(5,15,0,0,0)
    steps=[{'type':'move','name':'test','plan':{'waypoints':path_samples(start,goal),'current_joints_deg':start,'goal_joints_deg':goal}}]
    poses=build_samples(steps,0.5,[1,2,3,4]); assert len(poses)>len(steps[0]['plan']['waypoints'])
    r=review_scene(sc,poses); assert r['checks']==10*len(poses) and sc.q==saved
    sc.hit=True;rejection(lambda:review_scene(sc,poses),'COLLISION');assert sc.q==saved
    sc.hit=False;sc.near=True;rejection(lambda:review_scene(sc,poses),'CLEARANCE');assert sc.q==saved
    sc.near=False;sc.mismatch=True;rejection(lambda:review_scene(sc,poses),'FK mismatch');assert sc.q==saved
    sc.mismatch=False;sc.state=1;rejection(lambda:review_scene(sc,poses),'Stop CoppeliaSim');assert sc.q==saved
    r=ramp_samples(start,goal,0.5,[1,2,3,4]);assert all(abs(a-b)<1e-6 for a,b in zip(r[-1]['joints_deg'],goal))
    assert max(max(abs(a-b) for a,b in zip(x['joints_deg'],y['joints_deg'])) for x,y in zip(r,r[1:])) <=2+1e-8
    print('PASS 1 — nominal/ramp review, collision/clearance/FK rejection and scene restoration (mock API)')

def setup(d, reviewer):
    f=Fake();c=RobotController(d,client_factory=lambda port:(f,{}),log=lambda m:None,sleep=lambda t:None,reviewer=reviewer);c.connect('fake');c.initialize(operator_confirmed=True);c.confirm_reference(operator_confirmed=True);return c,f

def test_one_click():
    with tempfile.TemporaryDirectory() as d:
        calls=[]
        def review(steps,preview,status,cancel,log):
            calls.append(steps);return review_scene(Scene(),build_samples(steps,preview.rpm,[1]*4))
        c,f=setup(d,review);c.configure_speeds(motion=3.5)
        c.move_joints([5,0,0,0,15],operator_confirmed=True)
        assert [x for x in f.commands if isinstance(x,tuple)]==[('MOVEJ',(5,0,0,0),3.5),('WRIST',105.)]
        p=c.plan_transfer(load_library(),'demo_cube','demo_tray',15,-10)
        # Count every planned movement phase, never sample count.
        phases=[x['type'] for x in c.pending[1]];f.commands.clear();c.execute(p,operator_confirmed=True)
        assert sum(x[0]=='MOVEJ' for x in f.commands)==phases.count('move')
        assert sum(x[0]=='WRIST' for x in f.commands)==phases.count('wrist_servo')
        assert sum(x[0]=='GRIP' for x in f.commands)==3 and len(calls)==2
        assert not (p.directory/'review_result.txt').exists()
        assert c.verified
    print('PASS 2 — one-click live move and transfer, one endpoint command per phase, user-selected speed')

def test_rejection():
    with tempfile.TemporaryDirectory() as d:
        def reject(*args):raise RuntimeError('simulator unavailable')
        c,f=setup(d,reject);rejection(lambda:c.move_joints([5,0,0,0,0],operator_confirmed=True),'unavailable')
        assert f.commands==['STARTUP'] and c.verified and not c.rehome_required
        c.reviewer=lambda *args:None;f.on_move=c.request_stop;rejection(lambda:c.move_joints([5,0,0,0,0],operator_confirmed=True),'STOP')
        assert f.commands[-1]=='STOP' and c.rehome_required and not c.verified
    print('PASS 3 — reject without motor command, STOP during motion and reference lock')

if __name__=='__main__':test_review();test_one_click();test_rejection()
