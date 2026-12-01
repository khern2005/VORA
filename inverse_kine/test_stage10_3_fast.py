"""No-hardware test for Fast TCP-box mode. Existing Stage 10.2 tests unchanged."""
import tempfile
from vora_keepout import BOX_MIN_MM,BOX_MAX_MM,check_tcp,is_in_keepout
from vora_forward_kinematics import forward_kinematics
from vora_controller import RobotController
from vora_fast_tcp_review import fast_tcp_review
from test_stage10 import Fake462

class FakeWithAccel(Fake462):
    def status(self):
        s=super().status()
        for n in ('base','shoulder','elbow','wrist'):
            s['joints'][n]['accel_rpm_per_s']=0.5
        return s


def test_fast():
    assert BOX_MIN_MM==(-348.,-231.,-250.)
    assert BOX_MAX_MM==(152.,269.,425.)
    assert is_in_keepout(forward_kinematics((0,90,0,0,0)))
    assert not is_in_keepout(forward_kinematics((0,0,0,0,0)))
    with tempfile.TemporaryDirectory() as d:
        fake=FakeWithAccel()
        c=RobotController(output=d,client_factory=lambda port:(fake,{}),log=lambda msg:None,sleep=lambda sec:None)
        assert c.reviewer is fast_tcp_review
        c.connect('fake');c.initialize(operator_confirmed=True)
        c.move_joints((5,0,0,0,0),operator_confirmed=True)
        assert ('MOVEJ',(5,0,0,0),5.0) in fake.commands
        before=len([x for x in fake.commands if isinstance(x,tuple) and x[0]=='MOVEJ'])
        try:
            c.move_joints((0,90,0,0,0),operator_confirmed=True)
        except ValueError as e:
            assert 'KEEP-OUT REJECTED' in str(e),str(e)
        else:raise AssertionError('The blocked path should not move')
        after=len([x for x in fake.commands if isinstance(x,tuple) and x[0]=='MOVEJ'])
        assert before==after
    print('PASS: direct MOVEJ, fast FK box check, no mesh process, block before motion')

if __name__=='__main__':test_fast()

def test_joint_transfer_without_ik():
    import time
    from vora_position_library import load_library, set_location
    import vora_stage6
    def record(name, q):
        return {'label':name, 'pose_mode':'joints', 'joint_angles_deg':list(q),
                'approach_joint_angles_deg':list(q), 'approach_z_mm':50,
                'wrist_roll_deg':q[4], 'gripper_open_us':800,
                'gripper_close_us':2500,
                'approach_order':'', 'contact_order':'', 'retract_order':''}
    lib=load_library()
    lib=set_location(lib,'test_src',record('Test source',(5,8,0,0,0)))
    lib=set_location(lib,'test_dest',record('Test destination',(15,5,0,0,0)))
    old= vora_stage6.solve_ik
    def fail_ik(*args,**kwargs):raise AssertionError('IK should NOT run for joint-defined transfers')
    vora_stage6.solve_ik=fail_ik
    try:
        with tempfile.TemporaryDirectory() as d:
            fake=FakeWithAccel()
            c=RobotController(output=d,client_factory=lambda port:(fake,{}),log=lambda msg:None,sleep=lambda sec:None)
            c.connect('fake');c.initialize(operator_confirmed=True)
            t=time.perf_counter()
            result=c.transfer(lib,'test_src','test_dest',operator_confirmed=True)
            elapsed=time.perf_counter()-t
            assert len([r for r in fake.commands if isinstance(r,tuple) and r[0]=='MOVEJ'])>=2
            assert result==(0.,0.,0.,0.,0.)
            assert c.verified
            print(f'PASS: joint-defined transfer avoided IK and returned HOME; simulated controller {elapsed:.3f} s')
    finally:
        vora_stage6.solve_ik=old

if __name__=='__main__':test_joint_transfer_without_ik()
