"""Stage 9 joint-station + sequencing regression tests; no physical motor connection."""
from tempfile import TemporaryDirectory
from pathlib import Path
import math

from vora_forward_kinematics import forward_kinematics
from vora_inverse_kinematics import solve_ik
from vora_position_library import (load_library, set_location, save_library,
                                   parse_joint_order)
from vora_task_planner import build_task, export_task
from vora_task_sequence import make_sequence
from vora_controller import RobotController
from test_stage8_1 import Fake


def reject(fn, fragment):
    try: fn()
    except Exception as e:
        assert fragment.lower() in str(e).lower(), (fragment, str(e))
    else: raise AssertionError('Expected rejection: '+fragment)


def joint_library():
    lib=load_library()
    src=lib['locations']['demo_cube'].copy()
    target=solve_ik(src['tcp_xyz_mm'],(0,0,0,0,0))
    assert target.accepted
    q=list(target.joint_degrees)
    src.update(pose_mode='joints',joint_angles_deg=q,
               approach_order='base > shoulder+elbow > wrist',
               contact_order='shoulder+elbow > base+wrist',
               retract_order='wrist > shoulder+elbow > base')
    lib=set_location(lib,'demo_cube',src)
    return lib,q


def test_positions_and_persistence():
    lib,q=joint_library()
    rec=lib['locations']['demo_cube']
    assert rec['pose_mode']=='joints' and math.dist(rec['tcp_xyz_mm'],forward_kinematics(q))<1e-8
    assert parse_joint_order(rec['approach_order'])==[['base'],['shoulder','elbow'],['wrist']]
    assert load_library()['locations']['demo_cube']['pose_mode']=='tcp'
    with TemporaryDirectory() as d:
        f=Path(d)/'stations.json';save_library(lib,f)
        restored=load_library(f)
        assert restored['locations']['demo_cube']['joint_angles_deg']==rec['joint_angles_deg']
        other=set_location(restored,'new_station',{'label':'New station','pose_mode':'joints',
                  'joint_angles_deg':q,'approach_z_mm':40,'wrist_roll_deg':q[4],
                  'gripper_open_us':800,'gripper_close_us':2500})
        assert other['locations']['new_station']['tcp_xyz_mm']==rec['tcp_xyz_mm']
    reject(lambda:parse_joint_order('base > shoulder > elbow'), 'exactly once')
    reject(lambda:parse_joint_order('base+wrist_servo > shoulder+elbow'), 'J5')
    bad=dict(rec);bad['wrist_roll_deg']=35
    reject(lambda:set_location(lib,'demo_cube',bad),'match')
    print('PASS 1: old TCP stations intact, joint targets persisted, derived XYZ exact, bad orders rejected')


def test_sequenced_transfer():
    lib,q=joint_library()
    task=build_task(lib,'demo_cube','demo_tray',(0,0,0,0,0),rpm=4.5)
    names=[st['name'] for st in task['steps']]
    assert any('approach_pickup_seq1_base'==n for n in names)
    assert any('approach_pickup_seq2_shoulder_elbow'==n for n in names)
    assert any('descend_to_pickup_seq1_shoulder_elbow'==n for n in names)
    assert any('lift_object_seq1_wrist'==n for n in names)
    assert sum(st['type']=='gripper' for st in task['steps'])==3
    for st in task['steps']:
        if st['type']=='move':
            assert len(st['plan']['waypoints'])>=2
            assert st['command'].startswith('MOVEJ ')
            assert st['plan']['max_rpm']==4.5
            assert all(abs(a-b)<1e-5 for a,b in zip(st['plan']['waypoints'][-1]['joints_deg'],st['plan']['goal_joints_deg']))
    contact=[st for st in task['steps'] if st['name'].startswith('descend_to_pickup')][-1]
    assert all(abs(a-b)<1e-6 for a,b in zip(contact['plan']['goal_joints_deg'],q))
    with TemporaryDirectory() as d:
        out=export_task(task,d)
        assert 'approach_pickup_seq1_base' in (out/'vora_task_pico_commands.txt').read_text()
        assert 'descend_to_pickup_seq1_shoulder_elbow' in (out/'vora_task_review.lua').read_text()
    tasks=make_sequence(lib,[('demo_cube','demo_tray'),('demo_tray','demo_cube')],(0,0,0,0,0),rpm=4.5)
    assert len(tasks)==2 and tasks[1]['initial_joints_deg']==tasks[0]['final_joints_deg']
    print('PASS 2: sequenced approach/contact/retract + exact joint goal, queue, review and command exports')


def test_voice_api_and_one_movej_per_group():
    lib,q=joint_library()
    src=lib['locations']['demo_cube'].copy()
    src['contact_order']='base+wrist > shoulder+elbow'  # safe direct path from HOME
    lib=set_location(lib,'demo_cube',src)
    with TemporaryDirectory() as d:
        fake=Fake()
        reviews=[]
        def review(steps,preview,status,cancel,log):reviews.append(len(steps))
        c=RobotController(d,client_factory=lambda port:(fake,{}),reviewer=review,
                          log=lambda m:None,sleep=lambda x:None)
        c.connect('mock'); c.initialize(operator_confirmed=True);c.confirm_reference(operator_confirmed=True)
        c.configure_speeds(motion=4.5)
        p=c.plan_location(lib,'demo_cube')
        planned=len([x for x in c.pending[1] if x['type']=='move'])
        assert planned==2  # contact order: base+wrist, then shoulder+elbow
        c.execute(p,operator_confirmed=True)
        real=[x for x in fake.commands if isinstance(x,tuple) and x[0]=='MOVEJ']
        assert len(real)==planned and all(x[-1]==4.5 for x in real)
        assert all(abs(a-b)<.15 for a,b in zip(c.last_pose,q))
        assert reviews and c.verified
        c.move_location(lib,'demo_tray',operator_confirmed=True)
        assert c.verified
    print('PASS 3: unchanged RobotController transfer API, new move_location API, no micro-waypoint streaming')


if __name__=='__main__':
    test_positions_and_persistence()
    test_sequenced_transfer()
    test_voice_api_and_one_movej_per_group()
    print('ALL THREE JOINT-POSITION TESTS PASSED (mock controller only).')
