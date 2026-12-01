"""Stage 10.1 regression tests: one-action SLEEP reset and auto-HOME transfer.
Fake Pico only; these tests do not establish physical positioning or safety.
"""
from pathlib import Path
from tempfile import TemporaryDirectory
from vora_controller import RobotController
from vora_position_library import load_library
from vora_stage6 import NAMES
from test_stage10 import make, Fake462

HOME=(0,0,0,0,0)

def test_sleep_capture_keeps_home_reference():
    with TemporaryDirectory() as d:
        robot,pico=make(d)
        robot.initialize(operator_confirmed=True)
        robot.move_joints((8,5,0,0,0),operator_confirmed=True)
        before=robot.status()
        commands_before=list(pico.commands)
        result=robot.reset_sleep_reference()
        after=robot.status()
        assert pico.commands[len(commands_before):]==['SET SLEEP ALL']
        assert result['set'] and result['joint_pulses']=={n:after['joints'][n]['current_pulses'] for n in NAMES}
        assert robot.verified and robot.last_pose[:2]==(8,5)
        assert all(after['joints'][n]['homed']==before['joints'][n]['homed'] and after['joints'][n]['limits']==before['joints'][n]['limits'] for n in NAMES)
        assert not any(cmd=='SET HOME ALL' for cmd in pico.commands)
    print('PASS 1 — SLEEP reset independent of HOME and no extra reference prompt')

def test_transfer_returns_home_one_checked_plan():
    with TemporaryDirectory() as d:
        robot,pico=make(d)
        robot.initialize(operator_confirmed=True)
        plan=robot.plan_transfer(load_library(),'demo_cube','demo_tray')
        steps=list(robot.pending[1])
        assert tuple(plan.goal)==HOME
        assert any(s['name']=='return_HOME_after_transfer' for s in steps)
        assert steps[-1]['plan']['goal_joints_deg']==list(HOME) or steps[-1]['plan']['goal_joints_deg']==[float(x) for x in HOME]
        assert (plan.directory/'vora_sequence_timeline.csv').exists()
        text=(plan.directory/'vora_sequence_pico_commands.txt').read_text()
        assert 'return_HOME_after_transfer' in text
        assert 'return_HOME_after_transfer' in (plan.directory/'vora_sequence_review.lua').read_text()
        robot.execute(plan,operator_confirmed=True)
        assert tuple(robot.last_pose)==HOME and robot.verified
        assert tuple(pico.q)==HOME
        # Return happens after releasing at destination, not before.
        last_grip=max(i for i,x in enumerate(pico.commands) if isinstance(x,tuple) and x[0]=='GRIP')
        last_move=max(i for i,x in enumerate(pico.commands) if isinstance(x,tuple) and x[0]=='MOVEJ')
        assert last_move>last_grip
    print('PASS 2 — transfer releases, retracts, returns HOME; full route included in preflight/exports')

def test_queue_returns_home_once_after_last_transfer():
    with TemporaryDirectory() as d:
        robot,pico=make(d);robot.initialize(operator_confirmed=True)
        plan=robot.plan_transfers(load_library(), [('demo_cube','demo_tray'),('demo_tray','demo_cube')])
        steps=robot.pending[1]
        assert tuple(plan.goal)==HOME
        assert sum(s['name']=='return_HOME_after_transfer' for s in steps)==1
        assert len([x for x in steps if x['type']=='gripper'])==6
        robot.execute(plan,operator_confirmed=True)
        assert tuple(robot.last_pose)==HOME
    print('PASS 3 — transfer queue returns HOME once at end; successful execution verified')

def test_sleep_with_non_neutral_wrist():
    with TemporaryDirectory() as d:
        robot,pico=make(d)
        robot.initialize(operator_confirmed=True)
        robot.move_joints((8,5,0,0,20),operator_confirmed=True)
        sleep_pose=robot.reset_sleep_reference()
        assert sleep_pose['wrist_servo_angle_deg']==110
        robot.move_joints(HOME,operator_confirmed=True)
        # Stand-in for firmware RETURN SLEEP: returns to the previously saved
        # software pulses and servo setpoints, without redefining HOME.
        def return_sleep(rpm):
            pico.commands.append('PARK')
            pico.pulses=list(pico.sleep_counts)
            pico.q=[*([x/40 for x in pico.sleep_counts]),pico.sleep_roll-90]
            pico.grip=pico.sleep_grip
            pico.parked=True
        pico.return_sleep=return_sleep
        robot.park(operator_confirmed=True)
        assert pico.commands[-1]=='PARK'
        assert pico.q[4]==20 and not robot.verified
    print('PASS 4 — Non-neutral saved wrist SLEEP works after returning HOME')

if __name__=='__main__':
    test_sleep_capture_keeps_home_reference()
    test_transfer_returns_home_one_checked_plan()
    test_queue_returns_home_once_after_last_transfer()
    test_sleep_with_non_neutral_wrist()
    print('STAGE 10.1 MOCK REGRESSION TESTS PASSED')
