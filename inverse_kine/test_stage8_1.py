"""Simulated USB tests, not physical safety or motion verification."""
import copy
from pathlib import Path
from tempfile import TemporaryDirectory
from vora_controller import RobotController, SLEEP_PULSES, TOL
from vora_stage6 import NAMES, EXPECTED_LIMITS
from vora_position_library import load_library
from vora_forward_kinematics import forward_kinematics

class Fake:
    def __init__(self):
        self.q=[0.]*5;self.pulses=[0]*4;self.home=False;self.parked=False;self.saved=False;self.pwm=False;self.grip=2500;self.commands=[];self.stopped=False;self.fault=None;self.fail_next=False;self.on_move=None
    def servo(self,pulse,**kw):
        return dict(signal_on=self.pwm,current_pulse_us=pulse if self.pwm else None,target_pulse_us=pulse if self.pwm else None,moving_setpoint=False,pulse_limits_us=[800,2500],**kw)
    def status(self):
        joints={}
        for i,n in enumerate(NAMES):
            p=self.pulses[i];joints[n]=dict(angle=self.q[i],target=self.q[i],current_pulses=p,target_pulses=p,completed_steps_since_boot=int(self.home),pulse_backend='software',enabled=True,stopped=self.stopped,moving=False,homed=self.home,coordinate_reference='manual_home' if self.home else 'arbitrary_power_on',outside_limits=self.parked and n in ('shoulder','elbow'),limits=list(EXPECTED_LIMITS[n]) if self.home else [None,None])
        return dict(hardware_motion_enabled=True,motion=dict(active=False,fault=self.fault),joints=joints,
                    wrist_servo=self.servo(round(1500+self.q[4]*100/9),commanded_angle_deg=self.q[4]+90 if self.pwm else None,target_angle_deg=self.q[4]+90 if self.pwm else None),gripper=self.servo(self.grip),
                    calibration=dict(sleep_relative_to_home_pulses=SLEEP_PULSES.copy(),working_limits_deg={n:list(EXPECTED_LIMITS[n]) for n in NAMES},startup_sleep_confirmed=self.saved),sleep=dict(set=self.saved,joint_pulses=SLEEP_PULSES.copy(),wrist_servo_us=1500,gripper_us=2500))
    def confirm_startup(self,rpm):self.commands.append('STARTUP');self.home=self.saved=self.pwm=True;self.parked=False
    def wake(self,rpm):self.commands.append('WAKE');self.q=[0.]*5;self.pulses=[0]*4;self.parked=False
    def return_sleep(self,rpm):self.commands.append('PARK');self.parked=True;self.q=[0,-19.98,-29.97,0,0];self.pulses=list(SLEEP_PULSES.values());self.grip=2500
    def movej(self,*q,max_rpm):
        self.commands.append(('MOVEJ',q,max_rpm));self.q[:4]=q;self.pulses=[round(v*40) for v in q]
        if self.on_move:self.on_move()
        if self.fail_next: self.fail_next=False;raise TimeoutError('ACK lost')
    def motion_status(self):return self.status()['motion']
    def wrist_servo_angle(self,a):self.commands.append(('WRIST',a));self.q[4]=a-90
    def gripper_us(self,p):self.commands.append(('GRIP',p));self.grip=p
    def stop(self):self.commands.append('STOP');self.stopped=True;self.pwm=False;self.saved=False
    def close(self):pass

def controller(d):
    f=Fake();c=RobotController(d,client_factory=lambda port:(f,{}),log=lambda m:None,sleep=lambda t:None,reviewer=fake_review);c.connect('fake');return c,f

def rejection(fn,part):
    try:fn()
    except Exception as e:assert part.lower() in str(e).lower(),str(e)
    else:raise AssertionError('Expected refusal '+part)

def fake_review(steps,p,status,cancel,log):
    # Test double only: receipt is used solely to simulate reviewer pass/reject.
    if not (p.directory/'review_result.txt').exists():raise RuntimeError('review rejected (test double)')

def approve(p):
    # Faked receipt for unit tests ONLY; real hardware requires real CoppeliaSim review.
    (p.directory/'review_result.txt').write_text(p.token+' 0 0\n')

def test_startup():
    with TemporaryDirectory() as d:
        c,f=controller(d)
        rejection(c.initialize,'confirm');assert f.commands==[]
        c.initialize(operator_confirmed=True);assert f.commands==['STARTUP'] and not c.verified
        rejection(lambda:c.plan_joints([1,0,0,0,0]),'reference')
        c.confirm_reference(operator_confirmed=True);c.park(operator_confirmed=True);assert f.commands[-1]=='PARK' and not c.verified
        c.initialize(operator_confirmed=True);assert f.commands[-1]=='WAKE' and not c.verified
    print('PASS 1 — connect, gated startup, HOME verification, park and wake')

def test_transfers():
    with TemporaryDirectory() as d:
        c,f=controller(d);c.initialize(operator_confirmed=True);c.confirm_reference(operator_confirmed=True)
        p=c.plan_joints([5,0,0,0,0]);assert p.review.exists();rejection(lambda:c.execute(p,operator_confirmed=True),'review')
        assert f.commands==['STARTUP'];p=c.plan_joints([5,0,0,0,0]);approve(p);q=c.execute(p,operator_confirmed=True);assert abs(q[0]-5)<TOL
        assert len([x for x in f.commands if isinstance(x,tuple) and x[0]=='MOVEJ'])==1
        rejection(lambda:c.execute(p,operator_confirmed=True),'current')
        p=c.plan_xyz(forward_kinematics([5,3,0,0,0]));approve(p);c.execute(p,operator_confirmed=True)
        lib=load_library();p=c.plan_transfer(lib,'demo_cube','demo_tray',15,-10);approve(p);dest=c.execute(p,operator_confirmed=True)
        assert abs(dest[4]+10)<TOL and f.grip==800
        assert ('GRIP',2500) in f.commands and ('WRIST',105.) in f.commands
        assert (p.directory/'vora_sequence_animator.lua').exists()
        c.gripper(1800,operator_confirmed=True);assert f.grip==1800
    print('PASS 2 — fresh review gate, joint/XYZ, complete transfer, servo/gripper targets')

def test_faults():
    with TemporaryDirectory() as d:
        c,f=controller(d);c.initialize(operator_confirmed=True);c.confirm_reference(operator_confirmed=True)
        p=c.plan_joints([1,0,0,0,0]);approve(p);f.q[0]=2
        rejection(lambda:c.execute(p,operator_confirmed=True),'unexpected pose');assert not c.verified and f.commands==['STARTUP']
        c.confirm_reference(operator_confirmed=True);p=c.plan_joints([4,0,0,0,0]);approve(p);f.fail_next=True
        rejection(lambda:c.execute(p,operator_confirmed=True),'ACK lost');assert f.commands[-1]=='STOP' and not c.verified
    with TemporaryDirectory() as d:
        c,f=controller(d);c.initialize(operator_confirmed=True);c.confirm_reference(operator_confirmed=True)
        p=c.plan_joints([4,0,0,0,0]);approve(p);f.on_move=c.request_stop
        rejection(lambda:c.execute(p,operator_confirmed=True),'STOP');assert f.commands[-1]=='STOP' and not c.verified
    print('PASS 3 — stale pose, lost ACK, and STOP cancel without retry')

if __name__=='__main__':
    test_startup();test_transfers();test_faults();print('All three simulated-controller tests passed. No physical hardware used.')
