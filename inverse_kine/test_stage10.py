"""Stage 10 host-only tests. No Pico USB, motor power, or simulation."""
import inspect
import tempfile
import sys, types
# Offline runner can execute without pyserial installed. Real deployments
# install pyserial from requirements_pi.txt; this stub never touches USB.
try:
    import serial  # noqa
except ImportError:
    serial_stub=types.ModuleType('serial')
    tools_stub=types.ModuleType('serial.tools')
    ports_stub=types.ModuleType('serial.tools.list_ports')
    ports_stub.comports=lambda:[]
    tools_stub.list_ports=ports_stub
    serial_stub.tools=tools_stub
    sys.modules['serial']=serial_stub
    sys.modules['serial.tools']=tools_stub
    sys.modules['serial.tools.list_ports']=ports_stub
from pathlib import Path

from vora_controller import RobotController, NAMES
from vora_link import VoraClient
from test_stage8_1 import Fake

class Fake462(Fake):
    def __init__(self):
        super().__init__()
        self.enables={n:True for n in NAMES}
        self.last_speed=None
        self.sleep_counts=None
        self.sleep_servo_us=None
        self.sleep_roll=None
        self.sleep_grip=None
    def status(self):
        s=super().status()
        for n in NAMES: s['joints'][n]['enabled']=self.enables[n]
        if self.sleep_counts is not None:
            s['sleep']['set']=True
            s['sleep']['joint_pulses']=dict(zip(NAMES,self.sleep_counts))
            s['sleep']['wrist_servo_us']=self.sleep_servo_us
            s['sleep']['wrist_servo_angle_deg']=self.sleep_roll
            s['sleep']['gripper_us']=self.sleep_grip
        return s
    def set_sleep(self):
        self.commands.append('SET SLEEP ALL')
        self.sleep_counts=list(self.pulses)
        self.sleep_servo_us=self.status()['wrist_servo']['current_pulse_us']
        self.sleep_roll=self.q[4]+90
        self.sleep_grip=self.grip
        return {'ok':True,'message':'SLEEP captured; HOME preserved'}
    def capabilities(self):
        return {'data':{'default_move_rpm':5.0,'default_other_rpm':2.0}}
    def enable(self,n):
        self.commands.append(('ENABLE',n));self.enables[n]=True
        return {'ok':True}
    def disable(self,n):
        self.commands.append(('DISABLE',n));self.enables[n]=False
        return {'ok':True}
    def jog(self,joint,action,rpm):
        self.commands.append(('JOG',joint,action,rpm))
        i=NAMES.index(joint);delta=5 if action=='+' else -5
        self.q[i]+=delta
        self.pulses[i]+=round(delta*40)
    def find(self,joint,rpm): self.commands.append(('FIND',joint,rpm))
    def set_home(self,which):
        assert which=='ALL'
        self.commands.append('SET HOME ALL')
        self.q=[0.]*5;self.pulses=[0]*4;self.home=True;self.pwm=True
    def set_limits(self,n,lo,hi): self.commands.append(('LIMIT',n,lo,hi))
    def wrist_servo_home(self):
        self.commands.append('WRIST SERVO HOME'); self.pwm=True; self.q[4]=0
    def gripper_close(self):
        self.commands.append('GRIPPER CLOSE'); self.pwm=True; self.grip=2500

def make(d):
    f=Fake462()
    c=RobotController(output=d,client_factory=lambda port:(f,{}),
                      log=lambda m:None,sleep=lambda s:None,
                      reviewer=lambda *args:None)
    c.connect('TEST')
    return c,f

def test_startup_move_and_defaults():
    with tempfile.TemporaryDirectory() as d:
        c,f=make(d)
        assert (c.motion_rpm,c.manual_rpm,c.park_rpm)==(5,2,2)
        assert not c.verified
        c.initialize(operator_confirmed=True)
        assert c.verified and c.last_pose==(0,0,0,0,0)
        c.move_joints((5,0,0,0,0),operator_confirmed=True)
        assert ('MOVEJ',(5,0,0,0),5.0) in f.commands
        assert c.verified
    print('PASS 1 — single-action startup, reported 4.6.2 defaults, one continuous MOVEJ')

def test_manual_anytime_and_enable():
    with tempfile.TemporaryDirectory() as d:
        c,f=make(d);c.initialize(operator_confirmed=True)
        c.manual_motion('base','+',operator_confirmed=True)
        assert c.verified and abs(c.last_pose[0]-5)<.1
        c.manual_motion('base','FIND',operator_confirmed=True)
        assert c.verified
        # Manual JOG is allowed outside the working limits; this must NOT
        # turn an otherwise operational controller into a latched STOP fault.
        c.manual_motion('shoulder','-',operator_confirmed=True)
        assert c.verified and not f.stopped and c.last_pose[1]==-5
        c.manual_motion('shoulder','+',operator_confirmed=True)
        assert c.verified and not f.stopped and c.last_pose[1]==0
        c.set_stepper_enabled('elbow',False)
        assert ('DISABLE','elbow') in f.commands
        c.set_stepper_enabled('elbow',True)
        assert ('ENABLE','elbow') in f.commands
        # A disabled unrelated driver cannot block manual base commands.
        c.set_stepper_enabled('wrist',False)
        c.manual_motion('base','+',operator_confirmed=True)
        assert not f.stopped
    print('PASS 2 — jog/find in normal mode and recovery, enabled drivers, manual out-of-limits without STOP')

def test_home_and_sleep_independent():
    with tempfile.TemporaryDirectory() as d:
        c,f=make(d);c.initialize(operator_confirmed=True)
        c.move_joints((8,0,0,0,0),operator_confirmed=True)
        prior=c.status()
        sleep_pose=c.reset_sleep_reference()
        assert f.commands[-1]=='SET SLEEP ALL'
        assert sleep_pose['joint_pulses']['base']==f.pulses[0]
        assert c.verified and c.last_pose[0]==8
        for name in NAMES:
            assert c.status()['joints'][name]['homed']==prior['joints'][name]['homed']
            assert c.status()['joints'][name]['limits']==prior['joints'][name]['limits']
        assert c.capture_sleep() == sleep_pose
        # HOME reset remains independent, with no SLEEP command implied.
        c.set_home_reference(operator_confirmed=True,manual_rezero=True)
        assert c.verified and c.last_pose==(0,0,0,0,0)
        assert 'SET HOME ALL' in f.commands
    print('PASS 3 — Reset SLEEP at current software pose; HOME reference remains intact')

if __name__=='__main__':
    test_startup_move_and_defaults()
    test_manual_anytime_and_enable()
    test_home_and_sleep_independent()
    print('ALL STAGE 10 HOST TESTS PASSED (not physical validation).')
