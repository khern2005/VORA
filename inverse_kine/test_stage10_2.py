"""Stage 10.2 host regression checks using an explicit Pico Motion 4.6.2 mock.
These checks do not demonstrate physical position correctness or real motor safety.
"""
from tempfile import TemporaryDirectory
from vora_controller import RobotController
from vora_stage6 import NAMES, EXPECTED_LIMITS
from test_stage10 import Fake462


class Fake462Faults(Fake462):
    def __init__(self):
        super().__init__()
        self.uncertain=False
        self.wake_saved=False
    def status(self):
        s=super().status()
        s['motion']['reference_uncertain']=self.uncertain
        # Real SET SLEEP clears startup_sleep_confirmed; Fake462 is less detailed.
        s['calibration']['startup_sleep_confirmed']=self.wake_saved
        return s
    def send(self, command):
        self.commands.append(command)
        if command=='RESET_STOP':
            self.stopped=False
            return {'ok': True}
        if command.startswith('RECOVER HOME CONFIRM '):
            if not (self.fault and self.uncertain and self.home):
                raise RuntimeError('RECOVER not available')
            self.fault=None; self.uncertain=False; self.stopped=False
            self.q[:4]=[0.0]*4; self.pulses=[0]*4
            # STOP disabled servos, restored by host after stepper recovery.
            self.pwm=False
            return {'ok':True,'data':{'estimated_duration_s':0}}
        raise AssertionError('Unexpected firmware command: '+command)
    def wrist_servo_us(self, pulse):
        self.commands.append(('WRIST_SERVO US',pulse))
        self.pwm=True
        self.q[4]=(float(pulse)-1500)*9/100
    def gripper_us(self, pulse):
        self.commands.append(('GRIPPER US',pulse))
        self.pwm=True
        self.grip=round(pulse)
    def return_home(self,joint,rpm):
        assert joint=='ALL'
        self.commands.append(('RETURN HOME ALL',rpm))
        assert self.home and not self.fault and not self.stopped
        self.q[:4]=[0.0]*4; self.pulses=[0]*4
        self.q[4]=0.0
    def wake(self,rpm):
        self.commands.append(('WAKE',rpm))
        assert self.wake_saved
        self.q[:4]=[0.0]*4; self.pulses=[0]*4
        self.q[4]=0.0
    def set_sleep(self):
        if self.fault:
            raise RuntimeError('Firmware fault prevents SET SLEEP')
        result=super().set_sleep()
        self.wake_saved=False
        return result


def make():
    # Dedicated temporary output; no USB, CoppeliaSim, or actual device.
    temp=TemporaryDirectory()
    pico=Fake462Faults()
    robot=RobotController(output=temp.name,client_factory=lambda _: (pico, {}),
                          log=lambda _:None,sleep=lambda _:None,
                          reviewer=lambda *args:None)
    robot.connect('TEST')
    return temp,robot,pico


def assert_raises(f, message):
    try: f()
    except Exception as ex:
        assert message.lower() in str(ex).lower(),str(ex)
    else: raise AssertionError('Expected error containing '+message)


def test_one_click_recover_then_sleep():
    temp,c,f=make()
    with temp:
        # Simulate a STOP interrupted in-flight motion. Pico has retained the
        # count estimate, manual HOME and working limits but invalidated reference.
        f.home=True;f.fault='STOP interrupted movement';f.uncertain=True
        f.stopped=True;f.pwm=False
        f.q[:4]=[10,20,0,0];f.pulses=[400,800,0,0]
        assert_raises(c.reset_sleep_reference,'motion fault')
        assert 'SET SLEEP ALL' not in f.commands
        q=c.initialize(operator_confirmed=True)
        assert q==(0,0,0,0,0),q
        assert c.verified and not c.rehome_required
        assert any(v.startswith('RECOVER HOME CONFIRM ') for v in f.commands if isinstance(v,str))
        assert not any(v=='SET HOME ALL' for v in f.commands)
        # Reset SLEEP now succeeds without another HOME command or confirmation.
        before=len(f.commands)
        pose=c.reset_sleep_reference()
        assert pose['set']
        assert f.commands[before:]==['SET SLEEP ALL']
        assert all(c.status()['joints'][name]['homed'] for name in NAMES)
    print('PASS 1 — Initialize recovers preserved HOME, Reset SLEEP succeeds with no re-zero')


def test_fault_missing_reference_stays_manual():
    temp,c,f=make()
    with temp:
        f.home=False;f.fault='lost pulses';f.uncertain=True;f.stopped=True
        assert_raises(lambda:c.initialize(operator_confirmed=True),'Set HOME')
        assert not f.commands
    print('PASS 2 — Unknown reference never silently zeroed or moved')


def test_healthy_saved_sleep_wake_and_idle_stop():
    temp,c,f=make()
    with temp:
        f.home=True;f.pwm=False;f.stopped=True
        f.q[:4]=[0,-19.98,-29.97,0]; f.pulses=[0,-444,-666,0]
        f.q[4]=20
        f.sleep_counts=f.pulses[:]
        f.sleep_servo_us=round(1500+f.q[4]*100/9)
        f.sleep_roll=110
        f.sleep_grip=2000
        # STOP with no motion fault retains valid SLEEP and HOME calibration.
        q=c.initialize(operator_confirmed=True)
        assert q==(0,0,0,0,0),q
        assert f.commands[0]=='RESET_STOP'
        assert any(v==('WRIST_SERVO US',f.sleep_servo_us) for v in f.commands)
        assert any(v==('GRIPPER US',f.sleep_grip) for v in f.commands)
        assert ('RETURN HOME ALL',c.park_rpm) in f.commands
        assert f.commands[-1]=='GRIPPER CLOSE'  # Pico RETURN HOME already centered wrist
        assert c.verified and not c.rehome_required
    print('PASS 3 — STOP-only release, saved SLEEP servo restoration, HOME setpoints')


def test_initialize_repeat_at_home():
    temp,c,f=make()
    with temp:
        f.home=True;f.saved=True;f.q=[0,0,0,0,10]
        f.pulses=[0]*4;f.stopped=True;f.pwm=False
        q=c.initialize(operator_confirmed=True)
        assert q==(0,0,0,0,0)
        assert f.commands==['RESET_STOP','WRIST SERVO HOME','GRIPPER CLOSE']
    print('PASS 4 — Initialize at HOME idempotent; no stepper movement')


def test_sleep_before_home_allowed_when_healthy():
    temp,c,f=make()
    with temp:
        # Firmware explicitly permits SET SLEEP before HOME/LIMIT configuration.
        assert not f.home
        result=c.reset_sleep_reference()
        assert result['set'] and not f.home
        assert f.commands==['SET SLEEP ALL']
    print('PASS 5 — Reset SLEEP has no artificial HOME/limit prerequisite')


if __name__=='__main__':
    test_one_click_recover_then_sleep()
    test_fault_missing_reference_stays_manual()
    test_healthy_saved_sleep_wake_and_idle_stop()
    test_initialize_repeat_at_home()
    test_sleep_before_home_allowed_when_healthy()
    print('ALL STAGE 10.2 MOCK TESTS PASSED (no physical validation)')
