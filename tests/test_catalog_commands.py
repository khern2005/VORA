import sys
import unittest
from pathlib import Path

SRC=Path(__file__).resolve().parents[1]/'inverse_kine'
sys.path.insert(0,str(SRC))
from vora_catalog_intents import parse,EXAMPLES,grammar_phrases
from vora_voice_catalog_live import CatalogSession,purge
import queue

class FakeRobot:
    def __init__(self):
        self.calls=[];self.motion_rpm=.1;self.manual_rpm=.1;self.park_rpm=.1
        self.verified=True;self.rehome_required=False;self.last_pose=(0,0,0,0,0);self.last_status=self.status()
    def _call(self,name,*a,**k):self.calls.append((name,a,k))
    def status(self):
        return {'motion':{'fault':None,'active':False},
                'joints':{j:{'angle':0,'homed':True,'enabled':True,'stopped':False,'pulse_backend':'software'} for j in ('base','shoulder','elbow','wrist')},
                'gripper':{'open_pulse_us':800}}
    def configure_speeds(self,**kw):
        for k,v in kw.items():setattr(self,{'motion':'motion_rpm','manual':'manual_rpm','parking':'park_rpm'}[k],v)
        self._call('configure_speeds',**kw)
    def move_joints(self,*a,**k):self._call('move_joints',*a,**k)
    def move_xyz(self,*a,**k):self._call('move_xyz',*a,**k)
    def gripper(self,*a,**k):self._call('gripper',*a,**k)
    def transfer(self,*a,**k):self._call('transfer',*a,**k)
    def transfer_queue(self,*a,**k):self._call('transfer_queue',*a,**k)
    def set_servo_speed(self,*a,**k):self._call('set_servo_speed',*a,**k)
    def park(self,*a,**k):self._call('park',*a,**k);self.verified=False
    def initialize(self,*a,**k):self._call('initialize',*a,**k)
    def confirm_reference(self,*a,**k):self._call('confirm_reference',*a,**k);self.verified=True
    def reset_stop(self,*a,**k):self._call('reset_stop',*a,**k);self.rehome_required=True;self.verified=False
    def manual_motion(self,*a,**k):self._call('manual_motion',*a,**k)
    def set_home_reference(self,*a,**k):self._call('set_home_reference',*a,**k);self.rehome_required=False
    def capture_sleep(self,*a,**k):self._call('capture_sleep',*a,**k)
    def recovery_servo(self,*a,**k):self._call('recovery_servo',*a,**k)
    def request_stop(self):self._call('request_stop')
    def stop(self):self._call('stop');self.rehome_required=True;self.verified=False

LIB={'locations':{'position1':{'tcp_xyz_mm':[100,50,300]},'position2':{'tcp_xyz_mm':[200,70,300]},'table':{'tcp_xyz_mm':[120,20,250]},'tray':{'tcp_xyz_mm':[240,20,250]}}}

class ParserTests(unittest.TestCase):
    def test_all_examples(self):
        for kind,phrase in EXAMPLES.items():
            with self.subTest(phrase=phrase):self.assertEqual(parse(phrase)['type'],kind)
    def test_negation(self):
        self.assertIsNone(parse("don't open gripper"))
    def test_prefix(self):
        self.assertEqual(parse('Hey VORA, go to sleep')['type'],'sleep')
    def test_numbers(self):
        self.assertEqual(parse('set manual speed to point five rpm')['rpm'],.5)
        self.assertEqual(parse('move the shoulder to forty degrees')['angle'],40)
    def test_grammar_examples(self):
        self.assertTrue(set(EXAMPLES.values())<=set(grammar_phrases()))

class ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.r=FakeRobot();self.msg=[]
        self.cfg={'validated_gripper_close_us':1900,'validated_gripper_pulses_us':[1800],
                  'objects':{'bottle':{'pickup_id':'position1','destination_id':'position2'}}}
        self.s=CatalogSession(self.r,self.cfg,lambda:LIB,self.msg.append)
    def calls(self):return [a[0] for a in self.r.calls]
    def test_joint_and_servo(self):
        for text in ('move base left five degrees','move the shoulder to forty degrees',
                     'rotate wrist servo to ninety degrees','open gripper','close gripper',
                     'set gripper to 1800 microseconds'):
            self.s._execute(parse(text))
        self.assertEqual(self.calls().count('move_joints'),3)
        self.assertEqual(self.calls().count('gripper'),3)
    def test_uncalibrated_pwm_rejected(self):
        with self.assertRaisesRegex(RuntimeError,'not physically validated'):
            self.s._execute(parse('set gripper to 2000 microseconds'))
    def test_xyz_and_station(self):
        self.s._execute(parse('move to x 200 y 100 z 450'))
        self.s._execute(parse('go to position one'))
        self.assertEqual(self.calls().count('move_xyz'),2)
    def test_transfers_and_object_mapping(self):
        self.s._execute(parse('transfer from position one to position two'))
        self.s._execute(parse('bring me the bottle'))
        self.s._execute(parse('transfer from position one to position two then transfer from position two to position one'))
        self.assertEqual(self.calls().count('transfer'),2)
        self.assertEqual(self.calls().count('transfer_queue'),1)
    def test_no_invented_object_location(self):
        with self.assertRaisesRegex(ValueError,'no explicitly maintained location'):
            self.s._execute(parse('bring me the phone'))
    def test_speed_profiles(self):
        self.s._execute(parse('set all speeds to two rpm'))
        self.assertEqual((self.r.motion_rpm,self.r.manual_rpm,self.r.park_rpm),(2,2,2))
        self.s._execute(parse('set parking speed to three rpm'))
        self.assertEqual(self.r.park_rpm,3)
    def test_sleep_wake_confirmation_flow(self):
        self.s.startup_complete(self.r.status())
        self.s.state='READY'
        self.assertTrue(self.s.hear('go to sleep'))
        self.assertEqual(self.s.pending_confirmation['type'],'sleep')
        self.s._execute(self.s.pending_confirmation)
        self.assertEqual(self.s.state,'SLEEP')
        self.assertTrue(self.s.hear('wake up'))
        self.assertEqual(self.s.pending_confirmation['type'],'wake')
        self.s._execute(self.s.pending_confirmation)
        self.assertEqual(self.s.state,'VERIFY_HOME')
        self.s._execute({'type':'confirm_home'})
        self.assertEqual(self.s.state,'READY')
    def test_recovery_requires_explicit_clearance(self):
        self.s.state='FAULT';self.r.verified=False
        self.assertTrue(self.s.hear('start recovery'))
        self.assertEqual(self.s.pending_confirmation,{'type':'reset_stop'})
        self.s._execute({'type':'reset_stop'})
        self.assertEqual(self.s.state,'RECOVERY')
        self.assertTrue(self.s.hear('set this as home'))
        self.assertEqual(self.s.pending_confirmation['type'],'set_home')
        self.s._execute({'type':'set_home'})
        self.assertEqual(self.s.state,'VERIFY_HOME')
        self.s._execute({'type':'confirm_home'})
        self.assertEqual(self.s.state,'READY')
    def test_stop_stays_listening(self):
        self.assertTrue(self.s.hear('stop'))
        self.assertEqual(self.s.state,'STOPPED')
        self.assertIn('request_stop',self.calls())
        self.assertTrue(self.s.hear('what is your status'))
    def test_cancel_queue(self):
        self.s.actions.put({'type':'home'})
        self.s.actions.put({'type':'home'})
        self.assertTrue(self.s.hear('cancel remaining tasks'))
        self.assertEqual(self.s.actions.qsize(),0)
    def test_unknown_action_rejection(self):
        self.assertFalse(self.s.hear('move the imaginary joint'))

if __name__=='__main__':unittest.main()

class AdditionalCatalogTests(unittest.TestCase):
    def test_nonexistent_location_rejected(self):
        r=FakeRobot();s=CatalogSession(r,{},lambda:LIB,lambda m:None)
        with self.assertRaisesRegex(ValueError,'not saved'):
            s._execute(parse('go to position three'))
    def test_object_queue(self):
        r=FakeRobot()
        cfg={'objects':{'bottle':{'pickup_id':'position1','destination_id':'position2'},
                        'phone':{'pickup_id':'position2','destination_id':'position1'}}}
        s=CatalogSession(r,cfg,lambda:LIB,lambda m:None)
        a=parse('move the bottle then move the phone')
        self.assertEqual(a['type'],'object_queue')
        s._execute(a)
        self.assertIn('transfer_queue',[x[0] for x in r.calls])
    def test_confirmations_not_guessed(self):
        r=FakeRobot();s=CatalogSession(r,{},lambda:LIB,lambda m:None)
        self.assertFalse(s.hear('park path clear'))
        self.assertFalse(s.hear('pose verified'))
        self.assertFalse(s.hear('physical cad home verified'))
    def test_confirmations_cancelled_by_other_command(self):
        r=FakeRobot();s=CatalogSession(r,{},lambda:LIB,lambda m:None)
        self.assertTrue(s.hear('go to sleep'))
        self.assertTrue(s.hear('set movement speed to two rpm'))
        self.assertIsNone(s.pending_confirmation)
        self.assertFalse(s.hear('park path clear'))
    def test_recovery_servo_flow(self):
        r=FakeRobot();s=CatalogSession(r,{'validated_gripper_pulses_us':[1800]},lambda:LIB,lambda m:None)
        s.state='RECOVERY'
        self.assertTrue(s.hear('set gripper to 1800 microseconds'))
        self.assertEqual(s.pending_confirmation['type'],'recovery_servo')
        s._execute(s.pending_confirmation)
        self.assertIn('recovery_servo',[x[0] for x in r.calls])
