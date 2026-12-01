"""VORA supervised host controller. Single owner of USB; no speech parsing.
All public calls except request_stop must be serialized by the caller.
An open-loop pulse count is not measured physical position.
"""
from dataclasses import dataclass
from pathlib import Path
import copy, math, time, threading, uuid, json
from vora_stage6 import (NAMES, EXPECTED_LIMITS, check_limits, read_software_pose,
                         same_pose, make_plan, path_samples, open_pico, finite_vector)
from vora_forward_kinematics import forward_kinematics
from vora_keepout import check_path
from vora_task_planner import (build_task, generate_collision_review, _servo_plan,
                               _lua_path, _move_duration, _format_angle)
from vora_position_library import parse_joint_order, STEP_NAMES
from vora_task_sequence import make_sequence, export_sequence
from vora_fast_tcp_review import fast_tcp_review

RPM = 0.1
TOL = 0.15
SLEEP_PULSES = dict(zip(NAMES, (0,-444,-666,0)))

@dataclass(frozen=True)
class Preview:
    token: str
    directory: Path
    review: Path
    start: tuple
    goal: tuple
    phases: int
    description: str
    rpm: float = RPM

class RobotController:
    def __init__(self, output='vora_live_plans', client_factory=open_pico, log=print,
                 clock=time.monotonic, sleep=time.sleep, reviewer=fast_tcp_review):
        self.output=Path(output).resolve(); self.factory=client_factory
        self.log=log; self.clock=clock; self.sleep=sleep; self.reviewer=reviewer
        self.client=None; self.verified=False; self.last_pose=None
        self.pending=None; self._cancel=threading.Event(); self._busy=False
        # Firmware Motion 4.6.2 joint_config defaults (joint-output RPM):
        # DEFAULT_MOVE_RPM=5, DEFAULT_OTHER_RPM=2.  No host speed cap.
        self.motion_rpm=5.0; self.manual_rpm=2.0; self.park_rpm=2.0
        self.rehome_required=False; self.last_fault_file=None; self.last_status=None; self.last_move_reply=None
        self._manual_recovery_altered=False

    def request_stop(self):
        """Thread-safe request; serial STOP is issued by the single USB owner."""
        self._cancel.set()

    def _check_cancel(self):
        if self._cancel.is_set(): raise RuntimeError('Operator requested STOP')

    def _require_client(self):
        if self.client is None: raise RuntimeError('Connect to Pico first')

    def connect(self, port):
        if self.client is not None: raise RuntimeError('Disconnect current port first')
        self._cancel.clear(); self.verified=False; self.last_pose=None; self.pending=None; self.rehome_required=False
        self._manual_recovery_altered=False
        self.client, hello=self.factory(port)
        try: state=self.status(); self.rehome_required=bool(state["motion"].get("fault") or state["motion"].get("reference_uncertain") or any(j.get("stopped") for j in state["joints"].values()))
        except Exception:
            self.disconnect(); raise
        # Query firmware-reported defaults; keep packaged 4.6.2 values if
        # capabilities are unavailable on a test client. Do not clamp speeds.
        if hasattr(self.client, 'capabilities'):
            try:
                caps=self.client.capabilities().get('data', {})
                move=caps.get('default_move_rpm')
                other=caps.get('default_other_rpm')
                if move is not None:self.motion_rpm=self._rpm(move)
                if other is not None:
                    self.manual_rpm=self._rpm(other)
                    self.park_rpm=self._rpm(other)
            except Exception as exc:
                self.log('Could not read Pico default RPM; using packaged v4.6.2 values: '+str(exc))
        self.log('Connected to '+str(port)+'; physical reference confirmation required')
        return state

    def disconnect(self):
        if self._busy: raise RuntimeError('Stop and wait for active operation first')
        self.verified=False; self.last_pose=None; self.pending=None
        if self.client is not None:
            try: self.client.close()
            finally: self.client=None

    def status(self):
        self._require_client()
        try:
            s=self.client.status(); self.last_status=copy.deepcopy(s)
            if s["motion"].get("fault") or s["motion"].get("reference_uncertain"):
                self.rehome_required=True; self.verified=False; self.pending=None
            return s
        except Exception:
            self.verified=False; self.pending=None; self.last_pose=None
            raise

    @staticmethod
    def _basic(s):
        if not s.get('hardware_motion_enabled'): raise RuntimeError('Hardware motion disabled')
        if s['motion'].get('fault'): raise RuntimeError('Motion fault: '+str(s['motion']['fault']))
        if s['motion'].get('reference_uncertain'): raise RuntimeError('Pico joint reference uncertain; physical recovery required')
        for n in NAMES:
            j=s['joints'][n]
            if j.get('pulse_backend')!='software' or not j.get('enabled') or j.get('stopped'):
                raise RuntimeError(n+' backend/enable/STOP state invalid')

    @staticmethod
    def _servo_stable(s,name):
        v=s[name]
        return bool(v.get('signal_on') and not v.get('moving_setpoint') and
                    v.get('current_pulse_us') is not None and
                    v.get('current_pulse_us')==v.get('target_pulse_us'))

    def _work_pose(self,s):
        self._basic(s)
        q=read_software_pose(s)
        if not all(self._servo_stable(s,n) for n in ('gripper','wrist_servo')):
            raise RuntimeError('Servo PWM not initialized or still changing')
        return q

    def confirm_reference(self, *, operator_confirmed=False):
        if not operator_confirmed: raise ValueError('Physical reference must be confirmed by operator')
        if self.rehome_required: raise RuntimeError("Recovery required: physically align CAD HOME and Set HOME + limits first")
        self._check_cancel(); s=self.status(); q=self._work_pose(s)
        self.verified=True; self.last_pose=q; self.pending=None
        self.log('Operator-confirmed reference; counts are NOT encoder feedback')
        return q

    def _live(self):
        if not self.verified: raise RuntimeError('Confirm the physical reference first')
        self._check_cancel()
        try:
            q=self._work_pose(self.status())
            if self.last_pose is None or not same_pose(self.last_pose,q,TOL):
                raise RuntimeError('Unexpected pose change; reference invalidated')
            return q
        except Exception:
            self.verified=False; self.pending=None; raise

    def _wait(self, timeout=180):
        end=self.clock()+timeout
        while self.clock()<end:
            self._check_cancel(); s=self.status(); self._basic(s)
            if (not s['motion'].get('active') and
                all(not s['joints'][n].get('moving') and
                    s['joints'][n]['current_pulses']==s['joints'][n]['target_pulses'] for n in NAMES) and
                all(self._servo_stable(s,n) for n in ('gripper','wrist_servo'))):
                return s
            self.sleep(0.5)
        raise TimeoutError('Motion/setpoint completion timed out')

    def _abort(self):
        self.verified=False; self.pending=None; self.last_pose=None; self.rehome_required=True
        snapshot=copy.deepcopy(self.last_status); reason=copy.deepcopy(self.last_move_reply)
        try: self.client.stop(); self.log('Software STOP acknowledged; reference invalidated. PWM off; not a power cutoff.')
        except Exception as e: self.log('STOP NOT CONFIRMED: '+str(e)+'; use independent supported power cutoff if unsafe.')
        try: self._save_diagnostics(snapshot,reason)
        except Exception as e: self.log('Could not save diagnostics: '+str(e))

    def stop(self):
        self._require_client(); self.request_stop(); self._abort()
        self._cancel.clear()

    def _run(self, fn):
        self._require_client(); self._busy=True
        try:
            self._check_cancel(); return fn()
        except (Exception, KeyboardInterrupt):
            self._abort(); raise
        finally:
            self._busy=False; self._cancel.clear()

    @staticmethod
    def _rpm(value):
        value=float(value)
        if not math.isfinite(value) or value <= 0:
            raise ValueError('Joint speed must be a finite positive RPM')
        return value

    def configure_speeds(self, *, motion=None, manual=None, parking=None):
        if self._busy: raise RuntimeError('Wait for current operation')
        values=[self._rpm(v) if v is not None else old for v,old in
                zip((motion,manual,parking),(self.motion_rpm,self.manual_rpm,self.park_rpm))]
        self.motion_rpm,self.manual_rpm,self.park_rpm=values
        # A generated plan retains its frozen speed regardless of later edits.
        return tuple(values)

    def _save_diagnostics(self, state, reply=None):
        out=self.output/'diagnostics'; out.mkdir(parents=True,exist_ok=True)
        p=out/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]+'.json')
        p.write_text(json.dumps({'status':state,'last_move_reply':reply},indent=2,default=str),encoding='utf8')
        self.last_fault_file=p; self.log('Diagnostics saved: '+str(p)); return p

    def save_diagnostics(self):
        return self._save_diagnostics(self.status(),self.last_move_reply)

    def _invalidate(self):
        self.verified=False; self.pending=None; self.last_pose=None

    @staticmethod
    def _idle(s):
        if s['motion'].get('active') or any(j.get('moving') for j in s['joints'].values()):
            raise RuntimeError('Wait until motion is idle or STOP')
        if any(v.get('moving_setpoint') for v in (s['gripper'],s['wrist_servo'])):
            raise RuntimeError('Wait until servo setpoints settle or STOP')

    @staticmethod
    def _manual_ready(s, target=None):
        if not s.get('hardware_motion_enabled'): raise RuntimeError('Hardware motion disabled')
        # A disabled, unrelated stepper must not block manual testing of the
        # selected enabled motor. Multi-axis calibration still requires all axes.
        names=NAMES if target is None else (() if target in ('wrist_servo','gripper') else (target,))
        for n in names:
            j=s['joints'][n]
            if j.get('pulse_backend')!='software' or not j.get('enabled') or j.get('stopped'):
                raise RuntimeError(n+' not ready; enable joint / release STOP first')

    def reset_stop(self, *, operator_confirmed=False):
        """Release STOP only, never clear fault or establish reference."""
        if not operator_confirmed: raise ValueError('Confirm supported arm, clear area and no payload')
        s=self.status(); self._idle(s)
        self._invalidate(); self.rehome_required=True
        self._check_cancel(); self.client.send('RESET_STOP')
        s=self.status()
        if any(j.get('stopped') for j in s['joints'].values()): raise RuntimeError('STOP still active')
        self.log('STOP flags released. Fault may remain latched. Recovery jog/FIND allowed; SET HOME + limits required before autonomous motion.')
        return s

    def _wait_manual(self, existing_fault, timeout=90, target=None):
        """Recovery intentionally tolerates the *existing* fault latch; no new faults."""
        end=self.clock()+timeout
        while self.clock()<end:
            self._check_cancel(); s=self.status(); self._manual_ready(s, target)
            if s['motion'].get('fault') not in (existing_fault,None): raise RuntimeError('New motion fault: '+str(s['motion']['fault']))
            if (not s['motion'].get('active') and all(not j.get('moving') and j['current_pulses']==j['target_pulses'] for j in s['joints'].values()) and
                    all(not s[n].get('moving_setpoint') for n in ('gripper','wrist_servo'))): return s
            self.sleep(.5)
        raise TimeoutError('Manual recovery motion did not finish')

    def manual_motion(self, joint, action, *, operator_confirmed=False):
        if not operator_confirmed: raise ValueError('Confirm supervised manual path; JOG/FIND bypass limits')
        joint=str(joint).lower(); action=str(action).upper()
        if joint not in (*NAMES,'wrist_servo') or action not in ('+','-','FIND') or (joint=='wrist_servo' and action!='FIND'):
            raise ValueError('Choose stepper JOG +/- or FIND (wrist servo FIND only)')
        s=self.status(); self._idle(s); self._manual_ready(s, joint)
        if joint=='wrist_servo' and not self._servo_stable(s,joint): raise RuntimeError('Initialize wrist PWM at known physical position first')
        fault=s['motion'].get('fault'); rpm=self.manual_rpm
        was_referenced=bool(self.verified and not self.rehome_required and not fault and not s['motion'].get('reference_uncertain'))
        before={n:s['joints'][n]['current_pulses'] for n in NAMES}
        self._invalidate()
        def run():
            if action=='FIND': self.last_move_reply=self.client.find(joint,None if joint=='wrist_servo' else rpm)
            else: self.last_move_reply=self.client.jog(joint,action,rpm)
            end=self._wait_manual(fault,target=joint)
            after={n:end['joints'][n]['current_pulses'] for n in NAMES}
            if action=='FIND' and before!=after: raise RuntimeError('FIND did not restore starting step counts')
            if joint=='wrist_servo' and end[joint]['current_pulse_us']!=s[joint]['current_pulse_us']: raise RuntimeError('FIND did not restore wrist setpoint')
            if action!='FIND':
                if any(after[n]!=before[n] for n in NAMES if n!=joint) or (after[joint]-before[joint])*(1 if action=='+' else -1)<=0: raise RuntimeError('Unexpected JOG pulse counts')
            if was_referenced:
                # Normal JOG can keep software-tracked reference while the pose
                # stays inside the working envelope. Manual JOG deliberately
                # bypasses those limits, so exceeding them must NOT trigger an
                # automatic STOP or lock out further manual recovery.
                try:
                    q=read_software_pose(end)
                except ValueError:
                    # Preserve the software pulse reference outside *working*
                    # limits. Moving back into range with supervised JOG is not
                    # a lost-step event and should not force re-homing.
                    q=tuple(float(end['joints'][n]['angle']) for n in NAMES) + (
                        float(end['wrist_servo']['commanded_angle_deg'])-90.0,)
                    self.log('Manual pose outside working limits; normal IK/MOVEJ remains unavailable until the joints return within range.')
                self.verified=True; self.last_pose=q; self.rehome_required=False
            elif action!='FIND':
                self._manual_recovery_altered=True
            self.log('Manual '+action+' '+joint+' complete (software pulse counts only)')
            return end
        return self._run(run)

    def recovery_servo(self, joint, value, *, operator_confirmed=False):
        if not operator_confirmed: raise ValueError('Confirm actual servo position, clear path and safe first PWM pulse')
        if joint not in ('gripper','wrist_servo'): raise ValueError('Unknown servo')
        s=self.status(); self._idle(s); self._manual_ready(s, joint); value=float(value)
        lo,hi=(0,180) if joint=='wrist_servo' else s[joint]['pulse_limits_us']
        if not math.isfinite(value) or not lo<=value<=hi: raise ValueError('Servo value outside allowed range')
        previously_referenced=bool(self.verified and not self.rehome_required and
                                   not s['motion'].get('fault') and not s['motion'].get('reference_uncertain'))
        original_pose=self.last_pose
        self._invalidate(); fault=s['motion'].get('fault')
        def run():
            if joint=='wrist_servo': self.client.wrist_servo_angle(value)
            else: self.client.gripper_us(round(value))
            end=self._wait_manual(fault,timeout=120,target=joint)
            if not self._servo_stable(end,joint): raise RuntimeError('Servo setpoint not settled')
            if previously_referenced and original_pose is not None:
                q=list(original_pose)
                if joint=='wrist_servo': q[4]=float(end[joint]['commanded_angle_deg'])-90
                try: self.last_pose=check_limits(q)
                except ValueError: self._invalidate()
                else: self.verified=True; self.rehome_required=False
            return end
        return self._run(run)

    def set_servo_speed(self, joint, value):
        if joint not in ('gripper','wrist_servo'): raise ValueError('Unknown servo')
        value=float(value)
        if not math.isfinite(value) or value <= 0: raise ValueError('PWM ramp speed must be finite and positive (µs/s)')
        s=self.status(); self._idle(s)
        self.pending=None
        if joint=='wrist_servo': return self.client.wrist_servo_speed(value)
        return self.client.gripper_speed(value)

    def _wait_recovered_steppers(self, timeout):
        """Motion 4.6.2 STOP disables PWM; check steppers *before* servo re-init.

        MOTION STATUS is kept small while the Pico is generating STEP pulses.
        Reported counts remain open-loop estimates; no encoder verification.
        """
        end=self.clock()+timeout
        while self.clock()<end:
            self._check_cancel()
            m=self.client.motion_status()
            if m.get('fault') or m.get('reference_uncertain'):
                self.status()  # preserve full diagnostics
                raise RuntimeError('Recovery motion fault: '+str(m.get('fault') or 'reference uncertain'))
            if not m.get('active'):
                state=self.status()
                if state['motion'].get('fault') or state['motion'].get('reference_uncertain'):
                    raise RuntimeError('Recovery did not clear firmware fault/reference uncertainty')
                for name in NAMES:
                    j=state['joints'][name]
                    if j.get('stopped') or j.get('moving') or j.get('current_pulses')!=0 or j.get('target_pulses')!=0:
                        raise RuntimeError('Recovery did not reach HOME software counts for '+name)
                    if not j.get('homed') or j.get('limits')!=list(EXPECTED_LIMITS[name]):
                        raise RuntimeError('Recovery lost HOME or joint limits for '+name)
                return state
            self.sleep(0.75)
        raise TimeoutError('Recovery HOME movement timed out')

    def set_stepper_enabled(self, joint, enabled):
        """Motion 4.6.2 individual driver-enable control (no GPIO changes).

        Enabling a driver is not proof its position remained stationary while
        disabled. Disabling can release holding torque depending on hardware.
        The firmware itself prevents toggling during an active motion.
        """
        self._require_client()
        name=str(joint).lower()
        if name not in (*NAMES,'all'):
            raise ValueError('Choose base, shoulder, elbow, wrist, or all')
        if self._busy: raise RuntimeError('Wait for active movement')
        s=self.status(); self._idle(s)
        if name in NAMES and bool(s['joints'][name].get('enabled'))==bool(enabled):
            self.log(name.upper()+' already '+('enabled' if enabled else 'disabled'))
            return {'unchanged':True,'joint':name,'enabled':bool(enabled)}
        command='ENABLE' if enabled else 'DISABLE'
        result=(self.client.enable(name) if enabled else self.client.disable(name))
        # Driver power can be removed / repositioned without pulse feedback.
        # Do not carry a physical reference across an enable-state change.
        self._invalidate(); self.rehome_required=True
        self.log(command+' '+name.upper()+'; re-reference before autonomous movement')
        return result

    def set_home_reference(self, *, operator_confirmed=False, manual_rezero=False):
        """Existing API using Motion 4.6.2 preserved-reference recovery.

        When a 4.6.2 uncertain-reference fault retained the HOME calibration,
        operator confirmation means that *actual* joint pose matches the
        Pico's retained angle estimates and the path back to HOME is clear.
        The Pico then moves to HOME via RECOVER HOME CONFIRM without re-zeroing.

        After supervised JOG or when preserved calibration is unavailable,
        retain the old SET HOME ALL flow, which requires physically aligning
        the arm at CAD HOME before calling. `manual_rezero=True` provides the
        original behavior even when the firmware still has saved coordinates.
        Voice integration can keep calling set_home_reference(...) unchanged.
        """
        if not operator_confirmed:
            raise ValueError('Confirm actual joint pose and reference before HOME recovery')
        s=self.status(); self._idle(s)
        uncertain=bool(s['motion'].get('reference_uncertain') and s['motion'].get('fault'))
        preserved=all(s['joints'][n].get('homed') and
                      s['joints'][n].get('limits')==list(EXPECTED_LIMITS[n]) and
                      s['joints'][n].get('enabled') and
                      s['joints'][n].get('pulse_backend')=='software' for n in NAMES)
        use_recovery=uncertain and preserved and not manual_rezero and not self._manual_recovery_altered
        if not use_recovery:
            # Original manual re-zero path: operator has physically aligned CAD HOME.
            # This remains mandatory after JOG or missing preserved references.
            self._manual_ready(s)
        self._invalidate(); self.rehome_required=True

        def run():
            if use_recovery:
                rpm=self.park_rpm  # user-selected speed; firmware enforces its own limits
                self.log('Using Motion 4.6.2 preserved-coordinate recovery at '+str(rpm)+' RPM')
                starts=tuple(float(s['joints'][n]['angle']) for n in NAMES)
                self._check_cancel()
                # Pico automatically releases its STOP flags and retains HOME/LIMIT/SLEEP.
                # Do not send RESET_STOP or SET HOME ALL as a replacement.
                self.last_move_reply=self.client.send('RECOVER HOME CONFIRM {}'.format(rpm))
                nominal=max(abs(x) for x in starts)/(6*rpm)
                data=(self.last_move_reply or {}).get('data',{}) if isinstance(self.last_move_reply,dict) else {}
                estimate=float(data.get('estimated_duration_s',0) or 0)
                self._wait_recovered_steppers(max(120,4*nominal+30,4*estimate+30))
                # STOP disabled servo PWM. Mirror the existing SET HOME ALL
                # behavior explicitly: center wrist and close gripper, then wait.
                # Operator confirmation must include both servo motions being safe.
                self._check_cancel(); self.client.wrist_servo_home()
                self._check_cancel(); self.client.gripper_close()
                q=self._work_pose(self._wait(timeout=120))
                if not same_pose(q,(0,0,0,0,0),TOL):
                    raise RuntimeError('Recovered HOME software pose does not match zero')
                self.log('Recovery HOME software counts reached, wrist centered, gripper closed. Confirm physical HOME before enabling normal control.')
            else:
                self._check_cancel(); self.client.set_home('ALL')
                for n in NAMES:
                    self._check_cancel(); self.client.set_limits(n,*EXPECTED_LIMITS[n])
                q=self._work_pose(self._wait(timeout=120))
                if not same_pose(q,(0,0,0,0,0),TOL):
                    raise RuntimeError('HOME reference not zero')
                self.log('Manual HOME re-zeroed and limits restored. Confirm physical HOME before enabling normal control.')
            self.rehome_required=False; self.last_pose=q
            self._manual_recovery_altered=False
            # The Set HOME action itself is the operator's physical calibration
            # assertion. No duplicate Confirm Reference button or call needed.
            self.verified=True
            self.log('HOME reference accepted from operator re-zero / recovery; software counts only.')
            return q
        return self._run(run)

    def reset_sleep_reference(self):
        """One-action SLEEP teach at the current pose; preserve HOME and limits.

        Stage 10.1: the operator has positioned the supported arm at the desired
        SLEEP pose before calling. The firmware records *software* step counts,
        not a measured physical position. This is independent of SET HOME ALL.
        No reference-confirmation dialog or extra HOME operation is performed.
        """
        self._require_client()
        if self._busy: raise RuntimeError('Wait for current movement to complete')
        self._check_cancel()
        before=self.status()
        self._idle(before)
        # Pico Motion 4.6.2 accepts SET SLEEP without any HOME/LIMIT setup.
        # It *does* reject capture during a latched motion fault. Do not
        # invent an additional HOME prerequisite in the host.
        if before['motion'].get('fault'):
            raise RuntimeError('Pico motion fault is still active. Use Initialize '
                               'to recover retained HOME coordinates, or manually '
                               'Set HOME if recovery is unavailable, before Reset SLEEP.')
        if not before.get('hardware_motion_enabled'):
            raise RuntimeError('Hardware motion disabled')
        # Capture is calibration, not a motor movement. A rejected command must
        # not send STOP or unexpectedly invalidate a healthy HOME reference.
        self.pending=None
        self.client.set_sleep()
        after=self.status()
        sleep_pose=after['sleep']
        if not sleep_pose.get('set'):
            raise RuntimeError('Pico did not retain the new SLEEP pose')
        for name in NAMES:
            previous=before['joints'][name]
            current=after['joints'][name]
            if (current['current_pulses']!=previous['current_pulses'] or
                current.get('homed')!=previous.get('homed') or
                current.get('limits')!=previous.get('limits')):
                self._invalidate()
                raise RuntimeError('Unexpected HOME/count/limit change during SLEEP capture')
            if sleep_pose.get('joint_pulses',{}).get(name)!=current['current_pulses']:
                raise RuntimeError('Recorded SLEEP counts differ from current software counts')
        if sleep_pose.get('wrist_servo_us') is None or sleep_pose.get('gripper_us') is None:
            self.log('SLEEP recorded with missing servo setpoints; parking may be unavailable until both servos are initialized and SLEEP is recorded again.')
        self.log('SLEEP recorded at current software pose. HOME and working limits unchanged; no physical position sensor confirmation.')
        return sleep_pose

    def capture_sleep(self, *, operator_confirmed=None):
        """Voice integration compatibility alias; no second confirmation."""
        return self.reset_sleep_reference()

    def _restore_home_servos(self, state):
        """Restore only servo HOME setpoints that are not already settled.

        This uses the Pico-reported gripper max pulse, not a host-hardcoded
        closed pulse, so the user's tested joint_config calibration is kept.
        """
        wrist=state['wrist_servo']
        if (not self._servo_stable(state,'wrist_servo') or
            wrist.get('commanded_angle_deg') is None or
            abs(float(wrist['commanded_angle_deg'])-90.0)>TOL):
            self._check_cancel()
            self.client.wrist_servo_home()
        grip=state['gripper']
        limit=grip.get('pulse_limits_us')
        if not limit or len(limit)!=2:
            raise RuntimeError('Cannot determine calibrated gripper CLOSED pulse')
        if (not self._servo_stable(state,'gripper') or
            grip.get('current_pulse_us')!=limit[1]):
            self._check_cancel()
            self.client.gripper_close()

    def _sleep_pose(self,s):
        self._basic(s); self._idle(s); sl=s['sleep']
        if not sl.get('set') or set(sl.get('joint_pulses') or {})!=set(NAMES): raise RuntimeError('Firmware SLEEP reference unavailable')
        if any(not s['joints'][n].get('homed') or s['joints'][n]['current_pulses']!=sl['joint_pulses'][n] or s['joints'][n].get('limits')!=list(EXPECTED_LIMITS[n]) for n in NAMES):
            raise RuntimeError('Not at saved SLEEP counts or HOME/limits invalid')
        for name,key in [('wrist_servo','wrist_servo_us'),('gripper','gripper_us')]:
            if not self._servo_stable(s,name) or s[name]['current_pulse_us']!=sl[key]: raise RuntimeError('SLEEP servo setpoints do not match')
        # A manually captured SLEEP may use a non-neutral J5. Compare against
        # the newly saved servo pose, not the original factory 90-degree value.
        saved_roll=sl.get('wrist_servo_angle_deg')
        if saved_roll is not None and abs(s['wrist_servo']['commanded_angle_deg']-float(saved_roll))>TOL:
            raise RuntimeError('SLEEP wrist roll differs from captured servo angle')

    def initialize(self, *, operator_confirmed=False):
        """One-click VORA startup / return to HOME (same public API).

        The Initialize button is the operator's assertion that the *physical*
        configuration agrees with the Pico's current preserved coordinates, or
        (on a virgin Pico boot) with the calibrated supported SLEEP pose.

        4.6.2 recovery is used for an uncertain fault only if HOME/limits and
        the saved joint counts remain available. Never SET HOME ALL at SLEEP:
        that would incorrectly redefine the origin and corrupt calibration.
        """
        if not operator_confirmed:
            raise ValueError('Initialize requires the operator to establish the known physical starting pose')
        self._require_client()
        self._check_cancel()
        s=self.status()
        self._idle(s)
        motion=s['motion']
        if motion.get('fault') or motion.get('reference_uncertain'):
            preserved=bool(motion.get('fault') and motion.get('reference_uncertain') and
                not self._manual_recovery_altered and
                all(s['joints'][n].get('homed') and
                    s['joints'][n].get('limits')==list(EXPECTED_LIMITS[n]) and
                    s['joints'][n].get('enabled') and
                    s['joints'][n].get('pulse_backend')=='software'
                    for n in NAMES))
            if not preserved:
                raise RuntimeError('Initialize cannot recover the current Pico fault without '
                                   'trusted retained HOME coordinates. Place the arm at physical '
                                   'HOME and use Set HOME in Manual / Recovery first.')
            # Existing public recovery function invokes RECOVER HOME CONFIRM,
            # restores the HOME servo setpoints, and marks READY after settling.
            # One Initialize click is the operator's authorization; no duplicate
            # GUI confirmation and no new Pico command or interface is needed.
            self.log('Initialize: using retained-coordinate HOME recovery')
            return self.set_home_reference(operator_confirmed=True)

        # STOP without a latched motion fault can leave valid pulse counts and
        # calibration intact while disabling stepper outputs and servo PWM.
        # The explicit Initialize click releases that STOP before resuming.
        if any(s['joints'][n].get('stopped') for n in NAMES):
            if any(not s['joints'][n].get('enabled') for n in NAMES):
                raise RuntimeError('A stepper driver is disabled; enable all four '
                                   'drivers before initializing')
            self.client.send('RESET_STOP')
            s=self.status()
            if any(s['joints'][n].get('stopped') for n in NAMES):
                raise RuntimeError('Pico STOP remains active after RESET_STOP')

        self._basic(s)
        cal=s['calibration']; sl=s['sleep']
        saved=bool(sl.get('set'))
        wake=bool(cal.get('startup_sleep_confirmed'))
        at_home=bool(all(s['joints'][n].get('homed') and
                         s['joints'][n].get('limits')==list(EXPECTED_LIMITS[n]) and
                         s['joints'][n].get('current_pulses')==0 and
                         s['joints'][n].get('target_pulses')==0
                         for n in NAMES))
        at_saved_sleep=bool(saved and
            set(sl.get('joint_pulses') or {})==set(NAMES) and
            all(s['joints'][n].get('homed') and
                s['joints'][n].get('limits')==list(EXPECTED_LIMITS[n]) and
                s['joints'][n].get('current_pulses')==sl['joint_pulses'][n] and
                s['joints'][n].get('target_pulses')==sl['joint_pulses'][n]
                for n in NAMES))

        # Allow a repeated Initialize click at an already-referenced HOME. If
        # STOP switched servo PWM off, restore the known HOME setpoints first.
        if at_home:
            self._invalidate()
            def ready_home():
                self._restore_home_servos(s)
                q=self._work_pose(self._wait(timeout=120))
                if not same_pose(q,(0,0,0,0,0),TOL):
                    raise RuntimeError('Initialize: HOME counts do not match zero')
                self.rehome_required=False; self._manual_recovery_altered=False
                self.verified=True; self.last_pose=q
                self.log('Initialize: HOME ready at software zero; no physical encoders')
                return q
            return self._run(ready_home)

        if saved:
            if not at_saved_sleep:
                raise RuntimeError('Initialize expects the Pico at its saved SLEEP '
                                   'counts or already at HOME. For another known '
                                   'configuration use Return HOME, or physically '
                                   'align HOME and use Set HOME if counts were lost.')
            # If STOP turned servo PWM off, restore the saved SLEEP setpoints.
            # This never overwrites HOME or SLEEP calibration.
            if not all(self._servo_stable(s,n) for n in ('gripper','wrist_servo')):
                if sl.get('wrist_servo_us') is None or sl.get('gripper_us') is None:
                    raise RuntimeError('SLEEP servo setpoints unavailable; cannot '
                                       'restart servo PWM from saved SLEEP')
                self.client.wrist_servo_us(sl['wrist_servo_us'])
                self.client.gripper_us(sl['gripper_us'])
                s=self._wait(timeout=120)
            self._sleep_pose(s)
        else:
            # Virgin Pico at calibrated physical SLEEP. Never treat raw pulse
            # zero after reboot as the physical HOME coordinate.
            if (cal.get('sleep_relative_to_home_pulses')!=SLEEP_PULSES or
                cal.get('working_limits_deg')!={n:list(EXPECTED_LIMITS[n]) for n in NAMES}):
                raise RuntimeError('Firmware startup calibration differs from model')
            if any(j.get('homed') or j.get('completed_steps_since_boot') or
                   j.get('current_pulses')!=0 or j.get('target_pulses')!=0
                   for j in s['joints'].values()):
                raise RuntimeError('No SLEEP pose saved and not at virgin startup. '
                                   'Physically align HOME and use Set HOME first.')

        self._invalidate()
        rpm=self.park_rpm
        def run():
            self.log('Initialize: moving from known SLEEP to HOME at {} RPM'.format(rpm))
            self._check_cancel()
            if saved and wake:
                self.last_move_reply=self.client.wake(rpm)
            elif saved:
                self.last_move_reply=self.client.return_home('ALL',rpm)
            else:
                self.last_move_reply=self.client.confirm_startup(rpm)
            # The saved SLEEP pose can use a non-neutral wrist angle. Complete
            # the stepper HOME motion first, then restore HOME servo setpoints.
            home_state=self._wait_recovered_steppers(timeout=1800)
            self._restore_home_servos(home_state)
            q=self._work_pose(self._wait(timeout=120))
            if not same_pose(q,(0,0,0,0,0),TOL):
                raise RuntimeError('Initialize: unexpected HOME software endpoint')
            self.rehome_required=False; self._manual_recovery_altered=False
            self.last_pose=q; self.verified=True
            self.log('Initialize: HOME reached and controller READY (software counts only)')
            return q
        return self._run(run)

    def park(self, *, operator_confirmed=False):
        if not operator_confirmed: raise ValueError('Confirm empty gripper, clear tested parking path and support')
        q=self._live(); s=self.status()
        if not same_pose(q,(0,0,0,0,0),TOL): raise RuntimeError('First move to HOME using reviewed plan')
        sl=s['sleep']
        if not sl.get('set') or set(sl.get('joint_pulses') or {})!=set(NAMES): raise RuntimeError('Firmware SLEEP reference unavailable; reboot in calibrated SLEEP or recover HOME using the supported firmware procedure')
        # Motion 4.6.2 RETURN SLEEP also commands both saved servo targets.
        # They need not match the HOME servo values prior to the parking move.
        if sl.get('wrist_servo_us') is None or sl.get('gripper_us') is None:
            raise RuntimeError('SLEEP servo setpoints missing; initialize both servos and Reset SLEEP again')
        self._invalidate(); rpm=self.park_rpm
        def run():
            self._check_cancel(); self.last_move_reply=self.client.return_sleep(rpm)
            self._sleep_pose(self._wait(timeout=1800)); self.log('SLEEP counts reached; verify physical supported rest')
        return self._run(run)

    def _prepare(self,steps,start,goal,description,tasks=None):
        self._check_cancel(); token=uuid.uuid4().hex; out=self.output/token
        out.mkdir(parents=True,exist_ok=False)
        if tasks: export_sequence(tasks,out)
        # Retain samples for review/export, not for physical command segmentation.
        review=out/'live_review.lua'
        code=generate_collision_review({'steps':steps})
        review.write_text(code,encoding='utf8')
        p=Preview(token,out,review,tuple(start),tuple(goal),len(steps),description,self.motion_rpm)
        self.pending=(p,copy.deepcopy(steps))
        self.log(f'Prepared {description}; {len(steps)} phases at {p.rpm:g} RPM')
        return p

    def _joint_steps(self,start,goal):
        start=check_limits(start); goal=check_limits(goal); out=[]
        step_goal=(*goal[:4],start[4]); samples=path_samples(start,step_goal); check_path(samples)
        if not same_pose(start,step_goal,1e-7):
            out.append({'type':'move','name':'joint_move','plan':{'current_joints_deg':list(start),'goal_joints_deg':list(step_goal),'waypoints':samples}})
        if abs(step_goal[4]-goal[4])>1e-7: out.append(_servo_plan(step_goal,goal[4],'wrist_rotation'))
        if not out: raise ValueError('Already at requested pose')
        return out

    def plan_joints(self,angles):
        self.pending=None; start=self._live(); goal=check_limits(angles)
        return self._prepare(self._joint_steps(start,goal),start,goal,'Joint target')

    def plan_xyz(self,xyz):
        self.pending=None; start=self._live(); p=make_plan(xyz,start,self.motion_rpm)
        return self._prepare([{'type':'move','name':'xyz','plan':p}],start,p['goal_joints_deg'],'XYZ target')

    def plan_transfers(self,library,rows):
        """Plan transfers and one final return to joint HOME, all preflighted.

        The HOME leg is included in the *same* approved plan and exported
        animation. For a queue we return HOME once after the last transfer.
        Any failed/STOPped transfer aborts; no unreviewed recovery motion follows.
        """
        self.pending=None
        start=self._live()
        tasks=make_sequence(library,rows,start,self.motion_rpm)
        end=tuple(tasks[-1]['final_joints_deg'])
        home=(0.0,0.0,0.0,0.0,0.0)
        if not same_pose(end,home,1e-8):
            return_steps=self._joint_steps(end,home)
            for step in return_steps:
                if step['type']=='move':
                    step['name']='return_HOME_after_transfer'
                    step['plan']['max_rpm']=self.motion_rpm
                    step['command']='MOVEJ '+' '.join(_format_angle(v) for v in home[:4])+' '+_format_angle(self.motion_rpm)
                    step['simulation_duration_s']=_move_duration(step['plan'])
                elif step['type']=='wrist_servo':
                    step['name']='center_wrist_after_transfer'
            tasks[-1]['steps'].extend(return_steps)
        tasks[-1]['final_joints_deg']=list(home)
        steps=[step for task in tasks for step in task['steps']]
        return self._prepare(steps,start,home,f'{len(tasks)} transfer(s) + return HOME',tasks)

    def plan_transfer(self,library,pickup_id,destination_id, pickup_roll=None, placement_roll=None):
        return self.plan_transfers(library,[dict(pickup_id=pickup_id,destination_id=destination_id,pickup_roll=pickup_roll,placement_roll=placement_roll)])

    def plan_location(self, library, location_id):
        """Plan an individual saved station: exact J1..J5 or TCP/IK.

        Contact order optionally executes stepper groups sequentially; fast
        TCP-box preflight runs and each subphase is one continuous MOVEJ.
        """
        self.pending=None
        if location_id not in library['locations']:
            raise ValueError('Unknown saved location: '+str(location_id))
        rec=library['locations'][location_id]
        start=self._live();cur=start;steps=[]
        roll=float(rec['wrist_roll_deg'])
        if abs(cur[4]-roll)>1e-7:
            orient=_servo_plan(cur,roll,'orient_for_'+location_id)
            steps.append(orient)
            cur=tuple(orient['plan']['goal_joints_deg'])
        if rec.get('pose_mode','tcp')=='joints':
            goal=check_limits(rec['joint_angles_deg'],'saved joint target')
            if abs(goal[4]-roll)>0.001:
                raise ValueError('Saved joint roll does not match station wrist roll')
        else:
            goal=tuple(make_plan(rec['tcp_xyz_mm'],cur,self.motion_rpm)['goal_joints_deg'])
        groups=parse_joint_order(rec.get('contact_order','')) or [list(STEP_NAMES)]
        for k,group in enumerate(groups,1):
            q=list(cur)
            for name in group: q[STEP_NAMES.index(name)]=goal[STEP_NAMES.index(name)]
            q=tuple(q)
            if same_pose(q,cur,1e-8): continue
            wp=path_samples(cur,q);check_path(wp)
            steps.append({'type':'move',
                          'name':'saved_location_'+location_id+'_seq'+str(k),
                          'plan':{'current_joints_deg':list(cur),'goal_joints_deg':list(q),
                                  'waypoints':wp,'target_xyz_mm':list(forward_kinematics(q))}})
            cur=q
        if not steps: raise ValueError('Already at saved location')
        return self._prepare(steps,start,cur,'Saved location '+location_id)

    def move_location(self, library, location_id, *, operator_confirmed=False):
        """Voice-facing convenience method; existing methods unchanged."""
        return self.execute(self.plan_location(library,location_id),
                            operator_confirmed=operator_confirmed)

    def _validate_grip(self,pulse):
        s=self.status(); lo,hi=s['gripper']['pulse_limits_us']; pulse=float(pulse)
        if not math.isfinite(pulse) or not lo<=pulse<=hi: raise ValueError('Gripper pulse outside firmware limits')
        return pulse

    def _gripper(self,pulse):
        pulse=self._validate_grip(pulse)
        state=self.status()['gripper']; rate=float(state.get('speed_us_per_s',1) or 1)
        nominal=abs(pulse-state['current_pulse_us'])/rate
        self._check_cancel(); self.client.gripper_us(int(round(pulse)))
        s=self._wait(timeout=max(60,4*nominal+30))
        if abs(s['gripper']['current_pulse_us']-pulse)>1: raise RuntimeError('Gripper PWM target mismatch')
        self.sleep(0.5); self._check_cancel()
        self._verify_endpoint(s,self.last_pose)

    def gripper(self,pulse,*,operator_confirmed=False):
        if not operator_confirmed: raise ValueError('Confirm fingers clear and safe pulse for object')
        self._live(); pulse=self._validate_grip(pulse); self.pending=None
        return self._run(lambda:self._gripper(pulse))

    def _verify_endpoint(self,s,goal):
        actual=self._work_pose(s)
        if not same_pose(actual,goal,TOL): raise RuntimeError(f'Unexpected endpoint {actual}; intended {goal}')
        self.last_pose=actual
        return actual

    def _move_timeout(self, start, goal, rpm):
        # Generous timeout based on requested distance/rate, not a speed cap.
        nominal=max(abs(a-b) for a,b in zip(start[:4],goal[:4]))/(6*rpm)
        data=(self.last_move_reply or {}).get('data',{}) if isinstance(self.last_move_reply,dict) else {}
        estimate=float(data.get('estimated_duration_s',0) or 0)
        return max(120,4*nominal+30,4*estimate+30)

    def _wait_move(self, timeout):
        # Smaller motion-only responses while pulse generation is active.
        end=self.clock()+timeout
        while self.clock()<end:
            self._check_cancel()
            m=self.client.motion_status()
            if m.get('fault'):
                self.status()  # retain full watchdog diagnostics
                raise RuntimeError('Motion fault: '+str(m['fault']))
            if not m.get('active'):
                return self._wait(timeout=10)
            self.sleep(0.75)
        raise TimeoutError('MOVEJ completion timed out')

    def execute(self,preview,*,operator_confirmed=False):
        """Fast sampled TCP-box preflight; one firmware MOVEJ per motion phase.
        Operator authorization is session-level, not proof of physical clearance.
        """
        if not operator_confirmed: raise ValueError('Enable supervised operation first')
        if self.pending is None or preview!=self.pending[0]: raise RuntimeError('Plan is no longer current')
        steps=self.pending[1]
        start=self._live()
        if not same_pose(start,preview.start,TOL): raise RuntimeError('Live pose differs from planned start; replan')
        status=self.status()
        for n in NAMES:
            bound=status['joints'][n].get('rpm_limit')
            if bound is not None and preview.rpm>float(bound):
                raise ValueError(f'Pico reports maximum {bound} RPM for {n}; requested {preview.rpm:g}. No host speed clamp applied.')
        for st in steps:
            if st['type']=='gripper': self._validate_grip(st['target_pulse_us'])
            elif st['type'] in ('move','wrist_servo'):
                p=st['plan'];check_path(p['waypoints']);check_limits(p['goal_joints_deg'])
            else: raise RuntimeError('Unknown phase')
        # A simulator/planning rejection does not STOP an idle, referenced robot.
        self.pending=None
        self.reviewer(steps,preview,status,self._cancel,self.log)
        self._check_cancel()
        if not same_pose(self._live(),preview.start,TOL):raise RuntimeError('Pose changed during preflight; replan')
        def run():
            for i,step in enumerate(steps,1):
                self._check_cancel(); self.log(f'Phase {i}/{len(steps)}: {step["name"]}')
                now=self._live()
                if step['type']=='gripper':
                    self._gripper(step['target_pulse_us']); continue
                p=step['plan']; goal=check_limits(p['goal_joints_deg'])
                if not same_pose(now,p['current_joints_deg'],TOL): raise RuntimeError('Phase start mismatch')
                if step['type']=='move':
                    if abs(goal[4]-now[4])>TOL:raise RuntimeError('Unexpected wrist roll during MOVEJ')
                    self.last_move_reply=self.client.movej(*(round(v,4) for v in goal[:4]),max_rpm=preview.rpm)
                    self.log(f'MOVEJ {tuple(round(v,4) for v in goal[:4])} at {preview.rpm:g} RPM (one continuous phase)')
                    self._verify_endpoint(self._wait_move(self._move_timeout(now,goal,preview.rpm)),goal)
                elif step['type']=='wrist_servo':
                    if not same_pose(goal[:4],now[:4],TOL):raise RuntimeError('Unexpected stepper motion during roll')
                    state=self.status()['wrist_servo'];rate=float(state.get('speed_us_per_s',1) or 1)
                    self.client.wrist_servo_angle(round(goal[4]+90,4))
                    self._verify_endpoint(self._wait(timeout=max(120,4*abs(goal[4]-now[4])*2000/180/rate+30)),goal)
            self._verify_endpoint(self.status(),preview.goal)
            self.log('Task software setpoints complete. Physical arrival/grasp NOT sensor verified.')
            return self.last_pose
        return self._run(run)

    def move_joints(self,angles,*,operator_confirmed=False):
        return self.execute(self.plan_joints(angles),operator_confirmed=operator_confirmed)

    def move_xyz(self,xyz,*,operator_confirmed=False):
        return self.execute(self.plan_xyz(xyz),operator_confirmed=operator_confirmed)

    def transfer(self,library,pickup_id,destination_id,*,pickup_roll=None,placement_roll=None,operator_confirmed=False):
        return self.execute(self.plan_transfer(library,pickup_id,destination_id,pickup_roll,placement_roll),operator_confirmed=operator_confirmed)

    def transfer_queue(self,library,rows,*,operator_confirmed=False):
        return self.execute(self.plan_transfers(library,rows),operator_confirmed=operator_confirmed)
