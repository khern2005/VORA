# VORA_ONE_COMMAND_RECOVERY_V1
"""VORA single-controller Stage 9 voice interface.

One worker owns ALL Pico serial operations. Microphone thread parses speech and
may only call RobotController.request_stop(), the one thread-safe controller API.

Software STOP cancels active work, keeps the mic alive, and requires supervised
recovery only when hardware STOP or the physical reference was invalidated.
Never replays interrupted movement. Actual position is NOT encoder-measured.
This file has mock-only validation, not physical hardware certification.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import time
import shutil
import tempfile
from pathlib import Path
import queue
import sys
import threading
import traceback

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for folder in (HERE, ROOT / 'src'):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

from vora_catalog_intents_fixed import parse, EXAMPLES, grammar_phrases
from vora_wake_aliases import route_wake

DEFAULTS = {
    'pico_port': '/dev/ttyACM0',
    'motion_rpm': 5.0,
    'manual_rpm': 5.0,
    'park_rpm': 5.0,
    'validated_gripper_close_us': 2500,
    'validated_gripper_pulses_us': [],
    'objects': {},
    'default_delivery_station': None,
    'wake_window_seconds': 8.0,
}
STEPS = ('base', 'shoulder', 'elbow', 'wrist')
# VORA_SLEEP_BEFORE_WAKE_AUTO_SOFTWARE_HOME_V1
CONFIRMATIONS = frozenset(('sleep_verified', 'home_verified'))
WAKE_SLEEP_CONFIRMATION_TIMEOUT_S = 120.0


def load_config(path: Path) -> dict:
    result = dict(DEFAULTS)
    if path.is_file():
        value = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(value, dict):
            raise ValueError('Catalog config must be a JSON object')
        result.update(value)
    return result


def drain(q: queue.Queue) -> int:
    """Remove waiting commands only; a currently executing one is not in q."""
    count = 0
    while True:
        try:
            q.get_nowait()
            count += 1
        except queue.Empty:
            return count


# VORA_SAVED_SLEEP_STATE_FIX_V1


def _software_at_saved_sleep(status):
    """Does current Pico STATUS exactly match its existing runtime SLEEP record?

    This is software-only evidence; the operator must STILL physically verify
    the SLEEP pose and clearance before issuing SLEEP VERIFIED (motion).
    No sensor/encoder measurements are inferred here.
    """
    if not isinstance(status, dict) or not status.get('hardware_motion_enabled'):
        return False
    motion = status.get('motion') or {}
    if motion.get('fault') or motion.get('active') or motion.get('fault_details'):
        return False
    sleep = status.get('sleep') or {}
    saved = sleep.get('joint_pulses')
    if not sleep.get('set') or not isinstance(saved, dict) or set(saved) != set(STEPS):
        return False
    joints = status.get('joints') or {}
    if set(STEPS) - set(joints):
        return False
    for name in STEPS:
        j = joints[name]
        if (not j.get('homed') or not j.get('enabled') or j.get('stopped')
                or j.get('moving') or j.get('pulse_backend') != 'software'):
            return False
        if j.get('current_pulses') != saved[name] or j.get('target_pulses') != saved[name]:
            return False
        limits = j.get('limits')
        if not isinstance(limits, (list, tuple)) or len(limits) != 2 or None in limits:
            return False
    for name, key in (('wrist_servo', 'wrist_servo_us'), ('gripper', 'gripper_us')):
        servo = status.get(name) or {}
        pulse = sleep.get(key)
        if (pulse is None or not servo.get('signal_on') or servo.get('moving_setpoint')
                or servo.get('current_pulse_us') != pulse
                or servo.get('target_pulse_us') != pulse):
            return False
    # Stage 9's SLEEP reference requires a neutral fifth-joint wrist roll.
    angle = (status.get('wrist_servo') or {}).get('commanded_angle_deg')
    try:
        if angle is None or abs(float(angle) - 90.0) > 0.15:
            return False
    except (TypeError, ValueError):
        return False
    return True


class VoiceSession:
    """Strictly single-serial-owner, non-replaying voice gateway.

    The worker creates, connects, calls, and disconnects RobotController.
    The microphone calls request_stop() only while a worker action is active.
    """

    def __init__(self, robot_factory, config=None, library_loader=None, log=print):
        self.robot_factory = robot_factory
        self.config = dict(DEFAULTS)
        self.config.update(config or {})
        self.library_loader = library_loader
        self.log = log
        self.robot = None
        self.actions = queue.Queue(maxsize=32)
        self.lock = threading.RLock()
        self.started = threading.Event()
        self.worker = None
        self.start_error = None
        self.shutdown_requested = False
        self.generation = 0
        self.active = None
        self.stop_in_progress = False
        self.state = 'DISCONNECTED'
        self.pending_confirmation = None
        self.last_status = None
        self.last_error = None
        self.awake_until = 0.0  # stand-alone 'HEY ROBOT' arms only ONE next utterance

    def say(self, msg):
        self.log('VORA: ' + str(msg))

    def snapshot(self):
        with self.lock:
            s = self.last_status or {}
            motion = s.get('motion', {})
            angles = {n: s.get('joints', {}).get(n, {}).get('angle') for n in STEPS}
            rpm = None if self.robot is None else (
                self.robot.motion_rpm, self.robot.manual_rpm, self.robot.park_rpm)
            return (f'state={self.state}; active={self.active}; queued={self.actions.qsize()}; '
                    f'software joint angles={angles}; speeds motion/manual/park={rpm}; '
                    f'Pico fault={motion.get("fault")}; last error={self.last_error}; '
                    'software angles are not physical measurements')

    def begin(self):
        self.worker = threading.Thread(target=self._run, name='VORA-only-serial-owner', daemon=False)
        self.worker.start()
        self.started.wait()
        if self.start_error is not None:
            self.worker.join()
            raise RuntimeError('Stage 9 connection failed') from self.start_error

    def _connect(self):
        self.robot = self.robot_factory()
        s = self.robot.connect(os.getenv('VORA_PICO_PORT', self.config['pico_port']))
        speeds = self.robot.configure_speeds(
            motion=self.config['motion_rpm'], manual=self.config['manual_rpm'],
            parking=self.config['park_rpm'])
        self.last_status = s
        fault = s.get('motion', {}).get('fault')
        stopped = any(s.get('joints', {}).get(n, {}).get('stopped') for n in STEPS)
        if fault or stopped or self.robot.rehome_required:
            self.state = 'STOPPED' if stopped and not fault else 'FAULT'
            self.say('Hardware STOP or fault detected. Say START RECOVERY; do not send normal motion.')
        elif _software_at_saved_sleep(s):
            self.state = 'SLEEP'
            self.say('Pico SOFTWARE pose matches the saved SLEEP record. '
                     'Physically verify the supported SLEEP pose, servos, empty gripper and '
                     'clear path. First say HEY ROBOT SLEEP VERIFIED, then HEY ROBOT WAKE UP. No movement yet.')
        elif not all(s['joints'][n].get('homed') for n in STEPS):
            self.state = 'SLEEP_UNCONFIRMED'
            self.say('STARTUP / SLEEP_UNCONFIRMED: physically check calibrated SLEEP, both servos, '
                     'arm support, empty gripper and clear wake path. First say HEY ROBOT SLEEP VERIFIED, '
                     'then HEY ROBOT WAKE UP. Software HOME is checked automatically after arrival; '
                     'no HOME VERIFIED voice phrase is requested.')
        else:
            self.state = 'UNREFERENCED'
            self.say('If the reported software pose truly matches the physical calibrated arm, '
                     'say RESUME REFERENCE. If the reference is uncertain, START RECOVERY instead.')
        self.say(f'Connected; requested Stage 9 motion/manual/parking speeds: {speeds} RPM.')

    def _refresh(self):
        # Only the worker calls this, never the audio thread.
        s = self.robot.status()
        self.last_status = s
        fault = s.get('motion', {}).get('fault')
        stopped = any(s.get('joints', {}).get(n, {}).get('stopped') for n in STEPS)
        # Observe new faults even when they occur between commands. No automatic
        # reset or resume; recovery needs an explicit physical confirmation.
        if fault and self.state not in ('STOPPING', 'RECOVERY'):
            self.state = 'FAULT'
            self.pending_confirmation = None
        elif stopped and self.state not in ('STOPPING', 'RECOVERY', 'FAULT'):
            self.state = 'STOPPED'
            self.pending_confirmation = None
        return s

    def _is_hw_stopped(self):
        s = self.last_status or {}
        return any(s.get('joints', {}).get(n, {}).get('stopped') for n in STEPS)

    def _execute(self, a):
        r = self.robot
        t = a['type']
        if t == 'status':
            self._refresh()
            self.say(self.snapshot())
            return
        if t == 'sleep_status':
            sl = (self._refresh().get('sleep') or {})
            valid = bool(sl.get('set')) and set(sl.get('joint_pulses') or {}) == set(STEPS)
            self.say('SLEEP calibrated in current Pico session: ' + str(valid) +
                     '. Firmware stores taught pose in RAM, so reboot may erase it. '
                     'Teaching requires physically verified supported SLEEP, valid HOME/limits and stable servos.')
            return
        if t == 'speed_all':
            self.say('Speeds set to ' + str(r.configure_speeds(
                motion=a['rpm'], manual=a['rpm'], parking=a['rpm'])) + ' RPM')
            return
        if t == 'speed':
            r.configure_speeds(**{a['scope']: a['rpm']})
            self.say(f"{a['scope']} speed set to {a['rpm']} RPM")
            return
        if t == 'servo_speed':
            r.set_servo_speed(a['servo'], a['rate'])
            return
        if t == 'reset_stop':
            s = self._refresh()
            if self._is_hw_stopped():
                s = r.reset_stop(operator_confirmed=True)  # exactly once, after real clearance
                self.last_status = s
                if self._is_hw_stopped():
                    raise RuntimeError('Pico still reports STOP; inspect hardware')
            # STOP released does NOT restore HOME or a valid reference.
            r.verified = False  # do not infer position from step counts
            r.rehome_required = True
            self.state = 'RECOVERY'
            self.say('RECOVERY active. JOG/FIND commands run directly with native Stage 9 limits and faults. '
                     'Before FINISH RECOVERY, physically align the ORIGINAL calibrated CAD HOME.')
            return
        if t == 'manual':
            if self.state != 'RECOVERY':
                raise RuntimeError('JOG/FIND requires supervised RECOVERY state')
            if a['joint'] == 'wrist_servo' and a['action'] != 'FIND':
                raise ValueError('Stage 9 supports wrist-servo FIND only; use servo recovery for angular changes')
            self.say(f"Recovery {a['joint']} {a['action']} submitted; manual_motion() owns execution")
            # Stage 9 manual_motion accepts exactly joint and +, -, FIND.
            # Faults are not auto-cleared and no motion is retried.
            r.manual_motion(a['joint'], a['action'], operator_confirmed=True)
            self.state = 'RECOVERY'
            self.say(f"Recovery {a['action']} {a['joint']} finished in software; inspect actual position")
            return
        if t == 'recovery_servo':
            if a['servo'] == 'gripper':
                self._require_validated_gripper(a['value'])
            r.recovery_servo(a['servo'], a['value'], operator_confirmed=True)
            self.say('Recovery servo setpoint completed; inspect physical position')
            return
        if t in ('set_home', 'finish_recovery'):
            if self.state != 'RECOVERY':
                raise RuntimeError('FINISH RECOVERY is only available inside RECOVERY')
            # The user issuing this one deliberate command confirms that the arm has
            # been physically aligned to its ORIGINAL calibrated CAD HOME. Open-loop
            # step counts cannot independently prove alignment. Stage 9 checks apply.
            r.set_home_reference(operator_confirmed=True)
            # If confirmation fails, never mark READY or assume position trusted.
            self.state = 'RECOVERY'
            r.confirm_reference(operator_confirmed=True)
            self.state = 'READY'
            self.say('Recovery completed. Reference confirmed by Stage 9; READY.')
            return
        if t == 'confirm_reference':
            r.confirm_reference(operator_confirmed=True)
            self.state = 'READY'
            self.say('Reference confirmed. READY for commands.')
            return
        if t == 'wake':
            # Sleep was physically attested before this wake command. No further
            # voice confirmation follows, but this check is software-only:
            # open-loop counts CANNOT prove the physical arm actually reached HOME.
            r.initialize(operator_confirmed=True)
            self.state = 'CHECKING_SOFTWARE_HOME'
            s = r.status()
            self.last_status = s
            if s.get('motion', {}).get('fault') or s.get('motion', {}).get('reference_uncertain') or s.get('motion', {}).get('active'):
                raise RuntimeError('Wake did not reach fault-free, idle SOFTWARE HOME')
            for name in STEPS:
                j = s['joints'][name]
                if (not j.get('homed') or j.get('stopped') or j.get('moving')
                        or abs(float(j['angle'])) > 0.15
                        or j.get('current_pulses') != j.get('target_pulses')):
                    raise RuntimeError('Wake HOME software check failed for '+name)
            wrist = s['wrist_servo']
            if (not wrist.get('signal_on') or wrist.get('moving_setpoint')
                    or abs(float(wrist['commanded_angle_deg']) - 90.0) > 0.15
                    or wrist.get('current_pulse_us') != wrist.get('target_pulse_us')):
                raise RuntimeError('Wake HOME wrist servo software check failed')
            grip = s['gripper']
            if (not grip.get('signal_on') or grip.get('moving_setpoint')
                    or grip.get('current_pulse_us') != grip.get('target_pulse_us')):
                raise RuntimeError('Wake gripper PWM not stable')
            # Stage 9's own additional reference checks must pass before READY.
            # operator_confirmed reflects the prior explicit SLEEP VERIFIED,
            # NOT an independent measurement of physical HOME.
            r.confirm_reference(operator_confirmed=True)
            if not r.verified or r.rehome_required:
                raise RuntimeError('Stage 9 did not accept reference after wake')
            self.state = 'READY'
            self.say('Software HOME checks passed; READY. No HOME VERIFIED phrase needed. '
                     'Open-loop motion is NOT physical HOME verification; inspect the arm before further motion.')
            return
        if t == 'capture_sleep':
            r.capture_sleep(operator_confirmed=True)
            self.state = 'UNREFERENCED'
            self.say('SLEEP captured in Pico RAM; reference must be verified again.')
            return
        if t == 'sleep':
            sleep = self._refresh().get('sleep') or {}
            if not sleep.get('set'):
                # Do not move to HOME first if SLEEP is unexpectedly absent.
                # Stage 9 may restore it ONLY from verified CAD HOME.
                if (r.last_pose is None or not r.verified or r.rehome_required
                        or any(abs(v) > 0.15 for v in r.last_pose)):
                    raise RuntimeError(
                        'SLEEP runtime record missing; restore at physically verified CAD HOME. '
                        'Issue a separately reviewed GO HOME plan first; then PARK.')
                self.say('SLEEP record absent; Stage 9 will validate and reload calibrated SLEEP at HOME.')
            if r.last_pose is None or not r.verified:
                raise RuntimeError('No confirmed physical reference for parking')
            if any(abs(v) > 0.15 for v in r.last_pose):
                r.move_joints([0, 0, 0, 0, 0], operator_confirmed=True)
            r.park(operator_confirmed=True)
            self.state = 'SLEEP'
            self.say('SLEEP software setpoint reached; verify physical support')
            return

        # Ordinary motion: Stage 9 remains responsible for limits and preflight.
        if self.state != 'READY' or not r.verified or r.rehome_required:
            raise RuntimeError('Normal motion blocked: physical reference/recovery incomplete')
        if t == 'relative':
            q = list(r.last_pose)
            q[a['joint_index']] += a['delta']
            r.move_joints(q, operator_confirmed=True)
        elif t == 'joint_absolute':
            q = list(r.last_pose)
            q[{'base': 0, 'shoulder': 1, 'elbow': 2, 'wrist': 3}[a['joint']]] = a['angle']
            r.move_joints(q, operator_confirmed=True)
        elif t == 'wrist_center':
            q = list(r.last_pose)
            q[4] = 0  # relative HOME, physical 90 degrees
            r.move_joints(q, operator_confirmed=True)
        elif t == 'wrist_servo':
            q = list(r.last_pose)
            q[4] = a['angle'] - 90
            r.move_joints(q, operator_confirmed=True)
        elif t == 'gripper_open':
            s = self._refresh()
            pulse = s['gripper'].get('open_pulse_us')
            if pulse is None:
                raise RuntimeError('Firmware has no gripper open pulse')
            r.gripper(int(pulse), operator_confirmed=True)
        elif t == 'gripper_close':
            val = self.config.get('validated_gripper_close_us')
            self._require_validated_gripper(val)
            r.gripper(int(val), operator_confirmed=True)
        elif t == 'gripper_pwm':
            self._require_validated_gripper(a['pulse'])
            r.gripper(int(a['pulse']), operator_confirmed=True)
        elif t == 'home':
            r.move_joints([0, 0, 0, 0, 0], operator_confirmed=True)
        elif t == 'xyz':
            r.move_xyz(a['xyz'], operator_confirmed=True)
        elif t == 'station':
            lib = self._get_library()
            station_id = a['id']
            if station_id not in lib['locations']:
                raise ValueError('Unknown saved station ' + station_id)
            r.move_xyz(lib['locations'][station_id]['tcp_xyz_mm'], operator_confirmed=True)
        elif t in ('transfer', 'transfer_queue', 'object_request', 'object_queue'):
            rows = self._transfer_rows(a)
            lib = self._get_library()
            for pickup, drop in rows:
                if pickup not in lib['locations'] or drop not in lib['locations'] or pickup == drop:
                    raise ValueError(f'Invalid pickup/destination: {pickup} -> {drop}')
            if len(rows) == 1:
                r.transfer(lib, rows[0][0], rows[0][1], operator_confirmed=True)
            else:
                r.transfer_queue(lib, [{'pickup_id': p, 'destination_id': d} for p, d in rows],
                                 operator_confirmed=True)
        else:
            raise ValueError('Unsupported command: ' + t)
        self.say(f'{t} finished according to software; physical arrival is NOT encoder verified')

    def _require_validated_gripper(self, pulse):
        allowed = set(self.config.get('validated_gripper_pulses_us') or [])
        if self.config.get('validated_gripper_close_us') is not None:
            allowed.add(self.config['validated_gripper_close_us'])
        if pulse is None or pulse not in allowed:
            raise RuntimeError('Gripper CLOSE pulse missing or not physically validated. Configure validated_gripper_close_us in vora_catalog_config.json ONLY after mechanically checking the safe close position. No pulse sent.')

    def _get_library(self):
        if self.library_loader is None:
            from vora_position_library import load_library
            return load_library()
        return self.library_loader()

    def _transfer_rows(self, a):
        t = a['type']
        if t == 'transfer':
            return [(a['pickup_id'], a['destination_id'])]
        if t == 'transfer_queue':
            return list(a['rows'])
        names = [a['object']] if t == 'object_request' else a['objects']
        out = []
        for name in names:
            obj = (self.config.get('objects') or {}).get(name.strip().replace(' ', '_'))
            if not isinstance(obj, dict) or not obj.get('pickup_id'):
                raise ValueError('No saved object pickup location for ' + name)
            dest = obj.get('destination_id') or self.config.get('default_delivery_station')
            if not dest:
                raise ValueError('No saved delivery station for ' + name)
            out.append((obj['pickup_id'], dest))
        return out

    def _finalize_stop_on_worker(self):
        """A single latched STOP transition; never STOP repeatedly in a loop."""
        r = self.robot
        if not r.rehome_required:
            # STOP during planning/configuration may have set _cancel but not
            # entered _run(), so owner must explicitly acknowledge STOP once.
            r.stop()
        state = self._refresh()
        self.state = 'FAULT' if state.get('motion', {}).get('fault') else 'STOPPED'
        self.pending_confirmation = None
        self.say('Software STOP handled. Listening continues; START RECOVERY when safe.')

    def _run(self):
        try:
            self._connect()
        except Exception as exc:
            self.start_error = exc
            self.started.set()
            self.say('Could not connect/configure Stage 9: ' + repr(exc))
            if self.robot and self.robot.client is not None and not self.robot._busy:
                self.robot.disconnect()
            return
        self.started.set()
        try:
            while True:
                action = self.actions.get()
                if action is None:
                    break
                with self.lock:
                    if action.get('_generation') != self.generation:
                        continue  # cancel queued old command, never replay
                    self.active = action['type']
                try:
                    self._execute(action)
                    self._refresh()
                except Exception as exc:
                    self.last_error = f'{type(exc).__name__}: {exc}'
                    self.say('REJECTED/FAILED: ' + self.last_error)
                    try:
                        self._refresh()
                    except Exception as status_err:
                        self.say('Could not refresh Pico status: ' + repr(status_err))
                    if self.robot.rehome_required:
                        self.state = 'FAULT' if (self.last_status or {}).get('motion', {}).get('fault') else 'STOPPED'
                        drain(self.actions)
                    elif action['type'] in ('wake', 'confirm_reference'):
                        # An unsuccessful reference validation is not READY.
                        self.state = 'UNREFERENCED'
                    elif not self.robot.verified and self.state not in ('SLEEP', 'RECOVERY'):
                        self.state = 'UNREFERENCED'
                finally:
                    with self.lock:
                        self.active = None
                        needs_stop = self.stop_in_progress
                    if needs_stop:
                        try:
                            self._finalize_stop_on_worker()
                        except Exception as exc:
                            self.last_error = f'STOP acknowledgement failed: {exc}'
                            self.say(self.last_error + '; use independent power cutoff if unsafe')
                            self.state = 'FAULT'
                        finally:
                            with self.lock:
                                self.stop_in_progress = False
        finally:
            if self.robot and self.robot.client is not None:
                if getattr(self.robot, '_busy', False):
                    self.say('Controller still busy; cannot disconnect safely')
                else:
                    self.robot.disconnect()
                    self.say('Pico disconnected; no idle STOP was issued')

    def _enqueue(self, action):
        with self.lock:
            if self.shutdown_requested:
                return False
            item = dict(action)
            item['_generation'] = self.generation
            try:
                self.actions.put_nowait(item)
            except queue.Full:
                self.say('Queue full; request rejected')
                return False
            self.say('Queued ' + item['type'] + '; NOT yet completed')
            return True

    def request_stop(self):
        """High-priority cooperative cancellation, NOT an emergency power cutoff."""
        with self.lock:
            self.generation += 1
            count = drain(self.actions)
            active = self.active is not None
            self.pending_confirmation = None
            if active and not self.stop_in_progress:
                self.stop_in_progress = True
                self.state = 'STOPPING'
                self.robot.request_stop()  # sole documented thread-safe cross-thread call
                self.say('STOP requested for active task; '+str(count)+' queued commands removed')
            elif self.stop_in_progress:
                self.say('STOP already being processed; no duplicate STOP sent')
            else:
                self.say('Idle STOP: cleared '+str(count)+' queued tasks. Listening remains on; no Pico STOP latch created.')
            return True

    def handle(self, phrase):
        # No recognized command (INCLUDING STOP) is passed to the controller
        # unless it follows an actual 'HEY ROBOT' recognition. Standalone wake
        # arms one utterance for a short window, never continuous open listening.
        # Shared with the microphone-only test: one real monotonic wake window.
        # Unknown transcriptions do NOT consume the window, but cannot extend it.
        now = time.monotonic()
        with self.lock:
            previous_deadline = self.awake_until
        decision = route_wake(phrase, previous_deadline, parse,
                              window_seconds=float(self.config.get('wake_window_seconds', 8.0)),
                              now=now)
        with self.lock:
            self.awake_until = decision['awake_until']
        status = decision['status']
        if status == 'armed':
            self.say('HEY ROBOT heard. Listening for ONE valid command for ' +
                     f"{decision['remaining']:.1f} seconds")
            return True
        if status == 'weak_only':
            self.say('Ambiguous wake phrase ' + str(decision['alias']) +
                     '; say HEY ROBOT with the full command')
            return False
        if status == 'expired':
            self.say('Wake window expired; say HEY ROBOT again')
            return False
        if status == 'ignored':
            self.say('Ignored without HEY ROBOT (no command executed)')
            return False
        if status == 'unknown':
            self.say('Not understood: ' + repr(decision['payload']) +
                     (f"; {decision['remaining']:.1f}s left to retry" if decision['remaining'] else
                      '; say HEY ROBOT with a complete command'))
            return False
        a = decision['action']
        # For accepted commands route to the unchanged Stage 9 dispatcher.
        kind = a['type']
        if kind == 'quit':
            self.say('Ending voice session')
            return 'quit'
        if kind == 'stop':
            return self.request_stop()
        if kind == 'cancel_queue':
            with self.lock:
                self.generation += 1
                n = drain(self.actions)
            self.say(f'Canceled {n} waiting commands; active task unchanged')
            return True
        if kind == 'status':
            self.say(self.snapshot())  # cache, no extra serial from microphone
            return True
        if kind == 'sleep_status':
            sl = (self.last_status or {}).get('sleep') or {}
            ready = bool(sl.get('set')) and set(sl.get('joint_pulses') or {}) == set(STEPS)
            self.say(f'SLEEP taught for this Pico session: {ready}. '
                     'This firmware stores taught SLEEP in RAM, not across power cycles. '
                     'Calibration needs a genuinely verified supported physical pose.')
            return True
        with self.lock:
            state = self.state
            pending = self.pending_confirmation
            if state == 'STOPPING':
                self.say('STOP still completing. Wait; listening is active.')
                return False
            # Do not queue a state transition whose physical-clearance statement
            # could become stale while another motion is still executing.
            transition = kind in CONFIRMATIONS or kind in {
                'begin_reference', 'wake', 'recovery_start', 'manual',
                'set_home', 'capture_sleep', 'sleep',
            }
            if transition and (self.active is not None or not self.actions.empty()):
                self.say('Wait until the active command finishes before confirming a physical state.')
                return False

            # Operator explicitly attests SLEEP BEFORE requesting WAKE.
            if kind == 'sleep_verified':
                if state not in ('SLEEP', 'SLEEP_UNCONFIRMED'):
                    self.say('SLEEP VERIFIED only applies when starting at SLEEP; state=' + state)
                    return False
                self.pending_confirmation = {'_for': 'wake', 'confirmed_at': now}
                self.say('SLEEP physically confirmed by operator. Say HEY ROBOT WAKE UP within two minutes. '
                         'Check the path again if anything moves or changes.')
                return True
            if kind == 'home_verified':
                self.say('HOME VERIFIED is no longer required after wake. '
                         'The controller checks SOFTWARE HOME automatically; this is not encoder feedback.')
                return True

            # Any other spoken request cancels stale unanswered prompts.
            self.pending_confirmation = None
            if kind == 'begin_reference':
                if state != 'UNREFERENCED':
                    self.say('RESUME REFERENCE requires UNREFERENCED state, not ' + state)
                    return False
                # RESUME REFERENCE itself is the operator's acknowledgement that
                # physical pose and software reference agree; no second phrase.
                return self._enqueue({'type': 'confirm_reference'})
            if kind == 'wake':
                if state not in ('SLEEP', 'SLEEP_UNCONFIRMED'):
                    if state == 'UNREFERENCED':
                        self.say('WAKE not authorized: current Pico software state does NOT '
                                 'match a saved, ready SLEEP record. If the arm is physically '
                                 'at calibrated CAD HOME, say HEY ROBOT VERIFY REFERENCE, '
                                 'then HEY ROBOT POSE VERIFIED after checking every joint. '
                                 'If physically at SLEEP instead, inspect Pico SLEEP STATUS '
                                 'and reference; do not force startup or reset counts.')
                        return False
                    self.say('Wake requires a physically calibrated SLEEP position; current state=' + state)
                    return False
                if (pending is None or pending.get('_for') != 'wake'
                        or now - pending.get('confirmed_at', -float('inf')) > WAKE_SLEEP_CONFIRMATION_TIMEOUT_S):
                    self.say('First say HEY ROBOT SLEEP VERIFIED after physically checking SLEEP '
                             'and the entire wake path. Then say HEY ROBOT WAKE UP.')
                    return False
                return self._enqueue({'type': 'wake'})
            if kind == 'recovery_start':
                if state == 'RECOVERY':
                    self.say('Already in RECOVERY. JOG/FIND needs no further voice confirmations.')
                    return True
                if state not in ('STOPPED', 'FAULT', 'UNREFERENCED'):
                    self.say('Recovery unavailable in ' + state)
                    return False
                # Saying START RECOVERY is a single explicit authorization to
                # enter supervised manual recovery. Inspect the actual arm,
                # fault and path BEFORE saying it. Native Stage9 checks remain.
                self.say('START RECOVERY acknowledged. Area must be physically clear and cutoff accessible.')
                return self._enqueue({'type': 'reset_stop'})
            if kind == 'manual':
                if state != 'RECOVERY':
                    self.say('JOG/FIND requires RECOVERY. Say START RECOVERY first.')
                    return False
                # No per-jog confirmation. One action at a time, with native
                # Stage9 manual_motion and hardware fault handling unchanged.
                return self._enqueue(a)
            if kind in ('set_home', 'finish_recovery'):
                if state != 'RECOVERY':
                    self.say('FINISH RECOVERY requires RECOVERY mode')
                    return False
                self.say('FINISH RECOVERY means you have physically matched all joints/servos '
                         'to the ORIGINAL CAD HOME. Stage 9 will re-reference and validate.')
                return self._enqueue({'type': 'finish_recovery'})
            if kind == 'capture_sleep':
                if state != 'READY':
                    self.say('Teaching SLEEP requires READY')
                    return False
                self.say('SAVE THIS AS SLEEP means the robot is already in the supported '
                         'physical SLEEP pose. Stage 9 will enforce calibration checks.')
                return self._enqueue(a)
            if state == 'RECOVERY' and kind in ('gripper_pwm', 'wrist_servo'):
                servo = 'gripper' if kind == 'gripper_pwm' else 'wrist_servo'
                value = a['pulse'] if servo == 'gripper' else a['angle']
                # No redundant servo-clear command during supervised recovery.
                return self._enqueue({'type': 'recovery_servo', 'servo': servo, 'value': value})
            if kind == 'sleep':
                if state != 'READY':
                    self.say('Parking requires READY and physical reference')
                    return False
                self.say('GO TO SLEEP accepted; your request asserts that the HOME/SLEEP path '
                         'is clear, arm supported, and gripper empty. Native Stage 9 checks apply.')
                return self._enqueue(a)
            if state != 'READY':
                # Speed adjustment is safe to configure before recovery (motor idle)
                if kind not in ('speed', 'speed_all', 'servo_speed'):
                    self.say('Not READY (' + state + '). Use STATUS, WAKE or START RECOVERY.')
                    return False
            return self._enqueue(a)

    def close(self):
        with self.lock:
            self.shutdown_requested = True
            # Invalidate work even if the worker popped it just before shutdown.
            self.generation += 1
            if self.active is not None:
                self.request_stop()
            drain(self.actions)
            # Sentinel cannot block because old queued work was drained.
            self.actions.put_nowait(None)
        if self.worker:
            self.worker.join()


def check_commands():
    errors = [(name, phrase, parse(phrase)) for name, phrase in EXAMPLES.items()
              if not parse(phrase) or parse(phrase)['type'] != name]
    for name, phrase, parsed in errors:
        print('FAIL', name, phrase, parsed)
    print(f'Command catalog: {len(EXAMPLES) - len(errors)}/{len(EXAMPLES)} recognized')
    for text, goal in [
        ('move to x one thousand two hundred y two hundred z two thousand', [1200,200,2000]),
        ('move to x negative one thousand y zero z one thousand nine hundred ninety nine', [-1000,0,1999]),
        ('move to x 1200 y -200 z 450', [1200,-200,450]),
    ]:
        got = parse(text)
        if not got or got.get('xyz') != goal:
            print('FAIL number parsing:', text, got, 'expected',goal)
            errors.append((text, got))
    return not errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check-commands', action='store_true', help='No Pico or microphone needed')
    ap.add_argument('--list-commands', action='store_true')
    ap.add_argument('--show-config', action='store_true', help='Show gripper/speed configuration; no Pico access')
    ap.add_argument('--set-validated-close-us', type=int, metavar='PULSE',
                    help='Store a previously physically validated gripper close PWM pulse')
    ap.add_argument('--confirm-physical-validation', action='store_true',
                    help='Required when setting the validated CLOSE pulse; no motion is sent')
    args = ap.parse_args()
    cfg_path = HERE / 'vora_catalog_config.json'
    if args.set_validated_close_us is not None:
        if not args.confirm_physical_validation:
            ap.error('You must have physically validated the gripper CLOSE pulse and pass --confirm-physical-validation')
        value = args.set_validated_close_us
        if not 800 <= value <= 2500:
            ap.error('Pulse outside the expected 800..2500 us firmware configuration; verify with Pico status')
        cfg = load_config(cfg_path)
        cfg['validated_gripper_close_us'] = value
        old = cfg_path.read_text(encoding='utf8') if cfg_path.exists() else None
        if old is not None:
            backup = cfg_path.with_suffix('.json.night_backup')
            if not backup.exists():
                backup.write_text(old, encoding='utf8')
        tmp = cfg_path.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(cfg, indent=2, sort_keys=True)+'\n', encoding='utf8')
        os.replace(tmp, cfg_path)
        print(f'Configured previously validated CLOSE pulse {value} us in {cfg_path}; no motors moved.')
        return 0
    if args.show_config:
        cfg = load_config(cfg_path)
        print(json.dumps({k:v for k,v in cfg.items() if k in
            ('validated_gripper_close_us', 'validated_gripper_pulses_us', 'motion_rpm', 'manual_rpm','park_rpm','wake_window_seconds')},
            indent=2))
        return 0
    if args.check_commands:
        return 0 if check_commands() else 1
    if args.list_commands:
        for name, phrase in EXAMPLES.items():
            print(f'{name:22s} {phrase}')
        return 0

    from vora_controller import RobotController
    import speech_recognition as speech
    # Use catalog grammar for Vosk guided mode without modifying teammate's code.
    if hasattr(speech, 'command_grammar'):
        grammar_original = speech.command_grammar
        # Guided mode recognizes the wake phrase plus common prefixed utterances.
        # Use VORA_VOSK_MODE=open for arbitrary XYZ numbers up to 2000.
        speech.command_grammar = lambda: sorted({'hey robot', '[unk]'} | {'hey robot ' + p for p in set(grammar_original()) | set(grammar_phrases()) if p not in ('[unk]', '') and not p.lower().startswith(('HEY ROBOT', 'hey vara', 'HEY ROBOT ', 'HEY ROBOT ', 'hey robot '))})
    cfg = load_config(HERE / 'vora_catalog_config.json')
    session = VoiceSession(RobotController, cfg)
    try:
        session.begin()  # connects with no motion; initial state awaits voice confirmation
        print('HEY ROBOT gate ACTIVE. Say HEY ROBOT <command>, or HEY ROBOT then one command within 8 seconds.')
        print('Plain commands (including STOP) are ignored; keep independent hardware cutoff ready.')
        print('Use VORA_VOSK_MODE=open for arbitrary high XYZ coordinates; guided grammar is phrase-limited.')
        print('STATUS, START RECOVERY, VERIFY REFERENCE, WAKE UP, STOP LISTENING.')
        model = speech.load_model('models/vosk-model-small-en-us-0.15')
        for heard in speech.listen_live(model, device=None):
            print('Heard:', heard)
            if session.handle(heard) == 'quit':
                break
    except KeyboardInterrupt:
        print('Interrupted')
    except Exception:
        traceback.print_exc()
        raise
    finally:
        session.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
