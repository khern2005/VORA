"""Conservative text-level VORA wake gate. NO hardware imports.

One standalone 'HEY ROBOT' or 'hey vara' opens a short timed window.
Weak homophones are allowed ONLY with a COMPLETE, recognized command in the
SAME utterance. Unknown follow-up speech never executes a task or extends the
monotonic deadline. Joint movements require an explicitly spoken angle.
"""
from __future__ import annotations

import re
import time
from typing import Callable

# 'vara' is a close transcription of the uncommon name VORA. It can arm.
# 'war or', 'bora', 'we're', etc. are weaker and require a complete same-sentence command.
_WAKE = re.compile('^hey\\s+(robot)(?=$|[\\s,.:!?])', re.I)
_BASE = re.compile(r'\bmove\s+(the\s+)?(?:based|best)(?=\s+(?:left|right|to)\b)', re.I)
_GRIPPER = re.compile(r'\b(open|opening|close)\s+(the\s+)?(gripper|gruber|gerber|grouper|creeper)\b', re.I)
# Only correct 'position to' in terminal position-number slots, not prepositions.
_POSITION_TWO = re.compile(r'\bposition\s+(?:to|too)(?=\s+then\b|\s*$)', re.I)


def normalize_payload(payload: str) -> str:
    p = re.sub(r'\s+', ' ', str(payload).strip().lower())
    p = _BASE.sub(lambda m: 'move ' + (m.group(1) or '') + 'base', p)
    p = _GRIPPER.sub(lambda m: ('open' if m.group(1) == 'opening' else m.group(1)) +
                     ' ' + (m.group(2) or '') + 'gripper', p)
    p = _POSITION_TWO.sub('position two', p)
    # VORA_SPEECH_TUNE_SLEEP_CONFIRM_V1
    if p in ('sleeve verified', 'sleep verify', 'sleep is verified'):
        p = 'sleep verified'
    return p


def detect_wake(utterance: str):
    heard = re.sub(r'\s+', ' ', str(utterance).strip().lower())
    m = _WAKE.match(heard)
    if not m:
        return None
    alias = m.group(1)
    payload = normalize_payload(heard[m.end():].strip(' ,.:!?'))
    return {
        'alias': 'hey ' + alias,
        'strength': 'strong' if alias in ('robot',) else 'weak',
        'payload': payload,
        'standalone': not bool(payload),
    }


def parse_complete_command(payload: str, parse_command: Callable):
    """Reject missing motor magnitudes even if the legacy parser defaults to 5°.

    The gate must not invent an actuator movement the operator did not speak.
    The catalog parser is preserved; this guard covers both mic and live routes.
    """
    action = parse_command(payload)
    if not isinstance(action, dict):
        return None
    if action.get('type') == 'relative' and not re.search(r'\bdegrees?\b', payload):
        return None
    return action


def route_wake(utterance: str, awake_until: float, parse_command: Callable,
               *, window_seconds: float = 8.0, now: float | None = None) -> dict:
    """Resolve a transcription without hardware. Monotonic times in seconds.

    Return status: armed, accepted, ignored, expired, weak_only, unknown.
    The caller must persist returned awake_until. Only 'accepted' carries an
    action; neither this function nor its microphone tester executes it.
    """
    if now is None:
        now = time.monotonic()
    window = max(0.1, float(window_seconds))
    until = float(awake_until or 0.0)
    expired = until > 0.0 and now >= until
    if expired:
        until = 0.0
    armed = until > 0.0 and now < until
    wake = detect_wake(utterance)

    if wake is not None:
        if wake['standalone']:
            if wake['strength'] == 'strong':
                until = now + window
                return dict(status='armed', awake_until=until, remaining=window,
                            alias=wake['alias'], payload='', action=None)
            # A weak homophone cannot arm or extend a listening window.
            return dict(status='weak_only', awake_until=until,
                        remaining=max(0.0, until - now), alias=wake['alias'],
                        payload='', action=None)
        payload = wake['payload']
        action = parse_complete_command(payload, parse_command)
        if action is None:
            return dict(status='unknown', awake_until=until,
                        remaining=max(0.0, until - now), alias=wake['alias'],
                        payload=payload, action=None)
        return dict(status='accepted', awake_until=0.0, remaining=0.0,
                    alias=wake['alias'], payload=payload, action=action)

    if not armed:
        return dict(status='expired' if expired else 'ignored',
                    awake_until=0.0, remaining=0.0, alias=None,
                    late_by=max(0.0, now - float(awake_until or 0.0)) if expired else 0.0,
                    payload=normalize_payload(utterance), action=None)

    payload = normalize_payload(utterance)
    action = parse_complete_command(payload, parse_command)
    if action is None:
        return dict(status='unknown', awake_until=until,
                    remaining=until - now, alias=None,
                    payload=payload, action=None)
    return dict(status='accepted', awake_until=0.0, remaining=0.0,
                alias='previous hey robot', payload=payload, action=action)


class MicWakeGate:
    """Same wake logic as live controller, but holds ONLY local timing state."""

    def __init__(self, parse_command: Callable, window_seconds: float = 8.0,
                 clock: Callable = time.monotonic):
        self.parse_command = parse_command
        self.window_seconds = window_seconds
        self.clock = clock
        self.awake_until = 0.0

    def feed(self, utterance: str, *, now: float | None = None) -> dict:
        result = route_wake(utterance, self.awake_until, self.parse_command,
                            window_seconds=self.window_seconds,
                            now=self.clock() if now is None else now)
        self.awake_until = result['awake_until']
        return result
