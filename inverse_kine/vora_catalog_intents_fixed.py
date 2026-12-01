# VORA_ONE_COMMAND_RECOVERY_V1
"""VORA catalog utterances -> explicit intents. No hardware access here."""
from __future__ import annotations
import math
import re

UNITS = {"zero":0,"one":1,"two":2,"three":3,"four":4,"five":5,"six":6,
 "seven":7,"eight":8,"nine":9,"ten":10,"eleven":11,"twelve":12,
 "thirteen":13,"fourteen":14,"fifteen":15,"sixteen":16,"seventeen":17,
 "eighteen":18,"nineteen":19,"twenty":20,"thirty":30,"forty":40,
 "fifty":50,"sixty":60,"seventy":70,"eighty":80,"ninety":90}
DIRECTIONS={"base left":(0,-1),"base right":(0,1),
 "shoulder up":(1,1),"shoulder down":(1,-1),
 "elbow up":(2,1),"elbow down":(2,-1),
 "wrist up":(3,1),"wrist down":(3,-1),
 "wrist left":(4,-1),"wrist right":(4,1)}

def num(text):
    """Parse spoken signed numbers, decimals and thousands (e.g. 1,250).

    This is recognition, NOT a license to exceed Stage 9 workspace limits.
    """
    raw = re.sub(r'(?<=[a-z])-(?=[a-z])', ' ', str(text).strip().lower().replace(',', ''))
    try:
        value = float(raw)
        return value if math.isfinite(value) else None
    except ValueError:
        pass
    sign = -1 if raw.startswith(('minus ', 'negative ')) else 1
    if sign < 0:
        raw = raw.split(' ', 1)[1]
        try:
            value = float(raw)
            return -value if math.isfinite(value) else None
        except ValueError:
            pass
    if raw.startswith('point '):
        raw = 'zero ' + raw
    if ' point ' in raw:
        whole, fraction = raw.split(' point ', 1)
        a = num(whole)
        # Allow e.g. "point zero five", not arbitrary floating phrases.
        fraction_digits = fraction.split()
        if a is None or not fraction_digits or any(
            word not in UNITS or UNITS[word] > 9 for word in fraction_digits
        ):
            return None
        return sign * (a + float('0.' + ''.join(str(UNITS[word]) for word in fraction_digits)))
    words = [w for w in raw.split() if w != 'and']
    if not words:
        return None
    total = 0
    group = 0
    for word in words:
        if word in UNITS:
            group += UNITS[word]
        elif word == 'hundred':
            if group < 1 or group > 9:
                return None
            group *= 100
        elif word == 'thousand':
            if group < 1 or group > 2 or total:
                return None
            total = group * 1000
            group = 0
        else:
            return None
    amount = total + group
    # Target recognition is 0..2000, including negative XYZ coordinates.
    return sign * amount if amount <= 2000 else None

def clean(text):
    s=re.sub(r'\s+', ' ', re.sub(r'(?<=[a-z])-(?=[a-z])', ' ', str(text).strip().lower())).strip(' .?!,')
    return re.sub(r'^(?:(?:hey|okay|ok) )?vora[, ]+','',s).strip()

def loc(name):
    s=clean(name);s=re.sub(r'^(?:the )?','',s)
    aliases={'position one':'position1','position two':'position2','position 1':'position1','position 2':'position2',
             'first position':'position1','second position':'position2'}
    return aliases.get(s,re.sub(r'[^a-z0-9]+','_',s).strip('_'))


# VORA_BARE_TRIPLE_XYZ_V1 -- speech parser only; motion remains Stage 9.
def _vora_parse_bare_xyz(text):
    phrase = text.strip()
    if not phrase:
        return None
    # Explicitly spoken "comma" and actual comma punctuation are separators.
    if re.search(r',|\bcomma\b|\bperiod\b|(?<=\d)\.(?=\d)', phrase):
        parts = re.split(r'\s*(?:,|\bcomma\b|\bperiod\b|(?<=\d)\.(?=\d))\s*', phrase)
        if len(parts) != 3 or any(not p for p in parts):
            return None
        values = [num(p) for p in parts]
        return values if all(v is not None and abs(v) <= 2000 for v in values) else None

    tokens = phrase.split()
    # Vosk might preserve three digit groups but discard the punctuation.
    if len(tokens) == 3 and all(re.fullmatch(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)', t) for t in tokens):
        values = [num(t) for t in tokens]
        return values if all(v is not None and abs(v) <= 2000 for v in values) else None

    # For fully spoken numbers with lost commas, only accept a unique triple.
    vocab = set(UNITS) | {'hundred', 'thousand', 'and', 'negative', 'minus', 'point'}
    if not 3 <= len(tokens) <= 25 or any(t not in vocab for t in tokens):
        return None
    candidates = set()
    for i in range(1, len(tokens)-1):
        for j in range(i+1, len(tokens)):
            values = [num(' '.join(chunk)) for chunk in (tokens[:i],tokens[i:j],tokens[j:])]
            if all(v is not None and abs(v) <= 2000 for v in values):
                candidates.add(tuple(values))
                if len(candidates) > 1:
                    return None
    return list(next(iter(candidates))) if len(candidates)==1 else None


# VORA_REST_AS_WRIST_SCOPED_V1
# Vosk sometimes emits "rest" for the joint name "wrist". Only normalize it
# inside complete, recognized wrist-command shapes; never globally replace
# "rest" in station names, object requests, free speech, etc.
def _vora_rest_is_wrist_command(s):
    patterns = (
        r'(?:jog|find) (?:the )?rest(?: servo)?(?: (?:forward|backward|plus|minus|left|right|up|down))?',
        r'(?:move )?(?:the )?rest (?:left|right|up|down)(?: .+? degrees?)?',
        r'(?:move|set|rotate) (?:the )?rest(?: servo)? to .+? degrees?',
        r'(?:set|change) (?:the )?rest(?: servo)? (?:ramp )?speed to .+? (?:microseconds per second|microseconds a second)',
        r'(?:center|home) rest servo',
    )
    return any(re.fullmatch(pattern, s) for pattern in patterns)

def parse(text):
    s=clean(text)
    if _vora_rest_is_wrist_command(s):
        s = re.sub(r'\brest\b', 'wrist', s)
    if not s or re.search(r"\b(?:don't|dont|do not|never|without)\b",s): return None
    literal={
      'stop':'stop','stop now':'stop','stop moving':'stop','emergency stop':'stop','halt':'stop','cancel movement':'stop',
      'cancel':'stop','stop listening':'quit','exit voice mode':'quit','quit voice mode':'quit',
      'cancel remaining tasks':'cancel_queue','cancel the remaining tasks':'cancel_queue',
      'wake up':'wake','initialize':'wake','initialize vora':'wake','start up':'wake',
      'sleep verified':'sleep_verified','sleep position verified':'sleep_verified',
      'home verified':'home_verified','physical home verified':'home_verified',
      'go to sleep':'sleep','go to sleep position':'sleep','park':'sleep','park the arm':'sleep',
      'return to sleep':'sleep','sleep':'sleep',
      'go home':'home','go back home':'home','return home':'home','return to home':'home',
      'home':'home','open gripper':'gripper_open','open the gripper':'gripper_open',
      'close gripper':'gripper_close','close the gripper':'gripper_close',
      'center wrist servo':'wrist_center','home wrist servo':'wrist_center',
      'status':'status','what is your status':'status','are you ready':'status','what are you doing':'status',
      'what are the current joint angles':'status','show joint angles':'status',
      'what is your current position':'status','where is the gripper':'status',
      'what was the last error':'status','what caused the last error':'status',
      'start recovery':'recovery_start','begin recovery':'recovery_start',
      'release stop':'recovery_start','reset stop':'recovery_start',
      'how is sleep configured':'sleep_status','is sleep calibrated':'sleep_status',
      'what is the sleep status':'sleep_status','sleep status':'sleep_status',
      'resume reference':'begin_reference','resume at home':'begin_reference',
      'confirm current reference':'begin_reference',
      'set this as home':'set_home','set this position as home':'set_home',
      'finish recovery':'finish_recovery','exit recovery':'finish_recovery',
      'end recovery':'finish_recovery','recovery complete':'finish_recovery',
      'save this as sleep':'capture_sleep','save this as the sleep position':'capture_sleep',
      'set all speeds to two rpm':'speed_all',
    }
    if s in literal:
        k=literal[s]; return {'type':k,'rpm':2.0} if k=='speed_all' else {'type':k}
    m=re.fullmatch(r'(?:set|change|use) (?:the )?(all|movement|motion|manual|jog|parking|park) speeds? to (.+?) (?:rpm|r p m)',s)
    if m:
        v=num(m.group(2));
        if v is not None and v>0:
            return {'type':'speed_all','rpm':v} if m.group(1)=='all' else {'type':'speed','scope':{'movement':'motion','motion':'motion','manual':'manual','jog':'manual','parking':'parking','park':'parking'}[m.group(1)],'rpm':v}
        return None
    m=re.fullmatch(r'(?:set|change) (?:the )?(gripper|wrist servo|wrist) (?:ramp )?speed to (.+?) (?:microseconds per second|microseconds a second)',s)
    if m:
        v=num(m.group(2));
        if v is not None and v>0:return {'type':'servo_speed','servo':'gripper' if m.group(1)=='gripper' else 'wrist_servo','rate':v}
        return None
    m=re.fullmatch(r'set (?:the )?gripper to (.+?) microseconds?',s)
    if m:
        v=num(m.group(1));return {'type':'gripper_pwm','pulse':round(v)} if v is not None and v==round(v) else None
    m=re.fullmatch(r'(?:rotate|set|move) (?:the )?(?:wrist servo|wrist) to (.+?) degrees?',s)
    if m:
        v=num(m.group(1));return {'type':'wrist_servo','angle':v} if v is not None and 0<=v<=180 else None
    m=re.fullmatch(r'(?:move|set) (?:the )?(base|shoulder|elbow|wrist) to (.+?) degrees?',s)
    if m:
        v=num(m.group(2));return {'type':'joint_absolute','joint':m.group(1),'angle':v} if v is not None else None
    # VORA_COMPACT_XYZ_V1: same XYZ intent; only additional shorthand syntax.
    m = re.fullmatch(r"(?:x|ex)\s+(.+?)\s*(?:,|\bcomma\b)?\s+(?:y|why)\s+(.+?)\s*(?:,|\bcomma\b)?\s+(?:z|zee|zed)\s+(.+?)(?:\s+millimeters)?", s)
    if m:
        xyz = [num(v) for v in m.groups()]
        return {"type": "xyz", "xyz": xyz} if all(v is not None and abs(v) <= 2000 for v in xyz) else None
    # VORA_BARE_TRIPLE_XYZ_V1
    triple = _vora_parse_bare_xyz(s)
    if triple is not None:
        return {"type":"xyz", "xyz":triple}
    m=re.fullmatch(r'(?:move|go) to x (.+?) y (.+?) z (.+?)(?: millimeters)?',s)
    if m:
        xyz=[num(v) for v in m.groups()];return {'type':'xyz','xyz':xyz} if all(v is not None for v in xyz) else None
    m=re.fullmatch(r'(?:move )?(?:the )?(base|shoulder|elbow|wrist) (left|right|up|down)(?: (.+?) degrees?)?',s)
    if m:
        q=DIRECTIONS.get(m.group(1)+' '+m.group(2));v=num(m.group(3) or 'five')
        if q and v is not None and 0<v<=180:return {'type':'relative','joint_index':q[0],'delta':q[1]*v}
        return None
    m=re.fullmatch(r'(?:jog|find) (?:the )?(base|shoulder|elbow|wrist|wrist servo)(?: (forward|backward|plus|minus|left|right|up|down))?',s)
    if m:
        verb='find' if s.startswith('find') else 'jog'
        if verb=='find': return {'type':'manual','joint':m.group(1).replace(' ','_'),'action':'FIND'}
        a=m.group(2)
        if not a or m.group(1)=='wrist servo':return None
        return {'type':'manual','joint':m.group(1).replace(' ','_'),'action':'+' if a in ('forward','plus','right','up') else '-'}
    m=re.fullmatch(r'(?:go|move) to (?:the )?(position one|position two|position 1|position 2|[a-z0-9_ ]+)',s)
    if m and not s.startswith('move to x'):
        return {'type':'station','id':loc(m.group(1))}
    if ' then ' in s and s.startswith(('move the ', 'bring me ', 'bring the ', 'fetch the ')):
        parts=s.split(' then ')
        objects=[re.fullmatch(r'(?:move|bring|fetch)(?: me)? (?:the )?(.+)',part) for part in parts]
        if len(objects)>=2 and all(objects):
            return {'type':'object_queue','objects':[m.group(1) for m in objects]}
        return None
    if ' then ' in s and s.startswith(('transfer from ', 'move from ')):
        parts=s.split(' then ')
        moves=[parse(p) for p in parts]
        if len(moves)>=2 and all(m and m['type']=='transfer' for m in moves):
            return {'type':'transfer_queue','rows':[(m['pickup_id'],m['destination_id']) for m in moves]}
        return None
    m=re.fullmatch(r'(?:transfer|move) from (.+?) to (.+)',s)
    if m:return {'type':'transfer','pickup_id':loc(m.group(1)),'destination_id':loc(m.group(2))}
    m=re.fullmatch(r'(?:move|take|transfer) (?:the )?(.+?) from (?:the )?(.+?) to (?:the )?(.+)',s)
    if m:return {'type':'transfer','object':m.group(1),'pickup_id':loc(m.group(2)),'destination_id':loc(m.group(3))}
    m=re.fullmatch(r'(?:bring me|bring|fetch) (?:the )?(.+)',s)
    if m:return {'type':'object_request','object':m.group(1)}
    return None

EXAMPLES={
 'relative':'move base left five degrees', 'joint_absolute':'move the shoulder to forty degrees',
 'gripper_open':'open gripper','gripper_close':'close gripper',
 'gripper_pwm':'set gripper to 1800 microseconds','wrist_servo':'rotate wrist servo to ninety degrees',
 'servo_speed':'set gripper ramp speed to 500 microseconds per second',
 'home':'go home','sleep':'go to sleep',
 'wake':'wake up','sleep_verified':'sleep verified','home_verified':'home verified',
 'station':'go to position one','transfer':'transfer from position one to position two',
 'xyz':'move to x 1200 y negative 200 z 450', 'speed':'set movement speed to two rpm',
 'speed_all':'set all speeds to two rpm','status':'what is your status',
 'stop':'stop','quit':'stop listening','cancel_queue':'cancel remaining tasks',
 'recovery_start':'start recovery',
 'manual':'jog elbow forward',
 'set_home':'set this as home','finish_recovery':'finish recovery',
 'capture_sleep':'save this as sleep',
 'begin_reference':'resume reference',
 'sleep_status':'what is the sleep status',
 'transfer_queue':'transfer from position one to position two then transfer from position two to position one',
 'object_request':'bring me the bottle',
 'object_queue':'move the bottle then move the phone',
}

def grammar_phrases():
    base=set(EXAMPLES.values())
    base.update({'go back home','return home','park the arm','return to sleep',
      'wake up','initialize','find shoulder','find wrist servo','release stop',
      'show joint angles','what was the last error','center wrist servo',
      'move the bottle from the table to the tray','go to position two', 'transfer from alpha to bravo', 'transfer from bravo to alpha'
      'cancel movement','emergency stop','rotate wrist servo to ninety degrees',
      'move to x one thousand two hundred y two hundred z four hundred and fifty',
      'what is the sleep status','jog elbow backward','find elbow','jog base plus'})
    for j in ('base','shoulder','elbow','wrist'):
        for d in ('left','right','up','down'):
            for n in ('five','ten','fifteen','twenty','thirty'):
                base.add(f'move {j} {d} {n} degrees')
        for n in ('five','ten','forty','ninety'):
            base.add(f'move the {j} to {n} degrees')
    for n in ('one','two','three','five','point five'):
        base.add(f'set all speeds to {n} rpm')
        for s in ('movement','manual','parking'):
            base.add(f'set {s} speed to {n} rpm')
    base.add('[unk]')
    return sorted(base)
