"""VORA 7.2: one library of stations, usable for pickup OR placement.

Coordinates are TCP millimeters relative to the fixed HOME-calibrated VORA_base.
Wrist roll is ONLY J5's relative-to-HOME servo angle; it is not a complete
6D grasp orientation. Saving a station never certifies reachability or safety.
"""
from __future__ import annotations
from copy import deepcopy

from vora_forward_kinematics import forward_kinematics
from vora_stage6 import check_limits
import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile

DEFAULT_LIBRARY = Path(__file__).resolve().with_name('vora_locations.json')
ID_PATTERN = re.compile(r'^[a-z][a-z0-9_]*$')
DEFAULT_CLOSE_US = 2500  # Actual attached Motion 4.6 joint_config.py
DEFAULT_OPEN_US = 800
MIN_GRIPPER_US, MAX_GRIPPER_US = 800, 2500


def _finite(value, label):
    try:
        v = float(value)
    except (ValueError, TypeError) as e:
        raise ValueError(f'{label} must be numeric') from e
    if not math.isfinite(v):
        raise ValueError(f'{label} must be finite')
    return v


# Optional per-station stepper order. "+" groups motors in one MOVEJ;
# ">" separates MOVEJ phases. J5 remains a separate WRIST_SERVO command.
STEP_NAMES = ('base', 'shoulder', 'elbow', 'wrist')


def parse_joint_order(value):
    if value is None or value == '':
        return []
    if not isinstance(value, str):
        raise ValueError('Joint order must be text such as base > shoulder+elbow > wrist')
    groups = []
    flattened = []
    for text in value.lower().split('>'):
        group = []
        for token in text.split('+'):
            name = token.strip()
            aliases = {'j1': 'base', 'j2': 'shoulder', 'j3': 'elbow', 'j4': 'wrist',
                       'wrist_stepper': 'wrist'}
            name = aliases.get(name, name)
            if name not in STEP_NAMES:
                raise ValueError('Joint order uses only base, shoulder, elbow, wrist; '
                                 'J5 wrist roll is already a separate servo phase')
            group.append(name)
            flattened.append(name)
        groups.append(group)
    if len(flattened) != 4 or sorted(flattened) != sorted(STEP_NAMES):
        raise ValueError('Joint order must include each of base, shoulder, elbow, wrist exactly once')
    return groups


def normalize_order(value):
    return ' > '.join('+'.join(group) for group in parse_joint_order(value))


def optional_joints(raw, label):
    if raw is None or raw == '':
        return None
    if not isinstance(raw, (tuple, list)):
        raise ValueError(label + ' must be five joint angles')
    return list(check_limits(raw, label))


def validate_record(item_id, record):
    if not isinstance(item_id, str) or not ID_PATTERN.fullmatch(item_id):
        raise ValueError('ID must start with lowercase a-z; use only a-z, 0-9, underscore')
    if not isinstance(record, dict):
        raise ValueError(f'{item_id}: entry must be an object')
    label = record.get('label', '')
    if not isinstance(label, str) or not 1 <= len(label.strip()) <= 120:
        raise ValueError(f'{item_id}: label must be 1-120 characters')
    mode = record.get('pose_mode', 'tcp')
    if mode not in ('tcp', 'joints'):
        raise ValueError(f'{item_id}: pose_mode must be tcp or joints')
    joints = optional_joints(record.get('joint_angles_deg'), f'{item_id} joint target')
    approach_joints = optional_joints(record.get('approach_joint_angles_deg'), f'{item_id} approach joints')
    if mode == 'joints':
        if joints is None:
            raise ValueError(f'{item_id}: joint-mode location requires five joint angles')
        xyz = list(forward_kinematics(joints))  # always recompute derived TCP; never stale
    else:
        xyz = record.get('tcp_xyz_mm')
        if not isinstance(xyz, (list, tuple)) or len(xyz) != 3:
            raise ValueError(f'{item_id}: TCP XYZ must have exactly 3 values')
        xyz = [_finite(n, f'{item_id} TCP coordinate') for n in xyz]
        # A TCP-mode location uses IK; ignore no undocumented secondary joint target.
        joints = None
    approach = _finite(record.get('approach_z_mm'), f'{item_id} approach')
    if not 0 < approach <= 250:
        raise ValueError(f'{item_id}: approach must be >0 and <=250 mm')
    roll = _finite(record.get('wrist_roll_deg', 0), f'{item_id} wrist roll')
    if not -90 <= roll <= 90:
        raise ValueError(f'{item_id}: wrist roll must be -90..+90 degrees (J5 relative HOME)')
    if joints is not None and abs(joints[4] - roll) > 0.001:
        raise ValueError(f'{item_id}: saved J5 and wrist roll must match')
    if approach_joints is not None and abs(approach_joints[4] - roll) > 0.001:
        raise ValueError(f'{item_id}: approach J5 must equal saved wrist roll')
    orders = {key: normalize_order(record.get(key, '')) for key in
              ('approach_order', 'contact_order', 'retract_order')}
    close = _finite(record.get('gripper_close_us', DEFAULT_CLOSE_US), f'{item_id} close pulse')
    opening = _finite(record.get('gripper_open_us', DEFAULT_OPEN_US), f'{item_id} open pulse')
    if not MIN_GRIPPER_US <= close <= MAX_GRIPPER_US or not MIN_GRIPPER_US <= opening <= MAX_GRIPPER_US:
        raise ValueError(f'{item_id}: gripper pulse must be {MIN_GRIPPER_US}..{MAX_GRIPPER_US} us')
    if opening >= close:
        raise ValueError(f'{item_id}: gripper open pulse must be less than close pulse')
    note = record.get('note', '')
    if not isinstance(note, str) or len(note) > 2000:
        raise ValueError(f'{item_id}: note must be text at most 2000 characters')
    return {'label': label.strip(), 'pose_mode': mode,
            'tcp_xyz_mm': xyz, 'joint_angles_deg': joints,
            'approach_joint_angles_deg': approach_joints,
            **orders, 'approach_z_mm': approach, 'wrist_roll_deg': roll,
            'gripper_close_us': int(round(close)), 'gripper_open_us': int(round(opening)),
            'note': note}


def _empty():
    return {'schema_version': 2, 'frame': 'VORA_base', 'units': 'mm',
            'note': 'Saved TCP or joint stations; either location may be pickup or placement. No object occupancy tracking.',
            'locations': {}}


def upgrade_legacy_library(old):
    """Transform Stage 7.1 split objects/destinations into shared positions.

    Conflicting IDs get a `_place` suffix rather than silent overwrites.
    Returns the V7.2 data and a human-readable migration report.
    """
    if old.get('frame') != 'VORA_base' or old.get('units') != 'mm':
        raise ValueError('Legacy library must use VORA_base and mm')
    if not isinstance(old.get('objects'), dict) or not isinstance(old.get('destinations'), dict):
        raise ValueError('Not a Stage 7.1 library')
    result = _empty()
    report = []
    for group, xyz_key, suffix in (('objects', 'pickup_tcp_mm', 'pick'),
                                    ('destinations', 'place_tcp_mm', 'place')):
        for item_id, rec in old[group].items():
            new_id = item_id
            if new_id in result['locations']:
                new_id = f'{item_id}_{suffix}'
                i = 2
                while new_id in result['locations']:
                    new_id = f'{item_id}_{suffix}{i}'; i += 1
                report.append(f'Name conflict: {item_id} in {group} renamed to {new_id}')
            new = {'label': rec.get('spoken_name', item_id),
                   'tcp_xyz_mm': rec.get(xyz_key),
                   'approach_z_mm': rec.get('approach_z_mm', 50),
                   'wrist_roll_deg': 0, 'gripper_close_us': DEFAULT_CLOSE_US,
                   'gripper_open_us': DEFAULT_OPEN_US, 'note': rec.get('note','')}
            result['locations'][new_id] = validate_record(new_id, new)
    report.append(f'Imported {len(result["locations"])} positions. Each can now be pickup or placement.')
    return result, report


def validate_library(library):
    if not isinstance(library, dict) or library.get('schema_version') != 2:
        raise ValueError('Expected Stage 7.2 position-library schema_version=2')
    if library.get('frame') != 'VORA_base' or library.get('units') != 'mm':
        raise ValueError('Position frame must be VORA_base, units mm')
    positions = library.get('locations')
    if not isinstance(positions, dict):
        raise ValueError('Library must have a locations object')
    return {**library, 'locations': {k: validate_record(k, v) for k, v in positions.items()}}


def load_library(path=DEFAULT_LIBRARY, auto_upgrade=False):
    """Read a V7.2 library. Optional one-time migration keeps source backup."""
    path = Path(path)
    raw = json.loads(path.read_text(encoding='utf-8'))
    if 'locations' in raw:
        return validate_library(raw)
    if auto_upgrade and 'objects' in raw and 'destinations' in raw:
        migrated, report = upgrade_legacy_library(raw)
        save_library(migrated, path)  # creates .backup.json BEFORE replacement
        print('VORA library upgraded: '+ '; '.join(report))
        return migrated
    raise ValueError('Stage 7.1 library detected. Run with --upgrade or open GUI to migrate it, preserving backup.')


def set_location(library, item_id, record):
    result = deepcopy(validate_library(library))
    result['locations'][item_id] = validate_record(item_id, record)
    return result


def remove_location(library, item_id):
    result = deepcopy(validate_library(library))
    if item_id not in result['locations']:
        raise ValueError(f'Unknown location ID: {item_id}')
    del result['locations'][item_id]
    return result


def save_library(library, path=DEFAULT_LIBRARY):
    normalized = validate_library(library)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    encoded = json.dumps(normalized, indent=2, ensure_ascii=False) + '\n'
    tempname = None
    try:
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=path.parent,
                                         prefix='.vora_positions_', suffix='.tmp', delete=False) as temp:
            tempname = temp.name
            temp.write(encoded)
            temp.flush()
            os.fsync(temp.fileno())
        if path.exists():
            shutil.copy2(path, path.with_name(path.stem + '.backup' + path.suffix))
        os.replace(tempname, path)
    finally:
        if tempname and os.path.exists(tempname):
            os.unlink(tempname)
    return path


def display_entry(item_id, record):
    return f'{record["label"]} [{item_id}]'
