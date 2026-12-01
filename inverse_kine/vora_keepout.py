"""Fast TCP-only axis-aligned excluded bounding box (AABB) in VORA_base mm.

Configuration: vora_workspace_box.json. Loaded at import/startup; restart after edits.
This checks TCP positions, NOT elbow/links, objects, people, or true swept volume.
"""
import json
from math import isfinite
from pathlib import Path

CONFIG_FILE = Path(__file__).with_name('vora_workspace_box.json')

def _load_box():
    obj = json.loads(CONFIG_FILE.read_text(encoding='utf8'))
    if obj.get('frame')!='VORA_base' or obj.get('units')!='mm':
        raise ValueError('Workspace box must be in VORA_base, millimeters')
    b=obj.get('excluded_tcp_box')
    if not isinstance(b, dict):raise ValueError('Missing excluded_tcp_box configuration')
    mins=[]; maxs=[]
    for axis in ('x','y','z'):
        low=float(b[axis+'_min']); high=float(b[axis+'_max'])
        if not isfinite(low) or not isfinite(high) or low>=high:
            raise ValueError('Invalid '+axis+' bounding-box interval')
        mins.append(low);maxs.append(high)
    return tuple(mins),tuple(maxs)

BOX_MIN_MM,BOX_MAX_MM=_load_box()

def policy():
    return {'type':'tcp_axis_aligned_excluded_box',
            'frame':'VORA_base', 'units':'mm',
            'min_xyz_mm':list(BOX_MIN_MM), 'max_xyz_mm':list(BOX_MAX_MM),
            'scope':'TCP samples only; not whole-arm or swept-volume collision clearance'}

def is_in_keepout(xyz):
    xyz=tuple(float(v) for v in xyz)
    if len(xyz)!=3 or not all(isfinite(v) for v in xyz):
        raise ValueError('TCP coordinates must contain three finite values')
    return all(lo<=v<=hi for v,lo,hi in zip(xyz,BOX_MIN_MM,BOX_MAX_MM))

def check_tcp(xyz,label='TCP'):
    if is_in_keepout(xyz):
        s=', '.join(f'{float(v):.1f}' for v in xyz)
        raise ValueError(f'KEEP-OUT REJECTED: {label} XYZ=({s}) mm inside excluded TCP box '
                         f'min={BOX_MIN_MM}, max={BOX_MAX_MM}')

def check_path(waypoints):
    for i,row in enumerate(waypoints):
        check_tcp(row['tcp_xyz_mm'],f'waypoint {row.get("step",i)}')
