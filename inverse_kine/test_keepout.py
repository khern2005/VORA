"""Offline tests, including a scan-based point and a waypoint entering keep-out."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from vora_keepout import check_tcp, check_path, is_in_keepout, BOX_MIN_MM, BOX_MAX_MM
from vora_forward_kinematics import forward_kinematics
from vora_stage6 import make_plan, write_plan, load_plan


def assert_reject(fn, text):
    try:
        fn()
    except ValueError as e:
        assert text in str(e), str(e)
    else:
        raise AssertionError(f'Expected rejection mentioning {text}')


def run():
    home = forward_kinematics((0, 0, 0, 0, 0))
    assert not is_in_keepout(home)
    target = forward_kinematics((0, 15, 0, 0, 0))
    plan = make_plan(target, (0, 0, 0, 0, 0), 4.5)
    with TemporaryDirectory() as d:
        paths=write_plan(plan, d)
        assert load_plan(paths[0])['workspace_keepout']['type'] == 'tcp_axis_aligned_excluded_box'
        assert load_plan(paths[0])['max_rpm'] == 4.5
    for bad in (0,-1,float('nan'),float('inf')):
        assert_reject(lambda: make_plan(target, (0,0,0,0,0), bad), 'speed')
    print('PASS 1: HOME -> shoulder +15 stays outside, plan reloads with enforceable zone')

    flagged=(-87.127,31.336,220.199) # red sample #51
    assert_reject(lambda: check_tcp(flagged, 'scan sample #51'), 'KEEP-OUT REJECTED')
    assert_reject(lambda: make_plan(flagged, (0,0,0,0,0)), 'KEEP-OUT REJECTED')
    print('PASS 2: sampled red TCP target rejected before IK')

    fabricated=[{'step':0,'tcp_xyz_mm':[-97,28,470]},
                {'step':1,'tcp_xyz_mm':[-97,28,350]},
                {'step':2,'tcp_xyz_mm':[350,28,470]}]
    assert_reject(lambda: check_path(fabricated), 'waypoint 1')
    print('PASS 3: intermediate path waypoint entering zone rejected even if endpoints are outside')

if __name__=='__main__':
    run()
