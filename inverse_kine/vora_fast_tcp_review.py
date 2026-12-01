"""Fast, in-process TCP-box preflight for Stage 10.3.

No python-fcl subprocess, mesh loading, CoppeliaSim, or inverse kinematics.
Planning already performs nominal joint-path FK samples. Here we additionally
check a rough coordinated ramp-time estimate to catch some deviations from
linear joint-angle interpolation. Neither model guarantees actual TCP sweep.
"""
from vora_auto_review import ramp_samples
from vora_keepout import check_path

NAMES=('base','shoulder','elbow','wrist')

def fast_tcp_review(steps,preview,status,cancel,log):
    accels=[status['joints'][n].get('accel_rpm_per_s') for n in NAMES]
    if any(a is None for a in accels):
        raise RuntimeError('Cannot run ramp TCP check: Pico status missing acceleration values')
    checked=0
    for st in steps:
        if cancel.is_set():raise RuntimeError('Operator requested STOP during preflight')
        if st['type']=='gripper':continue
        plan=st['plan']
        # Planner and execute() already check nominal samples, but verify again
        # to preserve the reviewer's independent, fail-closed contract.
        check_path(plan['waypoints'])
        checked+=len(plan['waypoints'])
        if st['type']=='move':
            path=ramp_samples(plan['current_joints_deg'],plan['goal_joints_deg'],preview.rpm,accels)
            # ramp_samples computes FK and checks the same box internally.
            checked+=len(path)
    log(f'Fast TCP bounding-box preflight passed ({checked} FK samples); no mesh/arm-link collision review.')
    return {'mode':'fast_tcp_box','tcp_samples':checked,'mesh_checks':0}
