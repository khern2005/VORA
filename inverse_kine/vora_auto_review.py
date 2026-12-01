"""Automatic simulator-only preflight. No serial or hardware access in worker.
Requires the validated scene open and stopped on local CoppeliaSim ZMQ server.
This checks selected sampled poses only, not the complete physical swept volume.
"""
import math, json, sys, time, subprocess
from pathlib import Path
from vora_stage6 import check_limits
from vora_forward_kinematics import forward_kinematics
from vora_keepout import check_path

JOINTS=('J1_base','J2_shoulder','J3_elbow','J4_wrist','J5_wrist_servo')
MESHES=('VORA_base','VORA_shoulderBase','VORA_shoulder','VORA_elbow','VORA_wrist','VORA_gripper')
PAIRS=tuple((i,j) for i in range(6) for j in range(i+2,6))


def ramp_samples(start,goal,rpm,accels):
    """Ideal continuous acceleration model of Motion 4.6 MOVEJ, NOT pulse timing.
    All distances/velocities are joint degrees and degrees/sec. Firmware uses
    pulse counts but the triangular/trapezoidal formulas are equivalent in degrees.
    """
    a=[6*float(x) for x in accels]
    cap=6*float(rpm)
    if len(a)!=4 or not all(math.isfinite(x) and x>0 for x in [*a,cap]):
        raise ValueError('Invalid firmware acceleration or speed')
    d=[abs(goal[i]-start[i]) for i in range(4)]
    T=max((x/cap+cap/y if x>=cap*cap/y else 2*math.sqrt(x/y)) for x,y in zip(d,a))
    if T==0: return []
    v=[min(cap,2*x/(T+math.sqrt(max(0,T*T-4*x/y)))) if x else 0 for x,y in zip(d,a)]
    n=max(1,math.ceil(T*max(v)/2))
    path=[]
    for k in range(n+1):
        t=T*k/n; q=[]
        for i in range(4):
            tr=v[i]/a[i]
            if t<=tr: x=.5*a[i]*t*t
            elif t>=T-tr: x=d[i]-.5*a[i]*(T-t)**2
            else: x=v[i]*(t-.5*tr)
            q.append(start[i]+math.copysign(min(d[i],max(0,x)),goal[i]-start[i]))
        q.append(start[4]); q=check_limits(q)
        path.append({'step':k,'joints_deg':list(q),'tcp_xyz_mm':list(forward_kinematics(q))})
    check_path(path)
    return path


def build_samples(steps,rpm,accels):
    poses=[]
    for st in steps:
        if st['type']=='gripper':continue
        p=st['plan']; samples=p['waypoints'];check_path(samples)
        poses.extend({'name':st['name']+' nominal','q':list(check_limits(w['joints_deg']))} for w in samples)
        if st['type']=='move':
            poses.extend({'name':st['name']+' ramp estimate','q':w['joints_deg']} for w in ramp_samples(p['current_joints_deg'],p['goal_joints_deg'],rpm,accels))
    # Deduplicate equal samples for faster review, retain first label.
    seen=set(); result=[]
    for p in poses:
        key=tuple(round(v,7) for v in p['q'])
        if key not in seen:seen.add(key);result.append(p)
    return result


def review_scene(sim,poses):
    if sim.getSimulationState()!=sim.simulation_stopped:
        raise RuntimeError('Stop CoppeliaSim simulation (not Pause) before live commands')
    joints=[sim.getObject('/'+n) for n in JOINTS]
    shapes=[sim.getObject('/'+n) for n in MESHES]
    if len(set(joints+shapes))!=11 or min(joints+shapes)<0:raise RuntimeError('Wrong or incomplete VORA scene')
    tcp=sim.getObject('/VORA_TCP'); base=shapes[0]
    saved=[sim.getJointPosition(h) for h in joints]
    checks=0
    def pose(q):
        if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Simulation started during automatic review')
        for h,v in zip(joints,q):sim.setJointPosition(h,math.radians(v))
        actual=[math.degrees(sim.getJointPosition(h)) for h in joints]
        if any(abs((a-b+180)%360-180)>0.05 for a,b in zip(actual,q)):raise RuntimeError('Scene joint limits or mode differ from planner')
        xyz=[v*1000 for v in sim.getObjectPosition(tcp,base)]
        expected=forward_kinematics(q)
        if math.dist(xyz,expected)>1.0:raise RuntimeError(f'Scene FK mismatch: {xyz} vs {expected}; open calibrated VORA scene')
    try:
        pose((0,0,0,0,0))
        for index,row in enumerate(poses,1):
            pose(row['q'])
            for i,j in PAIRS:
                hit=sim.checkCollision(shapes[i],shapes[j]); hit=hit[0] if isinstance(hit,(list,tuple)) else hit
                if hit not in (0,1):raise RuntimeError('Invalid collision response')
                if hit:raise ValueError(f"COLLISION: {row['name']} sample {index}: {MESHES[i]} / {MESHES[j]}")
                near=sim.checkDistance(shapes[i],shapes[j],.020); near=near[0] if isinstance(near,(list,tuple)) else near
                if near not in (0,1):raise RuntimeError('Invalid clearance response')
                if near:raise ValueError(f"CLEARANCE under 20 mm: {row['name']} sample {index}: {MESHES[i]} / {MESHES[j]}")
                checks+=1
    finally:
        # Do not silently accept a scene restore failure.
        if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Simulation changed during review; reset scene before proceeding')
        for h,q in zip(joints,saved):sim.setJointPosition(h,q)
    return {'poses':len(poses),'checks':checks}


def automatic_review(steps,preview,status,cancel,log):
    accels=[status['joints'][n]['accel_rpm_per_s'] for n in ('base','shoulder','elbow','wrist')]
    poses=build_samples(steps,preview.rpm,accels)
    f=preview.directory/'auto_review_input.json';f.write_text(json.dumps(poses),encoding='utf8')
    log(f'Automatic CoppeliaSim preflight: {len(poses)} nominal/ramp samples. Do not change scene during check.')
    # A worker process bounds waiting even when the ZeroMQ server is absent.
    with subprocess.Popen([sys.executable,str(Path(__file__).resolve()),str(f)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf8') as p:
        deadline=time.monotonic()+300
        while True:
            try:out,err=p.communicate(timeout=.25);break
            except subprocess.TimeoutExpired:
                if cancel.is_set() or time.monotonic()>deadline:
                    p.kill();p.communicate();raise RuntimeError('Automatic preflight cancelled or timed out. No movement sent. Restore simulator pose if needed.')
        if p.returncode!=0:raise RuntimeError('Automatic preflight rejected: '+(out.strip() or err.strip() or 'simulator unavailable'))
    result=json.loads(out)
    if result!={'poses':len(poses),'checks':len(poses)*len(PAIRS)}:raise RuntimeError('Incomplete simulator review')
    (preview.directory/'auto_review_result.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    log(f"Automatic preflight passed {result['poses']} poses / {result['checks']} pairs; not full physical clearance.")
    return result


def main():
    try:
        import socket
        with socket.create_connection(('127.0.0.1',23000),timeout=2):pass
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        client=RemoteAPIClient(host='127.0.0.1',port=23000)
        sim=client.require('sim')
        poses=json.loads(Path(sys.argv[1]).read_text(encoding='utf8'))
        print(json.dumps(review_scene(sim,poses)));return 0
    except Exception as e:
        print(str(e));return 1
if __name__=='__main__':sys.exit(main())
