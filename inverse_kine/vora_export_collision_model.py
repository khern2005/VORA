"""One-time export and calibration validation; no motor access."""
import json, math, socket, sys
from pathlib import Path
import numpy as np
from vora_auto_review import JOINTS, MESHES, PAIRS
from vora_forward_kinematics import forward_kinematics
from vora_stage6 import check_limits
from vora_portable_review import MODEL, MeshModel, rigid, link_matrices


def matrix(sim,h,base):
    m=np.eye(4);m[:3,:]=np.array(sim.getObjectMatrix(h,base)).reshape(3,4);return rigid(m)

def export(sim,fixtures,path):
    def stopped():
        if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Stop simulation, not Pause')
    stopped(); joints=[sim.getObject('/'+n) for n in JOINTS];shapes=[sim.getObject('/'+n) for n in MESHES];tcp=sim.getObject('/VORA_TCP');b=shapes[0]
    if len(set(joints+shapes+[tcp]))!=12 or min(joints+shapes+[tcp])<0:raise RuntimeError('Wrong scene')
    saved=[sim.getJointPosition(h) for h in joints]
    def set_pose(q):
        stopped();q=check_limits(q)
        for h,v in zip(joints,q):sim.setJointPosition(h,math.radians(v))
        if max(abs(math.degrees(sim.getJointPosition(h))-v) for h,v in zip(joints,q))>.05:raise RuntimeError('Joint limit/mode mismatch')
        if math.dist(np.array(sim.getObjectPosition(tcp,b))*1000,forward_kinematics(q))>1:raise RuntimeError('Scene TCP does not match FK')
    def ret(v):
        x=v[0] if isinstance(v,(list,tuple)) else v
        if x not in (0,1):raise RuntimeError('Invalid simulator result')
        return x
    data={'schema':np.array(1),'names':np.array(MESHES)}
    try:
        set_pose([0]*5)
        axes=[matrix(sim,h+sim.handleflag_reljointbaseframe,b) for h in joints]
        data['centers']=np.array([m[:3,3] for m in axes]);data['axes']=np.array([m[:3,2] for m in axes]);data['homes']=np.array([matrix(sim,h,b) for h in shapes])
        for i,h in enumerate(shapes):
            v,f,_=sim.getShapeMesh(h);data[f'v{i}']=np.asarray(v,dtype=float).reshape(-1,3);data[f'f{i}']=np.asarray(f,dtype=np.int32).reshape(-1,3)
            print(f'{MESHES[i]}: {len(data[f"f{i}"])} triangles',flush=True)
        qs=[];flags=[];mats=[]
        for k,row in enumerate(fixtures,1):
            q=row['q'];set_pose(q);m=np.array([matrix(sim,h,b) for h in shapes])
            if not np.allclose(link_matrices(q,data['centers'],data['axes'],data['homes']),m,atol=.0005,rtol=0):raise RuntimeError(f'Link transforms differ at fixture {k}')
            f=[]
            for i,j in PAIRS:
                f.append(2 if ret(sim.checkCollision(shapes[i],shapes[j])) else 1 if ret(sim.checkDistance(shapes[i],shapes[j],.020)) else 0)
            qs.append(q);flags.append(f);mats.append(m)
            print(f'Fixture {k}/{len(fixtures)}: {row["name"]} — {max(f)}',flush=True)
        data.update(fixture_q=np.array(qs),fixture_flags=np.array(flags),fixture_m=np.array(mats))
    finally:
        stopped()
        for h,v in zip(joints,saved):sim.setJointPosition(h,v)
    tmp=path.with_name(path.stem+'.candidate.npz');np.savez_compressed(tmp,**data)
    try:
        result=MeshModel(tmp).validate();tmp.replace(path)
    finally:
        if tmp.exists():tmp.unlink()
    return result

if __name__=='__main__':
    try:
        import fcl
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        with socket.create_connection(('127.0.0.1',23000),timeout=2):pass
        client=RemoteAPIClient(host='127.0.0.1',port=23000);sim=client.require('sim')
        # retain client reference for calls
        fixtures=json.loads(Path(__file__).with_name('vora_validation_poses.json').read_text())
        result=export(sim,fixtures,MODEL);print('PASS: '+json.dumps(result));print('Saved '+str(MODEL))
    except Exception as e:sys.exit('EXPORT FAILED: '+str(e)+'; no new model enabled')
