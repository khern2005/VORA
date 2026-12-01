"""Standalone mesh preflight. No simulator or serial connection at runtime.
Uses the same ten nonadjacent pairs and sampled paths as Stage 8.4.
Not a continuous swept-volume or environment safety guarantee.
"""
import json, math, subprocess, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from vora_auto_review import MESHES, PAIRS, build_samples
from vora_forward_kinematics import JOINTS, forward_kinematics
from vora_stage6 import check_limits

MODEL = Path(__file__).resolve().parent / 'vora_collision_model.npz'
CLEARANCE_M = .020
# tiny numerical buffer (1 micrometer); same 20 mm policy
CHECK_M = .020001


def rigid(m):
    m=np.asarray(m,dtype=float)
    if m.shape!=(4,4) or not np.isfinite(m).all() or not np.allclose(m[3],[0,0,0,1],atol=1e-9) or not np.allclose(m[:3,:3].T@m[:3,:3],np.eye(3),atol=1e-5) or abs(np.linalg.det(m[:3,:3])-1)>1e-5:
        raise ValueError('Invalid rigid transform in model')
    return m


def link_matrices(q, centers, axes, homes):
    q=check_limits(q); out=[homes[0]]; prod=np.eye(4)
    for i,angle in enumerate(q):
        r=Rotation.from_rotvec(np.asarray(axes[i])*math.radians(angle)).as_matrix()
        t=np.eye(4); t[:3,:3]=r; t[:3,3]=centers[i]-r@centers[i]
        prod=prod@t; out.append(prod@homes[i+1])
    return np.array(out)


class MeshModel:
    def __init__(self,path=MODEL):
        import fcl
        self.fcl=fcl
        self.geometry=[]; self.objects=[]
        with np.load(path,allow_pickle=False) as d:
            if int(d['schema'])!=1 or tuple(d['names'].tolist())!=MESHES:raise ValueError('Wrong VORA collision model format')
            self.centers=np.array(d['centers'],dtype=float);self.axes=np.array(d['axes'],dtype=float)
            self.homes=np.array(d['homes'],dtype=float);self.fixture_q=np.array(d['fixture_q'],dtype=float);self.fixture_flags=np.array(d['fixture_flags'],dtype=int)
            self.fixture_m=np.array(d['fixture_m'],dtype=float)
            self.validate_data()
            for i in range(6):
                v=np.ascontiguousarray(d[f'v{i}'],dtype=np.float64); f=np.ascontiguousarray(d[f'f{i}'],dtype=np.int32)
                if v.ndim!=2 or v.shape[1]!=3 or len(v)<3 or not np.isfinite(v).all() or f.ndim!=2 or f.shape[1]!=3 or not len(f) or f.min()<0 or f.max()>=len(v):raise ValueError('Invalid mesh '+MESHES[i])
                g=fcl.BVHModel();g.beginModel(len(v),len(f));g.addSubModel(v,f);g.endModel();self.geometry.append(g)
                self.objects.append(fcl.CollisionObject(g,fcl.Transform()))

    def validate_data(self):
        if self.centers.shape!=(5,3) or self.axes.shape!=(5,3) or self.homes.shape!=(6,4,4):raise ValueError('Invalid calibration shapes')
        if not np.isfinite(self.centers).all() or not np.isfinite(self.axes).all() or not np.allclose(np.linalg.norm(self.axes,axis=1),1,atol=1e-6):raise ValueError('Invalid axes')
        if not np.allclose(self.centers,np.array([j[0] for j in JOINTS])/1000,atol=.001) or not np.allclose(self.axes,np.array([j[1] for j in JOINTS]),atol=.001):raise ValueError('Model does not match calibrated FK axes')
        for h in self.homes:rigid(h)
        n=len(self.fixture_q)
        if n<3 or self.fixture_q.shape!=(n,5) or self.fixture_flags.shape!=(n,len(PAIRS)) or self.fixture_m.shape!=(n,6,4,4) or not np.isfinite(self.fixture_m).all() or not np.isin(self.fixture_flags,[0,1,2]).all():raise ValueError('Incomplete fixture validation data')
        if not np.allclose(self.fixture_q[0],0) or np.any(self.fixture_flags[0]) or not np.any(self.fixture_flags==1) or not np.any(self.fixture_flags==2):raise ValueError('Need clear HOME plus yellow and red simulator fixtures')

    def matrices(self,q):return link_matrices(q,self.centers,self.axes,self.homes)

    def flags(self,q):
        fcl=self.fcl
        for o,m in zip(self.objects,self.matrices(q)):
            o.setTransform(fcl.Transform(np.ascontiguousarray(m[:3,:3]),np.ascontiguousarray(m[:3,3])))
        result=[]
        for i,j in PAIRS:
            a,b=self.objects[i],self.objects[j]
            hit=fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())
            if hit<0:raise RuntimeError('Invalid collision return')
            if hit:result.append(2);continue
            dist=float(fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult()))
            if not math.isfinite(dist):raise RuntimeError('Nonfinite mesh distance')
            result.append(1 if dist<=CHECK_M else 0)
        return np.array(result)

    def validate(self):
        extra=0
        for k,(q,expected,m) in enumerate(zip(self.fixture_q,self.fixture_flags,self.fixture_m)):
            actual=self.matrices(q)
            if not np.allclose(actual,m,atol=.0005,rtol=0):raise RuntimeError(f'Fixture {k+1}: link matrix mismatch. Check mesh hierarchy and axes.')
            flags=self.flags(q)
            if np.any((expected>0)&(flags==0)):raise RuntimeError(f'Fixture {k+1}: portable checker missed a simulator warning. Do not enable live execution.')
            if k==0 and np.any(flags):raise RuntimeError('Portable checker blocks HOME; investigate geometry mismatch/clearance')
            extra+=int(np.count_nonzero((flags>0)&(expected==0)))
        return {'fixtures':len(self.fixture_q),'extra_pair_warnings':extra}

    def review(self,poses):
        checks=0
        for k,row in enumerate(poses,1):
            flags=self.flags(row['q'])
            for (i,j),flag in zip(PAIRS,flags):
                if flag:raise ValueError(f"{'COLLISION' if flag==2 else 'CLEARANCE <=20 mm (numerical tolerance)'}: {row['name']} sample {k}: {MESHES[i]} / {MESHES[j]}")
                checks+=1
        return {'poses':len(poses),'checks':checks}


def automatic_review(steps,preview,status,cancel,log):
    if not MODEL.is_file():raise RuntimeError('Portable model missing. Export and validate calibrated scene first; no motion sent.')
    accels=[status['joints'][n]['accel_rpm_per_s'] for n in ('base','shoulder','elbow','wrist')]
    poses=build_samples(steps,preview.rpm,accels)
    f=preview.directory/'auto_review_input.json';f.write_text(json.dumps(poses),encoding='utf8')
    log(f'Portable mesh preflight: {len(poses)} nominal/ramp samples')
    with subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'review',str(f)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf8') as p:
        end=time.monotonic()+300
        while True:
            try:out,err=p.communicate(timeout=.25);break
            except subprocess.TimeoutExpired:
                if cancel.is_set() or time.monotonic()>end:
                    p.kill();p.communicate();raise RuntimeError('Portable preflight cancelled or timed out; no movement sent')
        if p.returncode:raise RuntimeError('Portable preflight rejected: '+(out.strip() or err.strip() or 'worker failed'))
    result=json.loads(out)
    if result.get('poses')!=len(poses) or result.get('checks')!=len(poses)*len(PAIRS):raise RuntimeError('Incomplete portable preflight')
    (preview.directory/'auto_review_result.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    log(f"Portable preflight passed {result['poses']} poses / {result['checks']} pairs; sampled geometry only.")
    return result


def main():
    try:
        mode=sys.argv[1]; model=MeshModel(Path(sys.argv[2]) if mode=='validate' and len(sys.argv)>2 else MODEL)
        result=model.validate()
        if mode=='review':result.update(model.review(json.loads(Path(sys.argv[2]).read_text(encoding='utf8'))))
        elif mode!='validate':raise ValueError('Use validate or review')
        print(json.dumps(result));return 0
    except Exception as e:print(str(e));return 1
if __name__=='__main__':sys.exit(main())
