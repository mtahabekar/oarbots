"""Reach and dexterity from candidate start poses, with the bridge's control law (position + held orientation)."""
import sys, math, numpy as np, yaml
from pathlib import Path
from scipy.spatial.transform import Rotation as R
REPO=Path('/home/taha/ros2_colcon_ws/src/oarbots'); sys.path.insert(0,str(REPO/'src/oarbot_runtime'))
from oarbot_runtime.arm_kinematics import Chain
cal=yaml.safe_load(open(REPO/'experiments/hardware/cell/calibration.yaml')); tf={t['child']:t for t in cal['transforms']}
g=yaml.safe_load(open(REPO/'experiments/hardware/cell/grasp.yaml'))
home={'blue':[-1.4774,2.9248,0.9923,-2.0742,1.4423,1.3233],'silver':[1.492,3.359,5.284,2.072,-1.443,-1.302]}
def T(t): M=np.eye(4); M[:3,:3]=R.from_quat(t['rotation_xyzw']).as_matrix(); M[:3,3]=t['translation']; return M
LIM={1:(0.8203,5.4629),2:(0.3316,5.9516)}  # joints 2, 3 (index 1, 2); others continuous
def run(r):
    x=open(REPO/f'experiments/hardware/sessions/2026-11-20_warmup_pose/{r}.urdf').read()
    c=Chain(x,f'oarbot_{r}/base_link',f'oarbot_{r}/j2n6s300_end_effector')
    try: cam=Chain(x,f'oarbot_{r}/base_link',f'oarbot_{r}/camera_base')
    except Exception as e: cam=None; print('camera chain:',e)
    Wb=T(tf[f'oarbot_{r}/base_link']); Eg=T(tf[f'oarbot_{r}/fabric_grip'])
    Rw=Wb[:3,:3]
    for name,q0 in (('home',home[r]),('grasp',g[r])):
        q0=np.array(q0,float); J,Tt=c.jacobian(q0,Eg); s=np.linalg.svd(J,compute_uv=False)
        sp=np.linalg.svd(J[:3],compute_uv=False)
        line=f'{r:6s} {name:5s} grip world {np.round((Wb@Tt)[:3,3],3)}  sigma6 min {s[-1]:.3f} cond {s[0]/s[-1]:.0f}  pos-sigma {np.round(sp,2)}'
        if cam is not None:
            C=cam.fk(q0); print(line, ' cam x(world)', np.round(Rw@C[:3,0],2), 'cam pos', np.round((Wb@C)[:3,3],2))
        else: print(line)
        print('   joint-limit margins j2,j3 (deg):', [round(math.degrees(min(q0[i]-lo,hi-q0[i])),0) for i,(lo,hi) in LIM.items()])
        res={}
        for lab,d in (('+x cam',(1,0,0)),('-x',(-1,0,0)),('+y person',(0,1,0)),('-y robot',(0,-1,0)),('+z up',(0,0,1)),('-z down',(0,0,-1))):
            d=np.array(d,float); q=q0.copy(); goal=(Wb@Tt).copy(); reach=0; why='0.40 m'
            for k in range(1,81):
                tgt=goal[:3,3]+d*0.005*k
                for it in range(30):
                    J,Tc=c.jacobian(q,Eg); Tw=Wb@Tc
                    e=np.r_[Rw.T@(tgt-Tw[:3,3]), Rw.T@R.from_matrix(goal[:3,:3]@Tw[:3,:3].T).as_rotvec()]
                    if np.linalg.norm(e[:3])<1e-4 and np.linalg.norm(e[3:])<1e-3: break
                    lam=0.01; q=q+J.T@np.linalg.solve(J@J.T+lam**2*np.eye(6),e)
                bad=[i for i,(lo,hi) in LIM.items() if not lo<=q[i]<=hi]
                smin=np.linalg.svd(c.jacobian(q,Eg)[0],compute_uv=False)[-1]
                if bad: why=f'joint {bad[0]+1} limit'; break
                if np.linalg.norm(e[:3])>2e-3: why='out of reach'; break
                if smin<0.02: why=f'singular (sigma {smin:.3f})'; break
                reach=0.005*k
            res[lab]=f'{reach*100:4.1f} cm ({why})' if reach<0.4 else '>40 cm'
        for k,v in res.items(): print(f'   {k:10s} {v}')
for r in ('blue','silver'): run(r)
