import sys, math, numpy as np, yaml, json
sys.argv=['x','none']; exec(open('search.py').read().split("mode=sys.argv")[0])
from pathlib import Path
HOMES={'blue':np.array([-1.4774,2.9248,0.9923,-2.0742,1.4423,1.3233]),'silver':np.array([1.4920,3.3590,5.2840,2.0720,-1.4430,-1.3020])}
g=yaml.safe_load(open(REPO/'experiments/hardware/cell/grasp.yaml'))
res={}
for r in ('blue','silver'):
    x=open(REPO/f'experiments/hardware/sessions/2026-11-20_warmup_pose/{r}.urdf').read()
    globals()['c']=Chain(x,f'oarbot_{r}/base_link',f'oarbot_{r}/j2n6s300_end_effector'); globals()['Eg']=T(tf[f'oarbot_{r}/fabric_grip'])
    cam=Chain(x,f'oarbot_{r}/base_link',f'oarbot_{r}/camera_base')
    H=HOMES[r]; Th=c.fk(H,Eg); s=-1 if r=='blue' else 1   # partner side in base y
    gl=Th.copy(); gl[:3,3]+=[0.05,0.05*s,-0.15]
    z=Th[:3,2]; ax=np.cross(z,[0,0,1]); ax/=np.linalg.norm(ax); gl[:3,:3]=R.from_rotvec(-ax*math.radians(20)).as_matrix()@Th[:3,:3]
    q,conv=ik(H.copy(),gl,300); assert conv and ok(q)
    for name,qq in (('new',q),('grasp',np.array(g[r]))):
        P=c.fk(qq,Eg)[:3,3]; C=cam.fk(qq)
        rr={k:reach(qq,np.array(v,float)*np.array([1,1 if r=='blue' else -1,1]) if 'in' in k or 'out' in k else np.array(v,float),0.40) for k,v in DIRS.items()}
        print(f"{r:6s} {name:5s} q {np.round(qq,3).tolist()} max joint move from Home {np.degrees(np.max(np.abs(qq-H))):.0f} deg")
        print(f"       grip in base {np.round(P,3)}  sigma {np.linalg.svd(c.jacobian(qq,Eg)[0],compute_uv=False)[-1]:.3f}  camera axis (base) {np.round(C[:3,0],2)} down {math.degrees(math.asin(-C[2,0])):.0f} deg")
        print('       reach cm', {k.split('(')[0]:round(v*100) for k,v in rr.items()})
    res[r]=dict(q=q.tolist(),grip_base=c.fk(q,Eg)[:3,3].tolist())
json.dump(res,open('new_pose.json','w'),indent=1)
