import sys, math, numpy as np, json, yaml
sys.argv=['x']; exec(open('search.py').read().split("mode=sys.argv")[0])
g=yaml.safe_load(open(REPO/'experiments/hardware/cell/grasp.yaml')); new=json.load(open('new_pose.json'))
cap=np.radians([36,36,36,48,48,48])
for r in ('blue','silver'):
    x=open(REPO/f'experiments/hardware/sessions/2026-11-20_warmup_pose/{r}.urdf').read()
    globals()['c']=Chain(x,f'oarbot_{r}/base_link',f'oarbot_{r}/j2n6s300_end_effector'); globals()['Eg']=T(tf[f'oarbot_{r}/fabric_grip'])
    for name,q in (('new',new[r]['q']),('grasp',g[r])):
        J,_=c.jacobian(np.array(q),Eg); Jp=np.linalg.pinv(J); sp=[]
        for th in np.linspace(0,2*math.pi,72,endpoint=False):
            for ph in (-60,-30,0,30,60):
                d=np.array([math.cos(th)*math.cos(math.radians(ph)),math.sin(th)*math.cos(math.radians(ph)),math.sin(math.radians(ph))])
                qd=Jp@np.r_[d,0,0,0]; sp.append(1/np.max(np.abs(qd)/cap))
        sp=np.array(sp); print(f'{r:6s} {name:5s} grip speed at the joint cap: worst {sp.min()*100:.1f} cm/s, median {np.median(sp)*100:.1f} cm/s (bridge max 15)')
