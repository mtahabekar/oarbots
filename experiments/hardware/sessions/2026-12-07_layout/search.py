"""Start poses in Kinova Home's arm configuration: grip offset from Home's grip (base frame) and tool pitch down.
Reach per base-frame direction with the bridge's law (position + held orientation), joint limits j2/j3, sigma>0.02."""
import sys, math, itertools, numpy as np, yaml, json
from pathlib import Path
from scipy.spatial.transform import Rotation as R
REPO=Path('/home/taha/ros2_colcon_ws/src/oarbots'); sys.path.insert(0,str(REPO/'src/oarbot_runtime'))
from oarbot_runtime.arm_kinematics import Chain
cal=yaml.safe_load(open(REPO/'experiments/hardware/cell/calibration.yaml')); tf={t['child']:t for t in cal['transforms']}
def T(t): M=np.eye(4); M[:3,:3]=R.from_quat(t['rotation_xyzw']).as_matrix(); M[:3,3]=t['translation']; return M
x=open(REPO/'experiments/hardware/sessions/2026-11-20_warmup_pose/blue.urdf').read()
c=Chain(x,'oarbot_blue/base_link','oarbot_blue/j2n6s300_end_effector'); Eg=T(tf['oarbot_blue/fabric_grip'])
LIM={1:(0.8203,5.4629),2:(0.3316,5.9516)}
HOME=np.array([-1.4774,2.9248,0.9923,-2.0742,1.4423,1.3233])
def ik(q,goal,iters=60):
    for _ in range(iters):
        J,Tc=c.jacobian(q,Eg)
        e=np.r_[goal[:3,3]-Tc[:3,3], R.from_matrix(goal[:3,:3]@Tc[:3,:3].T).as_rotvec()]
        if np.linalg.norm(e[:3])<1e-4 and np.linalg.norm(e[3:])<1e-3: return q,True
        q=q+J.T@np.linalg.solve(J@J.T+1e-4*np.eye(6),e)
    return q,False
def ok(q): return all(lo<=q[i]<=hi for i,(lo,hi) in LIM.items()) and np.linalg.svd(c.jacobian(q,Eg)[0],compute_uv=False)[-1]>=0.02
def reach(q0,d,maxr=0.30,step=0.01):
    T0=c.fk(q0,Eg); q=q0.copy()
    for k in range(1,int(maxr/step)+1):
        g=T0.copy(); g[:3,3]+=d*step*k; q,conv=ik(q,g,30)
        if not conv or not ok(q): return step*(k-1)
    return maxr
# base frame: x forward (toward the person), y left. Blue: its Home grip is at -y (toward Silver).
DIRS={'fwd':(1,0,0),'back':(-1,0,0),'in(+-y to partner)':(0,-1,0),'out':(0,1,0),'up':(0,0,1),'down':(0,0,-1),
      'fwd-in':(.707,-.707,0),'fwd-out':(.707,.707,0),'back-in':(-.707,-.707,0),'back-out':(-.707,.707,0)}
Th=c.fk(HOME,Eg)
def candidate(dx,dy,dz,pitch):
    g=Th.copy(); g[:3,3]+=[dx,dy,dz]
    z=Th[:3,2]; axis=np.cross(z,[0,0,1]); axis/=np.linalg.norm(axis)   # pitch the tool down about the horizontal axis
    g[:3,:3]=R.from_rotvec(-axis*math.radians(pitch)).as_matrix()@Th[:3,:3]
    q,conv=ik(HOME.copy(),g,200)
    if not conv or not ok(q): return None
    r={k:reach(q,np.array(v,float)) for k,v in DIRS.items()}
    return dict(dx=dx,dy=dy,dz=dz,pitch=pitch,q=q.tolist(),joint_move_deg=float(np.degrees(np.max(np.abs(q-HOME)))),
                sigma=float(np.linalg.svd(c.jacobian(q,Eg)[0],compute_uv=False)[-1]),grip=c.fk(q,Eg)[:3,3].tolist(),reach=r,
                min_reach=min(r.values()))
mode=sys.argv[1] if len(sys.argv)>1 else 'search'
out=[]
if mode=='home': print(json.dumps(candidate(0,0,0,0),indent=1)); sys.exit()
for dx,dy,dz,p in itertools.product([0,.05,.10,.15],[-.05,0,.05,.10,.15],[-.15,-.10,-.05,0],[0,20,40]):
    r=candidate(dx,dy,dz,p)
    if r: out.append(r)
out.sort(key=lambda r:(-r['min_reach'],r['joint_move_deg']))
json.dump(out,open('/media/taha/ExtermeLinux/claude-1000/hw2_layout/search.json','w'),indent=1)
for r in out[:15]: print(f"d=({r['dx']:+.2f},{r['dy']:+.2f},{r['dz']:+.2f}) pitch {r['pitch']:2d}  move {r['joint_move_deg']:5.1f} deg sigma {r['sigma']:.3f}  min reach {r['min_reach']*100:.0f} cm  "+' '.join(f"{k.split('(')[0]}:{v*100:.0f}" for k,v in r['reach'].items()))
