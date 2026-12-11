#!/usr/bin/env python3
"""Camera-host CPU profile on recorded RGB/mask/raw-depth cases; no ROS nodes or command publishers."""
import argparse
import cProfile
import hashlib
import json
import os
from pathlib import Path
import pstats
import time

import cv2
import numpy as np
from fabric_perception.core import Camera
from sam_observation_core import SparseDepthWorkspace, evidence


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--cycles',type=int,default=8)
    p.add_argument('--components',choices=('default','grana','spaghetti'),default='default')
    p.add_argument('--precomputed-gloves',action='store_true')
    a=p.parse_args();a.out.parent.mkdir(parents=True,exist_ok=True);cv2.setNumThreads(1)
    if a.components!='default':
        algorithm=getattr(cv2,'CCL_'+a.components.upper())
        cv2.connectedComponentsWithStats=lambda image:cv2.connectedComponentsWithStatsWithAlgorithm(image,8,cv2.CV_32S,algorithm)
    meta=json.loads((a.input/'meta.json').read_text());info=meta['camera_info'];settings=meta['settings']
    camera=Camera(info['width'],info['height'],info['k'],info['d'])
    workspace=SparseDepthWorkspace(box=settings['workspace_box_m']);workspace.prepare(camera)
    cases=[]
    gloves=[]
    for c in meta['cases']:
        i=c['index'];T=np.array(c['T_world_rgb'])
        cases.append((cv2.imread(str(a.input/f'{i}_rgb.jpg')),
            cv2.imread(str(a.input/f'{i}_mask.png'),cv2.IMREAD_GRAYSCALE),
            cv2.imread(str(a.input/f'{i}_depth.png'),cv2.IMREAD_UNCHANGED).astype(np.float32)*.001,
            (T[:3,:3],T[:3,3])))
        gloves.append(cv2.inRange(cv2.cvtColor(cases[-1][0],cv2.COLOR_BGR2HSV),
            tuple(settings['glove_hsv_lower']),tuple(settings['glove_hsv_upper'])))
    rows=[];signatures={}
    def run(i):
        bgr,mask,depth,T=cases[i];start=time.perf_counter()
        roi=workspace.mask(depth,mask,camera,T);gate=time.perf_counter()
        result=evidence(None if a.precomputed_gloves else bgr,mask,depth,camera,settings,roi,
            glove_mask=gloves[i] if a.precomputed_gloves else None);done=time.perf_counter()
        sheet,contours,valid,var,pixels,points,fraction=result
        digest=hashlib.sha256(pixels.tobytes()+valid.tobytes()+b''.join(p.tobytes()+w.tobytes() for p,w,_ in contours)).hexdigest()
        signatures[i]=dict(digest=digest,depth_samples=len(pixels),boundary_points=sum(len(p) for p,_,_ in contours),depth_fraction=fraction)
        return dict(case=i,workspace_ms=1000*(gate-start),evidence_ms=1000*(done-gate),total_ms=1000*(done-start))
    for i in range(len(cases)):run(i)
    for _ in range(a.cycles):
        for i in range(len(cases)):rows.append(run(i))
    report=dict(components=a.components,precomputed_gloves=a.precomputed_gloves,
        environment={k:os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},
        samples=len(rows),p50_p95={k:np.percentile([r[k] for r in rows],[50,95]).round(3).tolist()
            for k in ('workspace_ms','evidence_ms','total_ms')},signatures=signatures,rows=rows)
    a.out.write_text(json.dumps(report,indent=2)+'\n')
    profile=cProfile.Profile();profile.runcall(run,1)
    with a.out.with_suffix('.profile.txt').open('w') as f:pstats.Stats(profile,stream=f).sort_stats('cumtime').print_stats(25)
    print(json.dumps({k:v for k,v in report.items() if k!='rows'}),flush=True)


if __name__=='__main__':main()
