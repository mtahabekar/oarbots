import json,sys
from collections import Counter
from pathlib import Path
import numpy as np
from PIL import Image

p=Path(sys.argv[1]);report=json.loads((p/'tracking/report.json').read_text());start,end=report['started'],report['ended']
rows=[json.loads(l) for l in (p/'tracking/ros.jsonl').read_text().splitlines()]
rows=[r for r in rows if start<=r['time']<=end]
summary=dict(started=start,ended=end,seconds=end-start,safety_events=report['events'],cameras={})
for c in ('overhead','blue_wrist','silver_wrist'):
    f=p/f'adapter_{c}.jsonl'
    observations=[json.loads(l) for l in f.read_text().splitlines()] if f.exists() else []
    sf=p/f'adapter_{c}.summary.json'
    counters=json.loads(sf.read_text()) if sf.exists() else {}
    rf=p/f'adapter_{c}.rejected.jsonl'
    rejected=[json.loads(l) for l in rf.read_text().splitlines()] if rf.exists() else []
    entry=dict(masks=report[c]['frames'],mask_hz=report[c]['hz'],empty=report[c]['empty'],
        mask_age_p50_p95_p99=report[c]['published_age_ms_p50_p95_p99'],
        accepted_observations=len(observations),observation_hz=len(observations)/(end-start),
        acceptance_fraction=len(observations)/report[c]['frames'],rejection_counts=counters)
    for key in ('publication_age_ms','depth_samples','boundary_points','depth_fraction'):
        entry[key+'_p50_p95']=np.percentile([r[key] for r in observations],[50,95]).round(3).tolist() if observations else []
    for key in ('completed_age_ms','mask_arrival_age_ms'):
        values=[r[key] for r in rejected if key in r]
        entry['rejected_'+key+'_p50_p95']=np.percentile(values,[50,95]).round(3).tolist() if values else []
    summary['cameras'][c]=entry
for topic,name,metrics in [('/fabric/twin/status','twin',('frame','skipped_frames','stale_grip_frames','frame_ms_p95','cbf_ms_p95','lag_sec')),('/fabric/estimator_status','estimator',('capture_to_analysis_ms',))]:
    ss=[s for r in rows if r['topic']==topic for s in r['status']]
    value=dict(samples=len(ss),messages=dict(Counter(s['message'] for s in ss)),metrics={})
    for key in metrics:
        xs=[float(s['values'][key]) for s in ss if key in s['values']]
        if xs:value['metrics'][key]=dict(first=xs[0],last=xs[-1],max=max(xs),p50_p95=np.percentile(xs,[50,95]).tolist())
    if name=='twin':value['commands_enabled']=sorted(set(s['values']['commands_enabled'] for s in ss))
    else:
        stamps=[int(s['values']['measurement_ns']) for s in ss]
        value['distinct_positive_measurement_stamps']=len(set(n for n in stamps if n>0))
        value['diagnostic_levels']=dict(Counter(s['level'] for s in ss))
    summary[name]=value
summary['guards']={}
for robot in ('blue','silver'):
    for part in ('command_guard','fabric_cbf_bridge'):
        ss=[s for r in rows if r['topic']==f'/oarbot_{robot}/diagnostics' for s in r['status'] if s['name'].endswith(part)]
        summary['guards'][robot+'_'+part]=dict(samples=len(ss),messages=sorted(set(s['message'] for s in ss)))
(p/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
out=Image.new('RGB',(2560,1080))
for i,c in enumerate(('overhead','blue_wrist','silver_wrist')):
    images=sorted((p/'tracking').glob(c+'_*.jpg'))
    for j,index in enumerate((1,4,8,11)):
        out.paste(Image.open(images[min(index,len(images)-1)]),(j*640,i*360))
out.save(p/'contact.jpg',quality=92)
print(json.dumps(summary,indent=2))
