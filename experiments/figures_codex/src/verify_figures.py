"""Numerical and export checks for this specific scientific figure collection."""
from pathlib import Path
import csv
import hashlib
import json
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
D=ROOT/'data'
J=lambda n:json.loads((D/f'{n}.json').read_text())
checks=[]


def check(label,condition):
    if not bool(condition):raise AssertionError(label)
    checks.append(label)


def overload(r):
    return r['peak_force']>22 or r['peak_extension']>2.2 or r['peak_shear']>.22


manifest=json.loads((ROOT/'manifest.json').read_text())
check('12 figures, exactly five main figures',len(manifest)==12 and sum(e['role']=='main' for e in manifest)==5)
for e in manifest:
    name=e['name']
    for ext in ['pdf','svg','png']:
        f=ROOT/f'figures/{name}.{ext}'
        check(f'{name}: {ext} exists',f.is_file() and f.stat().st_size>1000)
    ET.parse(ROOT/f'figures/{name}.svg')
    check(f'{name}: valid SVG',True)
    im=Image.open(ROOT/f'figures/{name}.png')
    check(f'{name}: 600 dpi image dimensions',all(abs(a-600*b)<2 for a,b in zip(im.size,e['inches'])))
    info=subprocess.check_output(['pdfinfo',str(ROOT/f'figures/{name}.pdf')],text=True)
    check(f'{name}: one PDF page','Pages:           1\n' in info)
    fonts=subprocess.check_output(['pdffonts',str(ROOT/f'figures/{name}.pdf')],text=True)
    check(f'{name}: embedded TrueType text','TrueType' in fonts and 'Type 3' not in fonts and 'no  no' not in fonts)

matched=J('matched')['matched'];hands=J('hands')['carries']
check('nine carries per hardware condition',all(sum(r['on']==c for r in hands)==9 for c in [False,True]))
check('hardware headline agrees with final v8c',round(100*matched['off'],1)==12.8 and round(100*matched['on'],1)==2.5)
check('matched collision difference CI agrees with v8c',np.allclose(np.round(np.array(matched['difference_ci'])*100,1),[6.4,13.6]))
trajectories=J('conflict_trajectories');repeat=J('conflict_repeat')
for v in ['no_force_strain','dist_qp_00','equal_priority','clearance_first','filter']:
    rows=trajectories[v]
    check(f'{v}: 25 unique motions in each execution',all(len({r['motion'] for r in rows if r['repeat']==k})==25 for k in [0,1]))
    for k in [0,1]:
        rr=[r for r in rows if r['repeat']==k]
        check(f'{v}: execution {k+1} overload count',sum(overload(r) for r in rr)==repeat[v][f'run{k+1}']['over10'])
        check(f'{v}: execution {k+1} collision count',sum(r['min_clearance']<0 for r in rr)==repeat[v][f'run{k+1}']['collide'])
check('proposed: 7-8 conflict overloads',sorted(sum(overload(r) for r in trajectories['filter'] if r['repeat']==k) for k in [0,1])==[7,8])

r2d=J('r2d_summary');pairs=[]
for g in ['matched_A','matched_S','fine_A','fine_S']:
    for c in ['s','b','sb']:
        r=r2d[f'{g}_{c}_sag'];pairs.extend(zip(r['val_mean_mm_distorted'],r['val_mean_mm_fitted']))
        for parameter,truth_start in [('stretch',.1),('bend',10)]:
            if ('s' if parameter=='stretch' else 'b') in c:
                check(f'{g}/{c}: distorted {parameter} closer to truth',all(abs(np.log10(x))<abs(np.log10(truth_start)) for x in r[f'fitted_{parameter}_rel_true']))
pairs=np.array(pairs)
check('24/24 distorted starts improve',pairs.shape==(24,2) and np.all(pairs[:,1]<pairs[:,0]))
check('identification medians match v8c',np.allclose(np.round(np.median(pairs,axis=0),1),[4.9,1.7]))
for name,left,right,count in [('correction','free_rms_tanh50_mm','corrected_rms_tanh50_mm',46),
                              ('withheld','free_silver_rms_tanh50_mm','corrected_silver_rms_tanh50_mm',20)]:
    rows=list(csv.DictReader((D/f'{name}.csv').open()))
    check(f'{name}: improved carry count',sum(float(r[right])<float(r[left]) for r in rows)==count)

recorded,control=J('recorded'),J('recorded_control')
for scale in ['0.3','1','3']:
    for method in ['clear','clear_span_in','force_c20_t10']:
        key=method if scale=='1' else f'{method}@s{scale}'
        check(f'{method}/{scale}: corrected comparison is current',np.isclose(recorded[f'{method}|{scale}']['over10'],control['share'][key]['over10']))
    check(f'{scale}: force violation at most 1.3%',recorded[f'force_c20_t10|{scale}']['over10']<1.3)
for scale,wrong in [('x0.3',21),('x0.1',49)]:
    data=J('soft')[scale]
    check(f'{scale}: incorrect model loses desired clearance',np.sum(np.asarray(data['filter_model1'])[:,2]<5)==wrong)
    check(f'{scale}: correct model retains desired clearance',np.sum(np.asarray(data['filter'])[:,2]<5)==0)
check('input-driven median clearance error = 0.75 cm',round(J('predictor')['clear']['coarse7']['inp'][-1][1],2)==.75)
check('accurate-start control is actually accurate',J('r2_summary')['matched_A_nogrips']['true_stretch']==1 and J('r2_summary')['matched_A_nogrips']['true_bend']==1)
for relative,digest in json.loads((ROOT/'output_sha256.json').read_text()).items():
    check(f'{relative}: output checksum',hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()==digest)
summary=dict(status='PASS',checks=len(checks),passed=checks,
    hardware_matched_percent={k:100*matched[k] for k in ['off','on','difference']},
    identification_median_mm=np.median(pairs,axis=0).tolist(),
    scope='Frozen data and export verification; visual PDF review is separate.')
(ROOT/'validation.json').write_text(json.dumps(summary,indent=2))
print(f'PASS: {len(checks)} numerical, provenance, and export checks.')
