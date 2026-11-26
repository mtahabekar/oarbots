#!/usr/bin/env python3
"""A1. Contact confirmation (docs/fabric-analysis-procedure.md §8 A1): was depth inside the obstacle prism (M2) contact?

`fabric_run.sh paper a1 <step>`:
  extract   sample flagged frames (M2: >= 3 depth points inside the prism, commanded window) and as many controls
            (no point inside, real clearance below 5 cm) from the same runs; export the nearest overhead preview image
            (within 0.2 s) as an enlarged crop around the projected obstacle with the full frame for context, no
            overlays; anonymise and shuffle. Images and the key in WORK/a1 (blind), the label form in results/paper/a1.
  silver    independent check: Silver's wrist camera (never used by the estimator or the twin) projected onto the
            obstacle: its quality-gated depth points inside the prism near each sampled frame
  score     join labels.csv with the key: confusion matrix of M2 against the visual label, contact per run
  sheet     contact sheets (12 crops per page) for labelling, anonymised ids only

Labels: contact / no_contact / cannot_tell. The labeller sees only the anonymised images.
"""
import argparse
import csv
import json
import random
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a1'
WORK = catalog.WORK / 'a1'
INSIDE_MIN = 3            # M2: depth points inside the prism
CONTROL_CLEAR = .05       # controls: real clearance below this, nothing inside
MAX_DT = .2               # nearest preview image within this
CROP_PAD_PX, CROP_SCALE = 45, 4


def flagged_runs():
    """Closed-loop runs (kept) with overhead previews: every one is checked for M2 > 0 or M21."""
    return [r for r in catalog.closed_loop() if (r.data / 'bag/bag_0.mcap').exists()]


def episodes(t, mask, gap):
    idx = np.flatnonzero(mask)
    if not len(idx):
        return []
    out, cur = [], [idx[0]]
    for i in idx[1:]:
        if t[i] - t[cur[-1]] <= gap:
            cur.append(i)
        else:
            out.append(cur)
            cur = [i]
    out.append(cur)
    return out


def twin_contact(run, t):
    """M21 at each time: the nearest twin status record (within 1 s) reports a virtual collision."""
    s = hwdata.status_log(run, keys=('virtual_collision',))
    if not len(s['t']):
        return np.zeros(len(t), bool)
    i, ok = metrics.nearest(s['t'], t, 1.)
    return ok & (np.nan_to_num(s['virtual_collision'][i]) > .5)


def sample(run, rng, per_episode, max_flagged):
    fr = metrics.frames(run)
    cm = fr['window'] & np.isfinite(fr['real_clear'])
    ins = np.nan_to_num(fr['inside_n'])
    flag = cm & (ins >= INSIDE_MIN)
    m21 = twin_contact(run, fr['t'])
    eps = episodes(fr['t'], flag, metrics.P.merge_gap)
    # one peak frame (most points inside) per episode, episodes in random order up to max_flagged; then further
    # random frames of the same episodes up to per_episode each, while room is left
    order = rng.sample(range(len(eps)), len(eps))
    peaks, extras = [], []
    for k in order:
        e = np.array(eps[k])
        peak = int(e[np.argmax(ins[e])])
        peaks.append(peak)
        rest = [int(i) for i in e if i != peak]
        extras += rng.sample(rest, min(per_episode - 1, len(rest)))
    flagged = (peaks + extras)[:max_flagged]
    chosen = [(i, 'flagged') for i in flagged]
    # twin contact without depth inside: a separate stratum (at most 3 per run)
    m21_only = np.flatnonzero(cm & m21 & (ins < INSIDE_MIN))
    chosen += [(int(i), 'twin_contact_only') for i in rng.sample(list(m21_only), min(3, len(m21_only)))]
    # controls: nothing inside, real clearance below 5 cm, at least 1 s from any flagged frame
    ft = fr['t'][flag]
    far = np.array([not len(ft) or np.min(np.abs(ft - x)) > 1. for x in fr['t']])
    ctrl = np.flatnonzero(cm & (ins == 0) & (fr['real_clear'] < CONTROL_CLEAR) & far & ~m21)
    n_ctrl = sum(1 for _, s in chosen if s == 'flagged')
    chosen += [(int(i), 'control') for i in rng.sample(list(ctrl), min(n_ctrl, len(ctrl)))]
    return fr, chosen, dict(run=run.id, label=run.label, frames_window=int(cm.sum()), flagged_frames=int(flag.sum()),
                            flagged_episodes=len(eps), m21_frames=int((cm & m21).sum()), controls_available=int(len(ctrl)))


def crop_box(run):
    o = hwdata.obstacle(run)
    fp, top = np.array(o['prism']['footprint'], float), float(o['prism']['top'])
    P = np.vstack([np.c_[fp, np.zeros(len(fp))], np.c_[fp, np.full(len(fp), top)]])
    px = hwdata.project(run, P)
    (x0, y0), (x1, y1) = np.nanmin(px, 0) - CROP_PAD_PX, np.nanmax(px, 0) + CROP_PAD_PX
    return int(max(x0, 0)), int(max(y0, 0)), int(min(x1, 640)), int(min(y1, 360))


def compose(img, box):
    from PIL import Image
    full = Image.fromarray(img)
    crop = full.crop(box)
    crop = crop.resize((crop.width * CROP_SCALE, crop.height * CROP_SCALE), Image.LANCZOS)
    ctx = full.resize((320, 180), Image.LANCZOS)
    canvas = Image.new('RGB', (crop.width + 330, max(crop.height, 190)), (252, 252, 251))
    canvas.paste(crop, (0, 0))
    canvas.paste(ctx, (crop.width + 10, 5))
    return canvas


def extract(a):
    rng = random.Random(a.seed)
    (WORK / 'images').mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    key, per_run = [], []
    for run in flagged_runs():
        fr, chosen, info = sample(run, rng, a.per_episode, a.max_flagged)
        per_run.append(info)
        if not chosen:
            print(f'{run.id}: nothing flagged, no controls', flush=True)
            continue
        box = crop_box(run)
        imgs = hwdata.preview_images(run, fr['t'][[i for i, _ in chosen]], MAX_DT)
        for (j, stratum), (img, st) in zip(chosen, imgs):
            key.append(dict(run=run.id, label=run.label, cbf='on' if run.cbf else 'off', obstacle=run.obstacle,
                            t=round(float(fr['t'][j]), 3), image_t=None if img is None else round(float(st), 3),
                            stratum=stratum, inside_n=int(np.nan_to_num(fr['inside_n'][j])),
                            real_clear_m=round(float(fr['real_clear'][j]), 4),
                            twin_clear_m=round(float(fr['twin_clear'][j]), 4), _img=img, _box=box))
        print(f"{run.id} {run.label}: {info['flagged_frames']} flagged frames in {info['flagged_episodes']} episodes; "
              f"sampled {sum(s == 'flagged' for _, s in chosen)} flagged, {sum(s == 'control' for _, s in chosen)} "
              f"controls, {sum(s == 'twin_contact_only' for _, s in chosen)} twin-contact-only", flush=True)
    key = [k for k in key if k['_img'] is not None]
    rng.shuffle(key)
    for n, k in enumerate(key):
        k['id'] = f'c{n:03d}'
        compose(k.pop('_img'), k.pop('_box')).save(WORK / 'images' / f"{k['id']}.png")
    cols = ['id', 'run', 'label', 'cbf', 'obstacle', 't', 'image_t', 'stratum', 'inside_n', 'real_clear_m', 'twin_clear_m']
    with open(WORK / 'key.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        w.writerows(key)
    labels = OUT / 'labels.csv'
    if labels.exists() and not a.force:
        print(f'{labels} exists (labels kept; --force to reset)')
    else:
        with open(labels, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['id', 'label', 'labeller', 'note'])
            w.writerows([[k['id'], '', '', ''] for k in key])
    with open(OUT / 'flagged_by_run.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(per_run[0]))
        w.writeheader()
        w.writerows(per_run)
    write_provenance(OUT, step='a1 extract', params=dict(seed=a.seed, per_episode=a.per_episode, max_flagged=a.max_flagged,
                     inside_min=INSIDE_MIN, control_clear_m=CONTROL_CLEAR, max_dt_s=MAX_DT, merge_gap_s=metrics.P.merge_gap),
                     runs=flagged_runs())
    print(f"{len(key)} images ({sum(k['stratum'] == 'flagged' for k in key)} flagged, "
          f"{sum(k['stratum'] == 'control' for k in key)} controls) in {WORK / 'images'}; key {WORK / 'key.csv'}; "
          f'label form {labels}')


def sheet(a):
    from PIL import Image, ImageDraw
    ids = sorted(p.stem for p in (WORK / 'images').glob('c*.png'))
    (WORK / 'sheets').mkdir(exist_ok=True)
    per, cols, tw = 12, 3, 420
    for s in range(0, len(ids), per):
        tiles = []
        for i in ids[s:s + per]:
            im = Image.open(WORK / 'images' / f'{i}.png')
            crop = im.crop((0, 0, im.width - 330, im.height))      # the enlarged crop only (no context frame)
            tiles.append(crop.resize((tw, int(crop.height * tw / crop.width)), Image.LANCZOS))
        h = max(t.height for t in tiles) + 18
        page = Image.new('RGB', (cols * (tw + 8), ((len(tiles) + cols - 1) // cols) * h), (255, 255, 255))
        d = ImageDraw.Draw(page)
        for k, (i, t) in enumerate(zip(ids[s:s + per], tiles)):
            x, y = (k % cols) * (tw + 8), (k // cols) * h
            page.paste(t, (x, y + 18))
            d.text((x + 4, y + 3), i, fill=(0, 0, 0))
        page.save(WORK / 'sheets' / f'sheet_{s // per:02d}.jpg', quality=88)
    print(f'{(len(ids) + per - 1) // per} sheets in {WORK / "sheets"}')


# ------------------------------------------------------------------------------------------------ Silver's camera
def silver_depth(run):
    """Silver wrist camera's quality-gated depth points in the world frame (cached): t, counts, points; the same
    selection as the twin's recorder applies to the cameras it used. TF from the bag (tf2 buffer)."""
    cache = hwdata.cache_dir(run) / 'silver_depth.npz'
    if cache.exists():
        d = dict(np.load(cache))
        d['offsets'] = np.r_[0, np.cumsum(d['counts'])]
        return d
    import rclpy.duration
    import rclpy.time
    from tf2_ros import Buffer
    buf = Buffer(cache_time=rclpy.duration.Duration(seconds=3600))
    pending = []
    for topic, m, ts in hwdata.bag_reader(run, ('/tf', '/tf_static', '/oarbot_silver/azure_kinect/fabric/observations')):
        if topic == '/tf':
            for x in m.transforms:
                buf.set_transform(x, 'bag')
        elif topic == '/tf_static':
            for x in m.transforms:
                buf.set_transform_static(x, 'bag')
        elif m.depth_source == 'raw_registered_quality_gated' and m.depth:
            pts = np.array([[d.position.x, d.position.y, d.position.z] for d in m.depth if d.quality > 0], np.float32)
            if len(pts):
                pending.append((m.header.frame_id, m.header.stamp, pts))
    stamps, counts, points = [], [], []
    for frame, st, pts in pending:
        try:
            tr = buf.lookup_transform('world', frame, rclpy.time.Time.from_msg(st)).transform
        except Exception:   # noqa: BLE001  (extrapolation / missing link: skip the frame)
            continue
        q, p = tr.rotation, tr.translation
        R = hwdata._quat_matrix(q.x, q.y, q.z, q.w)
        stamps.append(st.sec + st.nanosec * 1e-9)
        counts.append(len(pts))
        points.append(pts.astype(float) @ R.T + [p.x, p.y, p.z])
    out = dict(t=np.array(stamps), counts=np.array(counts, int),
               points=np.concatenate(points).astype(np.float32) if points else np.zeros((0, 3), np.float32))
    np.savez(cache, **out)
    out['offsets'] = np.r_[0, np.cumsum(out['counts'])]
    return out


def silver(a):
    key = list(csv.DictReader(open(WORK / 'key.csv')))
    rows = []
    for rid in sorted({k['run'] for k in key}):
        run = catalog.BY_ID[rid]
        sd = silver_depth(run)
        o = hwdata.obstacle(run)
        fp, top = np.array(o['prism']['footprint'], float), float(o['prism']['top'])
        n_frames = len(sd['t'])
        for k in (k for k in key if k['run'] == rid):
            t = float(k['t'])
            near = np.flatnonzero(np.abs(sd['t'] - t) <= .25) if n_frames else []
            inside, clear = None, None
            if len(near):
                j = near[np.argmin(np.abs(sd['t'][near] - t))]
                p = sd['points'][sd['offsets'][j]:sd['offsets'][j + 1]].astype(float)
                if len(p):
                    inside = int((hwdata.inside_polygon(p[:, :2], fp) & (p[:, 2] < top)).sum())
                    d = hwdata.capsule_distance(p, o['capsule'])
                    clear = float(np.sort(d)[min(2, len(d) - 1)])
            rows.append(dict(id=k['id'], run=rid, stratum=k['stratum'], inside_n=k['inside_n'], silver_frames_in_run=n_frames,
                             silver_inside_n=inside, silver_clear_m=None if clear is None else round(clear, 4)))
        print(f'{rid}: Silver wrist frames {n_frames}', flush=True)
    with open(OUT / 'silver_check.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    have = [r for r in rows if r['silver_inside_n'] is not None]
    for s in ('flagged', 'control', 'twin_contact_only'):
        sel = [r for r in have if r['stratum'] == s]
        if sel:
            print(f"{s}: {len(sel)} with a Silver frame within 0.25 s; Silver depth inside the prism (>= {INSIDE_MIN}) in "
                  f"{sum(r['silver_inside_n'] >= INSIDE_MIN for r in sel)}")
    write_provenance(OUT, step='a1 silver', params=dict(max_dt_s=.25, inside_min=INSIDE_MIN))


def score(a):
    key = {k['id']: k for k in csv.DictReader(open(WORK / 'key.csv'))}
    labels = [r for r in csv.DictReader(open(OUT / 'labels.csv')) if r['label'].strip()]
    if not labels:
        sys.exit(f'no labels in {OUT / "labels.csv"}')
    silver_rows = {r['id']: r for r in csv.DictReader(open(OUT / 'silver_check.csv'))} if (OUT / 'silver_check.csv').exists() else {}
    cats = ['contact', 'no_contact', 'cannot_tell']
    strata = ['flagged', 'control', 'twin_contact_only']
    conf = {s: {c: 0 for c in cats} for s in strata}
    merged = []
    for r in labels:
        k = key[r['id']]
        lab = r['label'].strip()
        conf[k['stratum']][lab] += 1
        merged.append({**k, 'visual': lab, 'labeller': r['labeller'], 'note': r['note'],
                       'silver_inside_n': (silver_rows.get(r['id']) or {}).get('silver_inside_n', '')})
    with open(OUT / 'confusion.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['stratum (M2)'] + cats + ['n'])
        for s in strata:
            w.writerow([s] + [conf[s][c] for c in cats] + [sum(conf[s].values())])
    decided = [m for m in merged if m['visual'] != 'cannot_tell' and m['stratum'] in ('flagged', 'control')]
    tp = sum(m['stratum'] == 'flagged' and m['visual'] == 'contact' for m in decided)
    fp = sum(m['stratum'] == 'flagged' and m['visual'] == 'no_contact' for m in decided)
    fn = sum(m['stratum'] == 'control' and m['visual'] == 'contact' for m in decided)
    tn = sum(m['stratum'] == 'control' and m['visual'] == 'no_contact' for m in decided)
    summary = dict(population_accuracy_estimable=False, sampling='case-control flagged/control selection; decidable subset', labels_provisional=all('claude' in m['labeller'].lower() for m in merged), labelled=len(merged), decided=len(decided), tp=tp, fp=fp, fn=fn, tn=tn,
                   decidable_sample_precision=tp / max(tp + fp, 1), decidable_sample_recall=tp / max(tp + fn, 1),
                   agreement=(tp + tn) / max(len(decided), 1),
                   labellers=sorted({m['labeller'] for m in merged}))
    by_run = {}
    for m in merged:
        b = by_run.setdefault(m['run'], dict(run=m['run'], label=m['label'], labelled=0, flagged_contact=0,
                                             flagged_no_contact=0, flagged_cannot_tell=0, control_contact=0))
        b['labelled'] += 1
        if m['stratum'] == 'flagged':
            b[f"flagged_{m['visual']}"] += 1
        elif m['stratum'] == 'control' and m['visual'] == 'contact':
            b['control_contact'] += 1
    with open(OUT / 'contact_by_run.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(next(iter(by_run.values()))))
        w.writeheader()
        w.writerows(sorted(by_run.values(), key=lambda x: x['run']))
    with open(OUT / 'labels_joined.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(merged[0]))
        w.writeheader()
        w.writerows(merged)
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    for s in strata:
        print(s, conf[s])
    write_provenance(OUT, step='a1 score', inputs=[OUT / 'labels.csv', WORK / 'key.csv'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['extract', 'silver', 'score', 'sheet'])
    ap.add_argument('--seed', type=int, default=20261125)
    ap.add_argument('--per-episode', type=int, default=2, help='flagged frames per episode (the peak plus random ones)')
    ap.add_argument('--max-flagged', type=int, default=12, help='flagged frames per run at most')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(extract=extract, silver=silver, score=score, sheet=sheet)[a.step](a)


if __name__ == '__main__':
    main()
