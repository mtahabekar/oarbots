#!/usr/bin/env python3
"""Automatic check of SAM's first images (replaces `echo y > <run>/sam/CONFIRM`: the operator is alone and holds the
sheet, 2026-12-09). Runs SAM 2.1 (image predictor, same checkpoint as the tracker) on each fresh first image with the
stored prompts and judges per view:
  - mask found (score >= --min-score)
  - every negative (red) prompt outside the mask
  - mask fills the prompt box (>= --min-fill of the box area): the sheet is up where the prompts expect it
  - little mask outside the box (<= --max-spill of the mask area): not the floor or a wall
Prints one line per view and PASS/FAIL; writes <out>.json and a picture with the masks. Exit 0 = PASS, 1 = FAIL.

  sam_prompt_check.py <initial_dir> <prompts.json> --out <dir>/prompt_check
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

CAMERAS = ('overhead', 'blue_wrist', 'silver_wrist')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('initial', type=Path)
    p.add_argument('prompts', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--checkpoint', default=os.path.join(
        os.environ.get('SAM_DEPS', os.path.expanduser('~/.local/share/fabric_sam2')), 'sam2.1_hiera_tiny.pt'))
    p.add_argument('--min-score', type=float, default=0.90)  # 9 Dec: good first images 0.93-0.98, bad <= 0.86
    p.add_argument('--min-fill', type=float, default=0.30)
    p.add_argument('--max-spill', type=float, default=0.25)
    p.add_argument('--max-positive-off', type=int, default=0, help='green points allowed off the mask (dry runs only)')
    a = p.parse_args()

    import torch
    from sam2.build_sam import build_sam2
    from sam2.sam2_image_predictor import SAM2ImagePredictor
    model = build_sam2('configs/sam2.1/sam2.1_hiera_t.yaml', a.checkpoint, device='cuda', apply_postprocessing=False)
    pred = SAM2ImagePredictor(model)
    prompts = json.loads(a.prompts.read_text())
    result, sheet, ok_all = {}, Image.new('RGB', (1920, 360)), True
    for i, c in enumerate(CAMERAS):
        im = Image.open(a.initial / f'{c}.jpg').convert('RGB')
        q = prompts[c]
        pts, labels = np.array(q['points'], float), np.array(q['labels'], int)
        box = np.array(q['box'], float)
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
            pred.set_image(np.asarray(im))
            masks, scores, _ = pred.predict(point_coords=pts, point_labels=labels, box=box, multimask_output=False)
        m, score = masks[0] > 0, float(scores[0])
        x0, y0, x1, y1 = (int(round(v)) for v in box)
        box_area = max(1, (x1 - x0) * (y1 - y0))
        inside = int(m[y0:y1, x0:x1].sum())
        area = int(m.sum())
        fill, spill = inside / box_area, (area - inside) / max(1, area)
        neg_in = [list(map(int, xy)) for xy, l in zip(pts, labels)
                  if l == 0 and 0 <= int(xy[1]) < m.shape[0] and 0 <= int(xy[0]) < m.shape[1] and m[int(xy[1]), int(xy[0])]]
        pos_out = [list(map(int, xy)) for xy, l in zip(pts, labels)
                   if l == 1 and not (0 <= int(xy[1]) < m.shape[0] and 0 <= int(xy[0]) < m.shape[1] and m[int(xy[1]), int(xy[0])])]
        why = []
        if score < a.min_score: why.append(f'score {score:.2f} < {a.min_score}')
        if neg_in: why.append(f'{len(neg_in)} red point(s) on the mask')
        if len(pos_out) > a.max_positive_off: why.append(f'{len(pos_out)} green point(s) off the mask')
        if fill < a.min_fill: why.append(f'fills {fill:.0%} of the box < {a.min_fill:.0%}')
        if spill > a.max_spill: why.append(f'{spill:.0%} of the mask outside the box > {a.max_spill:.0%}')
        ok = not why
        ok_all &= ok
        result[c] = dict(ok=ok, score=score, fill=fill, spill=spill, negatives_on_mask=neg_in, positives_off_mask=pos_out,
                         why=why)
        print(f'  {c:13s} {"ok  " if ok else "FAIL"} score {score:.2f} fill {fill:.0%} spill {spill:.0%}'
              + (f'  ({"; ".join(why)})' if why else ''), flush=True)
        over = np.asarray(im).copy()
        over[m] = (0.5 * over[m] + 0.5 * np.array([0, 160, 255])).astype(np.uint8)
        pim = Image.fromarray(over); d = ImageDraw.Draw(pim)
        d.rectangle(q['box'], outline=(255, 255, 0) if ok else (255, 0, 0), width=8)
        for (x, y), l in zip(q['points'], q['labels']):
            d.ellipse((x - 18, y - 18, x + 18, y + 18), fill=(0, 255, 0) if l else (255, 0, 0))
        sheet.paste(pim.resize((640, 360)), (i * 640, 0))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(f'{a.out}.jpg')
    Path(f'{a.out}.json').write_text(json.dumps(dict(ok=ok_all, views=result, thresholds=dict(
        min_score=a.min_score, min_fill=a.min_fill, max_spill=a.max_spill)), indent=1))
    print('PROMPT CHECK ' + ('PASS' if ok_all else 'FAIL'), flush=True)
    sys.exit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
