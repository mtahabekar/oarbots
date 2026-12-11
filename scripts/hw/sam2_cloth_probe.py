#!/usr/bin/env python3
"""Offline prompted SAM 2 image probe. Saves candidate masks, not a validated perception model.

Use an isolated inference environment with the official sam2 package on PYTHONPATH.
    sam2_cloth_probe.py CAPTURE --checkpoint MODEL.pt --prompts prompts.json --out OUTPUT
Prompt JSON maps camera names to raw-RGB `points`, binary `labels`, and optional xyxy `box`.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image, ImageDraw
import torch

from sam2.build_sam import build_sam2
from sam2.sam2_image_predictor import SAM2ImagePredictor


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--prompts', type=Path, required=True)
    parser.add_argument('--config', default='configs/sam2.1/sam2.1_hiera_t.yaml')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    prompts = json.loads(args.prompts.read_text())
    predictor = SAM2ImagePredictor(build_sam2(args.config, str(args.checkpoint), device='cuda',
                                            apply_postprocessing=False))
    records, tiles = [], []
    torch.set_num_threads(4)
    with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
        for camera_id, prompt in prompts.items():
            preview = None
            for path in sorted((args.capture / camera_id).glob('*/*_color.png')):
                rgb = np.array(Image.open(path).convert('RGB'))
                torch.cuda.synchronize()
                start = time.perf_counter()
                predictor.set_image(rgb)
                masks, scores, _ = predictor.predict(point_coords=np.array(prompt['points'], dtype=np.float32),
                                                     point_labels=np.array(prompt['labels']),
                                                     box=np.array(prompt['box']) if 'box' in prompt else None,
                                                     multimask_output=False)
                torch.cuda.synchronize()
                elapsed = time.perf_counter() - start
                mask = masks[0].astype(bool)
                stem = camera_id + '_' + path.name.removesuffix('_color.png')
                Image.fromarray(mask.astype(np.uint8) * 255).save(args.out / (stem + '_mask.png'))
                view = rgb.copy()
                view[mask] = (.45 * view[mask] + .55 * np.array([255, 0, 255])).astype(np.uint8)
                image = Image.fromarray(view)
                draw = ImageDraw.Draw(image)
                for (x, y), label in zip(prompt['points'], prompt['labels']):
                    draw.ellipse((x-7, y-7, x+7, y+7), fill='lime' if label else 'red', outline='black', width=2)
                image.save(args.out / (stem + '_overlay.jpg'))
                if preview is None or path.name == 'frame_002_color.png':
                    preview = (Image.fromarray(rgb), image)
                record = dict(camera=camera_id, frame=str(path.relative_to(args.capture)),
                              mask_pixels=int(mask.sum()), model_predicted_iou=float(scores[0]),
                              elapsed_ms=round(elapsed*1000, 2))
                records.append(record)
                print(json.dumps(record), flush=True)
            if preview:
                tiles.append((camera_id, preview))
    contact = Image.new('RGB', (1280, 390*len(tiles)), '#202020')
    draw = ImageDraw.Draw(contact)
    for i, (camera_id, pair) in enumerate(tiles):
        draw.text((10, 390*i+10), camera_id + ': RGB / prompted SAM 2.1 Tiny candidate (not ground truth)', fill='white')
        for j, image in enumerate(pair):
            contact.paste(image.resize((640, 360)), (640*j, 390*i+30))
    contact.save(args.out / 'contact.jpg')
    report = dict(checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                  config=args.config, torch=torch.__version__, device=torch.cuda.get_device_name(0),
                  peak_memory_mib=round(torch.cuda.max_memory_allocated()/1024**2, 1),
                  prompts=prompts, results=records,
                  note='Model score is its own estimate, not measured IoU. Prompted static images only; no held-out validation.')
    (args.out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
