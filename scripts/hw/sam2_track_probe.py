#!/usr/bin/env python3
"""Offline three-view SAM 2 tracking with first-frame prompts only; no ROS graph or robot commands.

Input: vision_record.py folders CAMERA/rgb/000000.jpg and CAMERA/frames.jsonl.
    sam2_track_probe.py CAPTURE --checkpoint MODEL.pt --prompts prompts.json --out OUTPUT
One model is shared across independent per-camera states, processed round-robin. Image loading and recording
are offline; reported inference times are not acquisition-to-publication latency.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image, ImageDraw
import torch

from sam2.build_sam import build_sam2_video_predictor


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
    torch.set_num_threads(4)
    predictor = build_sam2_video_predictor(args.config, str(args.checkpoint), device='cuda',
                                           apply_postprocessing=False)
    streams, timings, previous, cycles, init = {}, {}, {}, [], {}
    with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
        for camera, prompt in prompts.items():
            started = time.perf_counter()
            state = predictor.init_state(str(args.capture / camera / 'rgb'),
                                         offload_video_to_cpu=True, offload_state_to_cpu=True)
            predictor.add_new_points_or_box(state, frame_idx=0, obj_id=1,
                                            points=np.array(prompt['points'], dtype=np.float32),
                                            labels=np.array(prompt['labels']),
                                            box=np.array(prompt['box']) if 'box' in prompt else None)
            streams[camera] = (state, predictor.propagate_in_video(state))
            timings[camera] = []
            init[camera] = dict(seconds=round(time.perf_counter()-started, 3), frames=state['num_frames'])
            (args.out / camera / 'masks').mkdir(parents=True)
            (args.out / camera / 'overlays').mkdir()
        index = 0
        with (args.out / 'frames.jsonl').open('w', buffering=1) as log:
            while streams:
                cycle_started = time.perf_counter()
                inference_ms = 0.
                processed = 0
                for camera in list(streams):
                    state, generator = streams[camera]
                    torch.cuda.synchronize()
                    started = time.perf_counter()
                    try:
                        frame, ids, logits = next(generator)
                    except StopIteration:
                        del streams[camera]
                        continue
                    mask = (logits[0, 0] > 0).cpu().numpy()
                    torch.cuda.synchronize()
                    elapsed = 1000*(time.perf_counter()-started)
                    inference_ms += elapsed
                    processed += 1
                    timings[camera].append(elapsed)
                    Image.fromarray(mask.astype(np.uint8)*255).save(args.out / camera / 'masks' / f'{frame:06d}.png')
                    rgb = np.array(Image.open(args.capture / camera / 'rgb' / f'{frame:06d}.jpg').convert('RGB'))
                    rgb[mask] = (.45*rgb[mask] + .55*np.array([255, 0, 255])).astype(np.uint8)
                    image = Image.fromarray(rgb).resize((640, 360))
                    draw = ImageDraw.Draw(image)
                    draw.rectangle((0, 0, 640, 23), fill='#202020')
                    draw.text((8, 5), f'{camera}: frame {frame}; tracked after first-frame prompt', fill='white')
                    image.save(args.out / camera / 'overlays' / f'{frame:06d}.jpg')
                    old = previous.get(camera)
                    union = np.count_nonzero(mask | old) if old is not None else 0
                    temporal_iou = float(np.count_nonzero(mask & old)/union) if union else None
                    previous[camera] = mask
                    bucket = 'cond_frame_outputs' if frame == 0 else 'non_cond_frame_outputs'
                    saved = state['output_dict_per_obj'][0][bucket].get(frame, {})
                    score = saved.get('object_score_logits')
                    record = dict(camera=camera, frame=frame, inference_ms=round(elapsed, 3),
                                  mask_pixels=int(mask.sum()), mask_fraction=float(mask.mean()),
                                  temporal_iou=temporal_iou,
                                  object_presence_logit=float(score.item()) if score is not None else None)
                    log.write(json.dumps(record)+'\n')
                if inference_ms:
                    cycles.append(dict(index=index, views=processed, inference_ms=round(inference_ms, 3),
                                       wall_including_save_ms=round(1000*(time.perf_counter()-cycle_started), 3)))
                if index % 25 == 0:
                    print(f'round {index}: {inference_ms:.1f} ms inference across {len(streams)} active views', flush=True)
                index += 1
    def percentiles(values):
        return np.percentile(values, [50, 95, 99]).round(2).tolist() if values else []
    report = dict(config=args.config, checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                  prompts=prompts, initialisation=init,
                  inference_ms_p50_p95_p99={c: percentiles(t[1:]) for c, t in timings.items()},
                  three_view_inference_ms_p50_p95_p99=percentiles([r['inference_ms'] for r in cycles[1:]
                                                                if r['views'] == len(prompts)]),
                  cycles=cycles, peak_gpu_allocated_mib=round(torch.cuda.max_memory_allocated()/1024**2, 1),
                  peak_gpu_reserved_mib=round(torch.cuda.max_memory_reserved()/1024**2, 1),
                  note='First-frame prompts only. Offline decoded/preloaded frames; excludes camera/ROS transfer and twin/estimator load. No accuracy ground truth.')
    (args.out / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('cycles', 'prompts')}), flush=True)


if __name__ == '__main__':
    main()
