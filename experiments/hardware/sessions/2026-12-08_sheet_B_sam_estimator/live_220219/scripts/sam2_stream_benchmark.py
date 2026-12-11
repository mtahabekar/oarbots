#!/usr/bin/env python3
"""Replay known three-view frames to time preprocessing/tracking and check compiled SAM mask equivalence."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
import torch
from sam2.build_sam import build_sam2_video_predictor
from sam2_stream import SamStream


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--frames', type=int, default=60)
    p.add_argument('--optimized', action='store_true')
    p.add_argument('--threaded', action='store_true')
    a = p.parse_args()
    torch.set_num_threads(4)
    predictor = build_sam2_video_predictor('configs/sam2.1/sam2.1_hiera_t.yaml',
        '/tmp/sheet_b_sam2/sam2.1_hiera_tiny.pt', device='cuda', apply_postprocessing=False,
        vos_optimized=a.optimized)
    stream = SamStream(predictor)
    prompts = json.loads((a.capture/'prompts.json').read_text())
    timings, comparisons, init = [], [], {}
    with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16), ThreadPoolExecutor(max_workers=3) as pool:
        for c, prompt in prompts.items():
            begin = time.perf_counter()
            stream.initialise(c, (a.capture/c/'rgb/000000.jpg').read_bytes(), prompt)
            init[c] = time.perf_counter()-begin
            print(f'{c} initialized in {init[c]:.2f}s', flush=True)
        for i in range(1, a.frames):
            begin = time.perf_counter()
            images = {c: (a.capture/c/'rgb'/f'{i:06d}.jpg').read_bytes() for c in prompts}
            prepared = {c: pool.submit(stream.prepare, c, data) for c, data in images.items()} if a.threaded else {}
            gpu_ms, cpu_ms = 0., 0.
            masks = {}
            for c in prompts:
                step = time.perf_counter()
                tensor = prepared[c].result() if a.threaded else stream.prepare(c, images[c])
                cpu_ms += 1000*(time.perf_counter()-step)
                step = time.perf_counter()
                masks[c], _, _ = stream.process_prepared(c, tensor)
                torch.cuda.synchronize()
                gpu_ms += 1000*(time.perf_counter()-step)
            elapsed = 1000*(time.perf_counter()-begin)
            timings.append(dict(frame=i, round_ms=elapsed, preprocess_wait_ms=cpu_ms, tracking_ms=gpu_ms))
            for c, mask in masks.items():
                ref = np.array(Image.open(a.capture/'tracking'/c/'masks'/f'{i:06d}.png')) > 0
                union = np.count_nonzero(mask | ref)
                comparisons.append(float(np.count_nonzero(mask & ref)/union) if union else 1.)
            if i % 10 == 0:
                print(f'round {i}: {elapsed:.1f}ms; tracking {gpu_ms:.1f}; CPU/wait {cpu_ms:.1f}', flush=True)
    report = dict(optimized=a.optimized, threaded=a.threaded, initialisation_sec=init,
        frames_compared=len(comparisons), min_reference_iou=min(comparisons), mean_reference_iou=float(np.mean(comparisons)),
        timing_p50_p95={k: np.percentile([r[k] for r in timings[15:]], [50,95]).round(2).tolist()
                       for k in ('round_ms','preprocess_wait_ms','tracking_ms')},
        peak_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,
        peak_reserved_mib=torch.cuda.max_memory_reserved()/1024**2, timings=timings)
    a.out.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='timings'}), flush=True)
    assert min(comparisons) > .99, 'Compiled/threaded adapter changed reference masks excessively'


if __name__ == '__main__':
    main()
