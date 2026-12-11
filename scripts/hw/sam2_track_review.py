#!/usr/bin/env python3
"""Compare tracked SAM masks with the recorded cell's HSV baseline on selected video frames.

    sam2_track_review.py CAPTURE TRACKING
Agreement metrics compare methods; neither is treated as segmentation ground truth.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from cloth_vision_check import NAMESPACES, tile, transform
from fabric_perception.core import Camera, DepthProcessor, DepthWorkspace, Segmenter, depth_metres
from glove_check import detector_from, load_params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('tracking', type=Path)
    args = parser.parse_args()
    cell = args.capture / 'cell_before'
    overlay = yaml.safe_load((cell / 'perception_workspace.yaml').read_text())
    anchors = yaml.safe_load((cell / 'calibration.yaml').read_text())['transforms']
    results = []
    for camera_id, namespace in NAMESPACES.items():
        records = [json.loads(line) for line in (args.capture / camera_id / 'frames.jsonl').read_text().splitlines()]
        times = np.array([row['relative_sec'] for row in records])
        params = load_params(cell / f'perception_{camera_id}.yaml')
        params.update(overlay[namespace + '/fabric_perception']['ros__parameters'])
        segmenter = Segmenter(cloth_max_value=params['cloth_max_value'],
                              cloth_max_saturation=params['cloth_max_saturation'],
                              cloth_dark_value=params.get('cloth_dark_value', -1),
                              min_component_area=params['min_component_area'], roi=params['workspace_roi'])
        crop = DepthWorkspace(box=params['workspace_box_m'], fill_px=params['workspace_depth_fill_px'])
        processor = DepthProcessor(params['min_depth_m'], params['max_depth_m'],
                                    params['depth_edge_threshold_m'], params['depth_noise_floor_m'],
                                    params['depth_noise_scale'], params['sample_stride'], params['max_depth_samples'])
        info = json.loads((args.capture / camera_id / 'camera_info.json').read_text())
        camera = Camera(info['width'], info['height'], info['k'], info['d'])
        detector = detector_from(params)
        panels = []
        for when in [0, 5, 10, 17, 23, 29]:
            record = records[int(np.argmin(abs(times-when)))]
            index = record['index']
            rgb = cv2.imread(str(args.capture / camera_id / 'rgb' / f'{index:06d}.jpg'))
            depth = depth_metres(cv2.imread(str(args.capture / camera_id / 'depth' / f'{index:06d}.png'),
                                            cv2.IMREAD_UNCHANGED), '16UC1')
            sam = cv2.imread(str(args.tracking / camera_id / 'masks' / f'{index:06d}.png'), cv2.IMREAD_UNCHANGED)>0
            if 'T_root_rgb' not in record:
                results.append(dict(camera=camera_id, frame=index, error='capture-time root pose missing')); continue
            anchor = next(a for a in anchors if a['child'] == record['root']
                          and a['parent'] == params['workspace_box_frame'])
            matrix = transform(anchor) @ np.array(record['T_root_rgb'])
            hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
            glove, _ = detector.detect(rgb, camera.k, camera.distortion,
                                        depth=depth if params['tag_use_depth'] else None, hsv=hsv)
            depth_roi = crop.mask(depth, camera, (matrix[:3, :3], matrix[:3, 3]))
            mask, *_ = segmenter.infer(rgb, glove, hsv=hsv, depth_roi=depth_roi)
            old = mask > 0
            _, _, _, _, fraction = processor.process(depth, sam.astype(np.uint8)*255, camera)
            union = np.count_nonzero(sam | old)
            results.append(dict(camera=camera_id, frame=index, relative_sec=record['relative_sec'],
                                hsv_pixels=int(old.sum()), sam_pixels=int(sam.sum()),
                                mask_agreement_iou=float(np.count_nonzero(sam & old)/max(union, 1)),
                                raw_depth_fraction_on_sam=float((depth[sam] > 0).mean()) if sam.any() else None,
                                quality_depth_fraction_on_sam=fraction))
            images = [tile(rgb.copy(), f'{camera_id} RGB {record["relative_sec"]:.1f}s')]
            for selected, name in [(old, 'Current HSV + depth workspace'), (sam, 'SAM tracking, initial prompt only')]:
                view = rgb.copy()
                view[selected] = (.45*view[selected] + .55*np.array([255, 0, 255])).astype(np.uint8)
                images.append(tile(view, name))
            panels.append(np.hstack(images))
        if panels:
            cv2.imwrite(str(args.tracking / f'{camera_id}_vs_hsv.jpg'), np.vstack(panels))
    (args.tracking / 'hsv_comparison.json').write_text(json.dumps(results, indent=2)+'\n')
    print(f'Saved {len(results)} sample comparisons and three RGB/HSV/SAM contact sheets')


if __name__ == '__main__':
    main()
